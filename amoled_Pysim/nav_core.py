from collections import OrderedDict
from dataclasses import dataclass
import math
from typing import Any

try:
    from amoled_Pysim.comm_and_io import (
        GpsSample,
        MapOrientation,
        NavGpsStatus,
        NavSolution,
        NavSolutionGuard,
        NavTickInput,
        UiEvent,
        UiEventType,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
        validate_nav_tick_input,
    )
except ModuleNotFoundError:
    from comm_and_io import (
        GpsSample,
        MapOrientation,
        NavGpsStatus,
        NavSolution,
        NavSolutionGuard,
        NavTickInput,
        UiEvent,
        UiEventType,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
        validate_nav_tick_input,
    )
# --- 6 רמות זום (OSM z=11..16): רוחב תצוגה במטרים וגודל צד של אריח תא שטח במטרים ---
ZOOM_LEVELS_M = [24000.0, 12000.0, 5000.0, 2500.0, 600.0, 150.0]
ZOOM_NAMES = ["Z11: 24km", "Z12: 12km", "Z13: 5km", "Z14: 2.5km", "Z15: 600m", "Z16: 150m"]
TILE_SIZE_M = [16000.0, 8000.0, 4000.0, 2000.0, 500.0, 150.0]
SIM_TO_OSM_ZOOM = [11, 12, 13, 14, 15, 16]

MAX_RAM_TILES = 5
TICK_SECONDS = 1.0
HEADING_SMOOTH_FACTOR = 0.18
HEADING_JITTER_THRESHOLD_DEG = 1.0
HEADING_MIN_SPEED_KMH = 3.0
SPEED_HOLD_SECONDS = 3.0
BOUNDARY_EPS = 1e-9

# --- סף מכונת מצבי GPS תלת-מצבית וערכי ברירת מחדל ללא אות (BL-10 / BL-13) ---
GPS_LOST_IMU_MAX_SEC: float = 300.0
DEFAULT_FALLBACK_LAT: float = 32.7940
DEFAULT_FALLBACK_LON: float = 34.9896
DEFAULT_WIDE_ZOOM_IDX: int = 0
DEFAULT_WIDE_ZOOM_LEVEL: int = 11


def calc_bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_lambda = math.radians(lon2 - lon1)

    y = math.sin(d_lambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(d_lambda)
    brng = math.degrees(math.atan2(y, x))
    return (brng + 360.0) % 360.0


def smooth_angle_deg(current_deg: float, target_deg: float, alpha: float = HEADING_SMOOTH_FACTOR) -> float:
    diff = ((target_deg - current_deg + 180.0) % 360.0) - 180.0
    return (current_deg + diff * alpha) % 360.0


def damp_heading_deg(
    current_deg: float,
    target_deg: float,
    *,
    threshold_deg: float = HEADING_JITTER_THRESHOLD_DEG,
    alpha: float = HEADING_SMOOTH_FACTOR,
) -> float:
    """Ignore small circular heading changes; otherwise apply circular smoothing."""
    diff = ((target_deg - current_deg + 180.0) % 360.0) - 180.0
    if abs(diff) <= max(0.0, threshold_deg):
        return current_deg % 360.0
    return smooth_angle_deg(current_deg, target_deg, alpha=alpha)


def haversine_distance_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    earth_radius_m = 6371000.0
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_phi = math.radians(lat2 - lat1)
    d_lambda = math.radians(lon2 - lon1)

    a = (
        math.sin(d_phi * 0.5) ** 2
        + math.cos(phi1) * math.cos(phi2) * (math.sin(d_lambda * 0.5) ** 2)
    )
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    return earth_radius_m * c


def offset_meters(lat_ref: float, lon_ref: float, lat_pt: float, lon_pt: float) -> tuple[float, float]:
    mean_lat_rad = math.radians((lat_ref + lat_pt) * 0.5)
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * math.cos(mean_lat_rad)

    dx_m = (lon_pt - lon_ref) * meters_per_deg_lon
    dy_m = (lat_pt - lat_ref) * meters_per_deg_lat
    return dx_m, dy_m


def meters_to_latlon(lat_ref: float, lon_ref: float, dx_east_m: float, dy_north_m: float) -> tuple[float, float]:
    mean_lat_rad = math.radians(lat_ref)
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * math.cos(mean_lat_rad)

    lat = lat_ref + (dy_north_m / meters_per_deg_lat)
    lon = lon_ref + (dx_east_m / meters_per_deg_lon)
    return lat, lon


def latlon_to_osm_continuous_xy(lat: float, lon: float, z: int) -> tuple[float, float]:
    lat_clamped = max(-85.05112878, min(85.05112878, lat))
    lat_rad = math.radians(lat_clamped)
    n = 2.0 ** z
    x_cont = (lon + 180.0) / 360.0 * n
    y_cont = (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
    return x_cont, y_cont


def resolve_center_tile_and_anchor(lat: float, lon: float, z: int) -> tuple[int, int, float, float]:
    x_cont, y_cont = latlon_to_osm_continuous_xy(lat, lon, z)
    max_idx = (2 ** z) - 1
    ox = max(0, min(max_idx, math.floor(x_cont + BOUNDARY_EPS)))
    oy = max(0, min(max_idx, math.floor(y_cont + BOUNDARY_EPS)))
    frac_x = x_cont - ox
    frac_y = y_cont - oy
    return ox, oy, frac_x, frac_y


def latlon_to_osm_xy(lat: float, lon: float, z: int) -> tuple[int, int]:
    ox, oy, _, _ = resolve_center_tile_and_anchor(lat, lon, z)
    return ox, oy


def osm_tile_bounds_latlon(ox: int, oy: int, z: int) -> tuple[float, float, float, float]:
    n = 2.0 ** z
    lon_left = (ox / n) * 360.0 - 180.0
    lon_right = ((ox + 1) / n) * 360.0 - 180.0
    lat_top = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * oy / n))))
    lat_bot = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * (oy + 1) / n))))
    return lat_top, lon_left, lat_bot, lon_right


def rotate_screen_around_point(sx: float, sy: float, cx: float, cy: float, angle_deg: float) -> tuple[float, float]:
    rad = math.radians(angle_deg)
    vx = sx - cx
    vy = sy - cy
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    rx = vx * cos_a + vy * sin_a
    ry = -vx * sin_a + vy * cos_a
    return cx + rx, cy + ry


def tile_bounds_meters(tx: int, ty: int, tile_size_m: float) -> tuple[float, float, float, float]:
    x_min = tx * tile_size_m
    x_max = (tx + 1) * tile_size_m
    y_min = ty * tile_size_m
    y_max = (ty + 1) * tile_size_m
    return x_min, x_max, y_min, y_max


def select_top5_tiles(
    lat: float,
    lon: float,
    bearing_deg: float,
    zoom_idx: int,
    lat0: float,
    lon0: float,
    tile_size_m: float,
    max_tiles: int = MAX_RAM_TILES,
) -> tuple[int, int, list[tuple[int, int, int]]]:
    dx_from_origin, dy_from_origin = offset_meters(lat0, lon0, lat, lon)
    tx = math.floor(dx_from_origin / tile_size_m + BOUNDARY_EPS)
    ty = math.floor(dy_from_origin / tile_size_m + BOUNDARY_EPS)

    local_x = dx_from_origin - tx * tile_size_m
    local_y = dy_from_origin - ty * tile_size_m

    dist_w = local_x
    dist_e = tile_size_m - local_x
    dist_s = local_y
    dist_n = tile_size_m - local_y

    rad = math.radians(bearing_deg)
    dir_e = math.sin(rad)
    dir_n = math.cos(rad)

    candidates = [
        ((tx + 1, ty), dist_e - 0.25 * tile_size_m * max(0.0, dir_e)),
        ((tx - 1, ty), dist_w - 0.25 * tile_size_m * max(0.0, -dir_e)),
        ((tx, ty + 1), dist_n - 0.25 * tile_size_m * max(0.0, dir_n)),
        ((tx, ty - 1), dist_s - 0.25 * tile_size_m * max(0.0, -dir_n)),
        ((tx + 1, ty - 1), math.hypot(dist_e, dist_s) - 0.30 * tile_size_m * max(0.0, dir_e) * max(0.0, -dir_n)),
        ((tx + 1, ty + 1), math.hypot(dist_e, dist_n) - 0.30 * tile_size_m * max(0.0, dir_e) * max(0.0, dir_n)),
        ((tx - 1, ty - 1), math.hypot(dist_w, dist_s) - 0.30 * tile_size_m * max(0.0, -dir_e) * max(0.0, -dir_n)),
        ((tx - 1, ty + 1), math.hypot(dist_w, dist_n) - 0.30 * tile_size_m * max(0.0, -dir_e) * max(0.0, dir_n)),
    ]

    candidates.sort(key=lambda item: item[1])

    selected = [(zoom_idx, tx, ty)]
    for (ntx, nty), _ in candidates:
        key = (zoom_idx, ntx, nty)
        if key not in selected:
            selected.append(key)
        if len(selected) >= max_tiles:
            break

    return tx, ty, selected


def compute_anchored_zoom_pan(
    curr_lat: float,
    curr_lon: float,
    look_lat: float,
    look_lon: float,
    new_zoom_idx: int,
    screen_w: int,
    heading_up: bool,
    active_map_angle: float,
) -> tuple[list[float], bool]:
    new_px_per_m = screen_w / ZOOM_LEVELS_M[new_zoom_idx]
    dx_look_m, dy_look_m = offset_meters(curr_lat, curr_lon, look_lat, look_lon)

    new_wx_px = -dx_look_m * new_px_per_m
    new_wy_px = dy_look_m * new_px_per_m

    if heading_up:
        rad_h = math.radians(active_map_angle)
        new_pan_dx = new_wx_px * math.cos(rad_h) - new_wy_px * math.sin(rad_h)
        new_pan_dy = new_wx_px * math.sin(rad_h) + new_wy_px * math.cos(rad_h)
    else:
        new_pan_dx, new_pan_dy = new_wx_px, new_wy_px

    pan_offset_px = [new_pan_dx, new_pan_dy]
    pan_active = math.hypot(new_pan_dx, new_pan_dy) >= 1.0
    return pan_offset_px, pan_active


def compute_look_point_from_pan(
    curr_lat: float,
    curr_lon: float,
    pan_offset_px: list[float] | tuple[float, float],
    zoom_idx: int,
    screen_w: int,
    heading_up: bool,
    active_map_angle: float,
) -> tuple[float, float, float]:
    view_width_m = ZOOM_LEVELS_M[zoom_idx]
    px_per_m = screen_w / view_width_m

    pan_dx_px, pan_dy_px = pan_offset_px
    if heading_up:
        rad_h = math.radians(-active_map_angle)
        wx_px = pan_dx_px * math.cos(rad_h) - pan_dy_px * math.sin(rad_h)
        wy_px = pan_dx_px * math.sin(rad_h) + pan_dy_px * math.cos(rad_h)
    else:
        wx_px, wy_px = pan_dx_px, pan_dy_px

    east_m = -wx_px / px_per_m
    north_m = wy_px / px_per_m
    look_lat, look_lon = meters_to_latlon(curr_lat, curr_lon, east_m, north_m)
    return look_lat, look_lon, px_per_m


def zoom_level_to_idx(zoom_level: int) -> int:
    """ממיר רמת זום (11..16) לאינדקס (0..5) ברשימות ZOOM_LEVELS_M / TILE_SIZE_M."""
    clamped = max(ZOOM_MIN_LEVEL, min(ZOOM_MAX_LEVEL, int(zoom_level)))
    if clamped in SIM_TO_OSM_ZOOM:
        return SIM_TO_OSM_ZOOM.index(clamped)
    return max(0, min(len(ZOOM_LEVELS_M) - 1, clamped - ZOOM_MIN_LEVEL))

def classify_gps_loss_status(gps_lost_sec: float, has_valid_fix_in_tick: bool) -> NavGpsStatus:
    """מחשב מצב GPS תלת-מצבי דטרמיניסטי (BL-10): GPS / IMU (<=300s) / NAV_FAIL (>300s)."""
    if has_valid_fix_in_tick:
        return NavGpsStatus.GPS
    if float(gps_lost_sec) <= GPS_LOST_IMU_MAX_SEC:
        return NavGpsStatus.IMU
    return NavGpsStatus.NAV_FAIL


class RAMTileCache:
    """מטמון RAM מוגבל ל-5 אריחים (FIFO/LRU מבוקר) ללא תלות ב-pygame."""

    def __init__(self, tile_loader_fn=None, max_tiles: int = MAX_RAM_TILES):
        self.tile_loader_fn = tile_loader_fn or (lambda z, tx, ty: {"z": z, "tx": tx, "ty": ty})
        self.max_tiles = max_tiles
        self.tiles = OrderedDict()
        self.total_loads = 0
        self.total_evicts = 0
        self._last_signature = None
        self.last_events: list[str] = []

    def invalidate(self):
        self._last_signature = None

    def update_tiles(self, wanted_keys: list[tuple[int, int, int]]) -> list[str]:
        signature = tuple(wanted_keys)
        if signature == self._last_signature:
            self.last_events = []
            return []

        wanted_set = set(wanted_keys)
        events: list[str] = []

        to_remove = [k for k in self.tiles.keys() if k not in wanted_set]
        for k in to_remove:
            del self.tiles[k]
            self.total_evicts += 1
            events.append(f"EVICT Z{k[0]}[{k[1]},{k[2]}]")

        new_ordered = OrderedDict()
        for k in wanted_keys:
            if k in self.tiles:
                new_ordered[k] = self.tiles[k]
            else:
                new_ordered[k] = self.tile_loader_fn(k[0], k[1], k[2])
                self.total_loads += 1
                events.append(f"LOAD Z{k[0]}[{k[1]},{k[2]}]")

        while len(new_ordered) > self.max_tiles:
            ev_k, _ = new_ordered.popitem(last=False)
            self.total_evicts += 1
            events.append(f"EVICT Z{ev_k[0]}[{ev_k[1]},{k[2]}]")

        self.tiles = new_ordered
        self._last_signature = tuple(self.tiles.keys())
        self.last_events = events
        return events


@dataclass(frozen=True)
class ImuSample:
    """ממשק הכנה עתידי לדגימות IMU (QMI8658) ללא תלות במתזמן."""

    timestamp_sec: float
    accel_mps2: tuple[float, float, float] = (0.0, 0.0, 9.81)
    gyro_radps: tuple[float, float, float] = (0.0, 0.0, 0.0)


class NavigationEngine:
    """
    מנוע ניווט פסיבי ודטרמיניסטי ב-nav_core (BL-10 / BL-13 / BL-26).
    אינו מחזיק שעון עצמי או sleep; מופעל רק דרך step(tick_input).
    """

    def __init__(
        self,
        *,
        last_known_pos: tuple[float, float] | None = None,
        tile_loader_fn=None,
        max_ram_tiles: int = MAX_RAM_TILES,
        heading_alpha: float = HEADING_SMOOTH_FACTOR,
        gps_loss_limit_sec: float = GPS_LOST_IMU_MAX_SEC,
        default_zoom_level: int = DEFAULT_WIDE_ZOOM_LEVEL,
        extrapolate_without_gps: bool = True,
    ):
        self.gps_loss_limit_sec = float(gps_loss_limit_sec)
        self.heading_alpha = float(heading_alpha)
        self.default_zoom_level = int(default_zoom_level)
        self.extrapolate_without_gps = extrapolate_without_gps

        init_lat, init_lon = (
            (float(last_known_pos[0]), float(last_known_pos[1]))
            if last_known_pos is not None
            else (DEFAULT_FALLBACK_LAT, DEFAULT_FALLBACK_LON)
        )
        self._origin_lat: float = init_lat
        self._origin_lon: float = init_lon
        self._lat: float = init_lat
        self._lon: float = init_lon
        self._has_fix_ever: bool = last_known_pos is not None
        self._last_alt_m: float | None = None

        self._speed_kmh: float = 0.0
        self._last_speed_kmh: float = 0.0
        self._speed_age_sec: float = SPEED_HOLD_SECONDS + 1.0
        self._heading_deg: float = 0.0
        self._map_orientation: MapOrientation = MapOrientation.HEAD_UP
        self._distance_km: float = 0.0
        self._elev_gain_m: float = 0.0
        self._gps_lost_sec: float = 0.0
        self._pos_uncertainty_m: float = 0.0 if last_known_pos is not None else 25.0
        self._gps_status: NavGpsStatus = (
            NavGpsStatus.IMU if last_known_pos is not None else NavGpsStatus.NAV_FAIL
        )

        self.tile_cache = RAMTileCache(tile_loader_fn=tile_loader_fn, max_tiles=max_ram_tiles)
        self._active_tiles: tuple[tuple[int, int, int], ...] = ()

        initial_sol = NavSolution(
            lat=self._lat,
            lon=self._lon,
            speed_kmh=self._speed_kmh,
            heading_deg=self._heading_deg,
            distance_km=self._distance_km,
            elev_gain_m=self._elev_gain_m,
            elevation_m=self._last_alt_m,
            gps_status=self._gps_status,
            gps_lost_sec=self._gps_lost_sec,
            pos_uncertainty_m=self._pos_uncertainty_m,
            active_tiles=self._active_tiles,
        )
        self._guard = NavSolutionGuard(initial_solution=initial_sol)
        self.rejected_samples_total: int = 0
        self.last_error: str = ""

    @property
    def gps_lost_sec(self) -> float:
        return self._gps_lost_sec

    @property
    def gps_status(self) -> NavGpsStatus:
        return self._gps_status

    @property
    def map_orientation(self) -> MapOrientation:
        return self._map_orientation

    def set_map_orientation(self, orientation: MapOrientation | str) -> MapOrientation:
        if isinstance(orientation, str):
            orientation = MapOrientation(orientation)
        if not isinstance(orientation, MapOrientation):
            raise ValueError(f"Invalid map orientation: {orientation!r}")
        self._map_orientation = orientation
        return orientation

    def toggle_map_orientation(self) -> MapOrientation:
        if self._map_orientation == MapOrientation.HEAD_UP:
            self._map_orientation = MapOrientation.NORTH_UP
        else:
            self._map_orientation = MapOrientation.HEAD_UP
        return self._map_orientation

    def handle_ui_event(self, event: UiEvent | str | UiEventType) -> bool:
        event_type = event.event_type if isinstance(event, UiEvent) else event
        if isinstance(event_type, UiEventType):
            event_name = event_type.name
        else:
            event_name = str(event_type)
        if event_name != UiEventType.TOGGLE_MAP_ORIENTATION.name:
            return False
        self.toggle_map_orientation()
        return True

    @property
    def last_solution(self) -> NavSolution:
        assert self._guard.last_valid is not None
        return self._guard.last_valid

    def set_last_known_pos(self, lat: float, lon: float, alt_m: float | None = None) -> NavSolution:
        """מגדיר מיקום אחרון שמור (last_known_pos) עבור אתחול ברירת מחדל ללא אות GPS."""
        self._origin_lat = float(lat)
        self._origin_lon = float(lon)
        self._lat = float(lat)
        self._lon = float(lon)
        self._has_fix_ever = True
        if alt_m is not None and math.isfinite(float(alt_m)):
            self._last_alt_m = float(alt_m)
        self._gps_lost_sec = 0.0
        self._pos_uncertainty_m = 5.0
        self._gps_status = NavGpsStatus.IMU
        sol = self._compose_and_guard_solution(zoom_level=self.default_zoom_level)
        return sol

    def push_imu_sample(self, sample: ImuSample) -> None:
        """נקודת כניסה עתידית להזנת IMU (Strapdown + KF) ללא שינוי חוזי comm_and_io."""
        _ = sample

    def _update_tiles_for_solution(
        self,
        zoom_level: int,
        *,
        pan_offset_px: tuple[float, float] = (0.0, 0.0),
        pan_active: bool = False,
        viewport_width: int = 368,
    ) -> tuple[tuple[int, int, int], ...]:
        z_idx = zoom_level_to_idx(zoom_level)
        tile_size = TILE_SIZE_M[z_idx]
        look_lat, look_lon, _ = compute_look_point_from_pan(
            self._lat,
            self._lon,
            pan_offset_px if pan_active else (0.0, 0.0),
            z_idx,
            viewport_width,
            self._map_orientation == MapOrientation.HEAD_UP,
            self._heading_deg,
        )
        _, _, selected = select_top5_tiles(
            lat=look_lat,
            lon=look_lon,
            bearing_deg=self._heading_deg,
            zoom_idx=z_idx,
            lat0=self._origin_lat,
            lon0=self._origin_lon,
            tile_size_m=tile_size,
            max_tiles=self.tile_cache.max_tiles,
        )
        self.tile_cache.update_tiles(selected)
        return tuple(selected)

    def _compose_and_guard_solution(
        self,
        zoom_level: int,
        *,
        pan_offset_px: tuple[float, float] = (0.0, 0.0),
        pan_active: bool = False,
        viewport_width: int = 368,
    ) -> NavSolution:
        self._active_tiles = self._update_tiles_for_solution(
            zoom_level,
            pan_offset_px=pan_offset_px,
            pan_active=pan_active,
            viewport_width=viewport_width,
        )
        candidate = NavSolution(
            lat=self._lat,
            lon=self._lon,
            speed_kmh=self._speed_kmh,
            heading_deg=self._heading_deg,
            distance_km=self._distance_km,
            elev_gain_m=self._elev_gain_m,
            elevation_m=self._last_alt_m,
            gps_status=self._gps_status,
            gps_lost_sec=self._gps_lost_sec,
            pos_uncertainty_m=self._pos_uncertainty_m,
            active_tiles=self._active_tiles,
        )
        accepted = self._guard.accept_or_fallback(candidate)
        if accepted is None:
            return self.last_solution
        return accepted

    def step(self, tick_input: NavTickInput) -> NavSolution:
        """
        מבצע צעד ניווט דטרמיניסטי אחד לפי NavTickInput.
        עבור dt_sec <= 0 או קלט לא חוקי, אינו מקדם שעון ומחזיר את הפתרון התקף האחרון.
        """
        chk = validate_nav_tick_input(tick_input)
        if not chk.valid or chk.tick_input is None:
            self.last_error = chk.reason
            return self.last_solution

        valid_tick = chk.tick_input
        self.rejected_samples_total += chk.rejected_samples
        dt_sec = valid_tick.dt_sec
        samples: tuple[GpsSample, ...] = valid_tick.gps_samples
        self.set_map_orientation(valid_tick.map_orientation)
        self._speed_age_sec = min(SPEED_HOLD_SECONDS + 1.0, self._speed_age_sec + dt_sec)
        if valid_tick.gps_fix_lost:
            self._speed_age_sec = SPEED_HOLD_SECONDS + 1.0

        has_valid_fix = len(samples) > 0
        if has_valid_fix:
            for sample in samples:
                if self._has_fix_ever:
                    seg_m = haversine_distance_m(self._lat, self._lon, sample.lat, sample.lon)
                    if math.isfinite(seg_m) and seg_m >= 0.0:
                        self._distance_km += seg_m / 1000.0
                    if self._last_alt_m is not None and sample.altitude_available:
                        d_alt = sample.alt_m - self._last_alt_m
                        if d_alt > 0.0:
                            self._elev_gain_m += d_alt
                else:
                    self._origin_lat = sample.lat
                    self._origin_lon = sample.lon
                    self._has_fix_ever = True

                self._lat = sample.lat
                self._lon = sample.lon
                if sample.altitude_available:
                    self._last_alt_m = sample.alt_m
                if sample.speed_available:
                    self._last_speed_kmh = max(0.0, sample.speed_mps * 3.6)
                    self._speed_age_sec = 0.0
                self._speed_kmh = (
                    self._last_speed_kmh if self._speed_age_sec <= SPEED_HOLD_SECONDS else 0.0
                )
                if sample.bearing_valid and self._speed_kmh >= HEADING_MIN_SPEED_KMH:
                    if self._map_orientation == MapOrientation.HEAD_UP:
                        self._heading_deg = damp_heading_deg(
                            self._heading_deg,
                            sample.bearing_deg,
                            alpha=self.heading_alpha,
                        )
                    else:
                        self._heading_deg = smooth_angle_deg(
                            self._heading_deg,
                            sample.bearing_deg,
                            alpha=self.heading_alpha,
                        )

            self._gps_lost_sec = 0.0
            self._pos_uncertainty_m = 2.0
            self._gps_status = NavGpsStatus.GPS
        else:
            self._gps_lost_sec += dt_sec
            if self._gps_lost_sec <= self.gps_loss_limit_sec:
                self._gps_status = NavGpsStatus.IMU
            else:
                self._gps_status = NavGpsStatus.NAV_FAIL

            # התבדרות אי-ודאות עתידית (IMU / Dead-Reckoning) ללא עצירת הקלטה או קריסה
            if not self.extrapolate_without_gps and self._speed_age_sec > SPEED_HOLD_SECONDS:
                self._speed_kmh = 0.0
            speed_mps = max(0.0, self._speed_kmh / 3.6)
            if self.extrapolate_without_gps and speed_mps > 0.0 and self._has_fix_ever:
                step_dist_m = speed_mps * dt_sec
                rad = math.radians(self._heading_deg)
                east_m = math.sin(rad) * step_dist_m
                north_m = math.cos(rad) * step_dist_m
                self._lat, self._lon = meters_to_latlon(self._lat, self._lon, east_m, north_m)
                self._distance_km += step_dist_m / 1000.0
            elif speed_mps == 0.0:
                self._speed_kmh = 0.0

            drift_rate_mps = 0.35 if self._gps_status == NavGpsStatus.IMU else 1.2
            self._pos_uncertainty_m = min(5000.0, self._pos_uncertainty_m + drift_rate_mps * dt_sec)

        effective_zoom = (
            DEFAULT_WIDE_ZOOM_LEVEL if not self._has_fix_ever else valid_tick.zoom_level
        )
        return self._compose_and_guard_solution(
            zoom_level=effective_zoom,
            pan_offset_px=valid_tick.pan_offset_px,
            pan_active=valid_tick.pan_active,
            viewport_width=valid_tick.viewport_width,
        )