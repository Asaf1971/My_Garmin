from collections import OrderedDict
import math

# --- 6 רמות זום (OSM z=11..16): רוחב תצוגה במטרים וגודל צד של אריח תא שטח במטרים ---
ZOOM_LEVELS_M = [24000.0, 12000.0, 5000.0, 2500.0, 600.0, 150.0]
ZOOM_NAMES = ["Z11: 24km", "Z12: 12km", "Z13: 5km", "Z14: 2.5km", "Z15: 600m", "Z16: 150m"]
TILE_SIZE_M = [16000.0, 8000.0, 4000.0, 2000.0, 500.0, 150.0]
SIM_TO_OSM_ZOOM = [11, 12, 13, 14, 15, 16]

MAX_RAM_TILES = 5
TICK_SECONDS = 1.0
HEADING_SMOOTH_FACTOR = 0.18
BOUNDARY_EPS = 1e-9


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


class RAMTileCache:
    """מטמון RAM מוגבל ל-5 אריחים (FIFO/LRU מבוקר) ללא תלות ב-pygame."""

    def __init__(self, tile_loader_fn, max_tiles: int = MAX_RAM_TILES):
        self.tile_loader_fn = tile_loader_fn
        self.max_tiles = max_tiles
        self.tiles = OrderedDict()
        self.total_loads = 0
        self.total_evicts = 0
        self._last_signature = None

    def invalidate(self):
        self._last_signature = None

    def update_tiles(self, wanted_keys: list[tuple[int, int, int]]) -> list[str]:
        signature = tuple(wanted_keys)
        if signature == self._last_signature:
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
            events.append(f"EVICT Z{ev_k[0]}[{ev_k[1]},{ev_k[2]}]")

        self.tiles = new_ordered
        self._last_signature = tuple(self.tiles.keys())
        return events
