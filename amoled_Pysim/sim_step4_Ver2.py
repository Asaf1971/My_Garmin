from datetime import datetime, timezone
from pathlib import Path
import math
from collections import OrderedDict
import xml.sax.saxutils as saxutils
import gpxpy
from geopy.distance import geodesic
import pygame

from state_machine import SystemState, NavSubState, NavigationStateMachine
from gps_udp_receiver import LiveGpsUdpReceiver

# --- מידות מסך AMOLED-1.8 ---
SCREEN_W = 368
SCREEN_H = 448
CENTER_X = SCREEN_W // 2
CENTER_Y = SCREEN_H // 2

# --- 6 רמות זום (OSM z=11..16): רוחב תצוגה במטרים וגודל צד של אריח תא שטח במטרים ---
ZOOM_LEVELS_M = [24000.0, 12000.0, 5000.0, 2500.0, 600.0, 150.0]
ZOOM_NAMES = ["Z11: 24km", "Z12: 12km", "Z13: 5km", "Z14: 2.5km", "Z15: 600m", "Z16: 150m"]
TILE_SIZE_M = [16000.0, 8000.0, 4000.0, 2000.0, 500.0, 150.0]
TILE_PX = 256

# --- מיפוי רמות זום של הסימולטור לאריחי OSM מקומיים (ב-map_tiles/{z}/{x}/{y}.png, רמות 11..16) ---
SIM_TO_OSM_ZOOM = [11, 12, 13, 14, 15, 16]

MAX_RAM_TILES = 5
TICK_SECONDS = 1.0
HEADING_SMOOTH_FACTOR = 0.18
UDP_PORT = 11123
BOUNDARY_EPS = 1e-9


class GpxRecorder:
    """מקליט מסלול לקובץ GPX 1.1 תקני (תואם Strava וכלי GPX סטנדרטיים)."""

    def __init__(self, out_dir: Path, creator: str = "AMOLED-1.8-NavSim"):
        self.out_dir = Path(out_dir)
        self.creator = creator
        self.file_path: Path | None = None
        self._fp = None
        self.active = False
        self.paused = False
        self.points_written = 0

    def start_new(self) -> Path | None:
        self.close()
        self.out_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.file_path = self.out_dir / f"ride_{stamp}.gpx"
        self._fp = self.file_path.open("w", encoding="utf-8")

        created_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        safe_creator = saxutils.quoteattr(self.creator)[1:-1]

        self._fp.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        self._fp.write(
            f'<gpx version="1.1" creator="{safe_creator}" '
            'xmlns="http://www.topografix.com/GPX/1/1" '
            'xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
            'xsi:schemaLocation="http://www.topografix.com/GPX/1/1 '
            'http://www.topografix.com/GPX/1/1/gpx.xsd">\n'
        )
        self._fp.write("  <metadata>\n")
        self._fp.write(f"    <time>{created_iso}</time>\n")
        self._fp.write("  </metadata>\n")
        self._fp.write("  <trk>\n")
        self._fp.write(f"    <name>Ride {stamp}</name>\n")
        self._fp.write("    <type>cycling</type>\n")
        self._fp.write("    <trkseg>\n")
        self._fp.flush()

        self.active = True
        self.paused = False
        self.points_written = 0
        print(f"[GPX] Started recording to: {self.file_path}")
        return self.file_path

    def set_paused(self, is_paused: bool):
        if not self.active:
            return
        self.paused = is_paused
        if self._fp is not None:
            self._fp.flush()
        print(f"[GPX] {'Paused' if is_paused else 'Resumed'} recording")

    def record_point(self, pt: dict):
        if not self.active or self.paused or self._fp is None:
            return

        lat = float(pt["lat"])
        lon = float(pt["lon"])
        ele = pt.get("ele")
        raw_time = pt.get("time")

        if isinstance(raw_time, datetime):
            dt_utc = raw_time.astimezone(timezone.utc) if raw_time.tzinfo else raw_time.replace(tzinfo=timezone.utc)
        else:
            dt_utc = datetime.now(timezone.utc)

        iso_time = dt_utc.strftime("%Y-%m-%dT%H:%M:%SZ")
        self._fp.write(f'        <trkpt lat="{lat:.7f}" lon="{lon:.7f}">\n')
        if ele is not None:
            self._fp.write(f"          <ele>{float(ele):.1f}</ele>\n")
        self._fp.write(f"          <time>{iso_time}</time>\n")
        self._fp.write("        </trkpt>\n")
        self.points_written += 1

        if self.points_written % 5 == 0:
            self._fp.flush()

    def close(self) -> Path | None:
        saved_path = self.file_path
        if self._fp is not None:
            try:
                self._fp.write("      </trkseg>\n")
                self._fp.write("    </trk>\n")
                self._fp.write("</gpx>\n")
                self._fp.flush()
            finally:
                self._fp.close()
                self._fp = None
            print(f"[GPX] Saved {self.points_written} points to: {saved_path}")
        self.active = False
        self.paused = False
        return saved_path


def load_track_points(gpx_path: Path):
    with open(gpx_path, "r", encoding="utf-8") as f:
        gpx = gpxpy.parse(f)

    raw_pts = []
    for trk in gpx.tracks:
        for seg in trk.segments:
            for p in seg.points:
                raw_pts.append(p)

    if not raw_pts:
        raise ValueError(f"לא נמצאו נקודות מסלול בקובץ: {gpx_path}")

    points = []
    for i, p in enumerate(raw_pts):
        speed_mps = 0.0
        bearing_deg = 0.0

        if i > 0:
            prev = raw_pts[i - 1]
            dist_m = geodesic((prev.latitude, prev.longitude), (p.latitude, p.longitude)).meters
            bearing_deg = calc_bearing_deg(prev.latitude, prev.longitude, p.latitude, p.longitude)
            if prev.time and p.time:
                dt = (p.time - prev.time).total_seconds()
                if dt > 0:
                    speed_mps = dist_m / dt
        elif len(raw_pts) > 1:
            nxt = raw_pts[1]
            bearing_deg = calc_bearing_deg(p.latitude, p.longitude, nxt.latitude, nxt.longitude)

        points.append({
            "lat": p.latitude,
            "lon": p.longitude,
            "ele": p.elevation if p.elevation is not None else 0.0,
            "time": p.time,
            "speed_mps": speed_mps,
            "bearing_deg": bearing_deg,
        })

    return points


def calc_bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_lambda = math.radians(lon2 - lon1)

    y = math.sin(d_lambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(d_lambda)
    brng = math.degrees(math.atan2(y, x))
    return (brng + 360.0) % 360.0


def smooth_angle_deg(current_deg: float, target_deg: float, alpha: float) -> float:
    diff = ((target_deg - current_deg + 180.0) % 360.0) - 180.0
    return (current_deg + diff * alpha) % 360.0


def offset_meters(lat_ref: float, lon_ref: float, lat_pt: float, lon_pt: float):
    mean_lat_rad = math.radians((lat_ref + lat_pt) * 0.5)
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * math.cos(mean_lat_rad)

    dx_m = (lon_pt - lon_ref) * meters_per_deg_lon
    dy_m = (lat_pt - lat_ref) * meters_per_deg_lat
    return dx_m, dy_m


def meters_to_latlon(lat_ref: float, lon_ref: float, dx_east_m: float, dy_north_m: float):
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


def resolve_center_tile_and_anchor(lat: float, lon: float, z: int):
    x_cont, y_cont = latlon_to_osm_continuous_xy(lat, lon, z)
    max_idx = (2 ** z) - 1
    ox = max(0, min(max_idx, math.floor(x_cont + BOUNDARY_EPS)))
    oy = max(0, min(max_idx, math.floor(y_cont + BOUNDARY_EPS)))
    frac_x = x_cont - ox
    frac_y = y_cont - oy
    return ox, oy, frac_x, frac_y


def latlon_to_osm_xy(lat: float, lon: float, z: int):
    ox, oy, _, _ = resolve_center_tile_and_anchor(lat, lon, z)
    return ox, oy


def osm_tile_bounds_latlon(ox: int, oy: int, z: int):
    n = 2.0 ** z
    lon_left = (ox / n) * 360.0 - 180.0
    lon_right = ((ox + 1) / n) * 360.0 - 180.0
    lat_top = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * oy / n))))
    lat_bot = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * (oy + 1) / n))))
    return lat_top, lon_left, lat_bot, lon_right


def rotate_screen_around_point(sx: float, sy: float, cx: float, cy: float, angle_deg: float):
    rad = math.radians(angle_deg)
    vx = sx - cx
    vy = sy - cy
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    rx = vx * cos_a + vy * sin_a
    ry = -vx * sin_a + vy * cos_a
    return cx + rx, cy + ry


def tile_bounds_meters(tx: int, ty: int, tile_size_m: float):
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
):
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


class TileStore:
    def __init__(self, font_small, real_tiles_dir: Path, lat0: float, lon0: float):
        self.font_small = font_small
        self.real_tiles_dir = Path(real_tiles_dir)
        self.lat0 = lat0
        self.lon0 = lon0
        self._sim_cache = {}
        self._osm_cache = {}
        self.use_real_map = True

    def set_real_map(self, enabled: bool):
        self.use_real_map = enabled

    def load_sim_tile(self, zoom_idx: int, tx: int, ty: int) -> pygame.Surface:
        key = (zoom_idx, tx, ty)
        if key in self._sim_cache:
            return self._sim_cache[key]

        surf = pygame.Surface((TILE_PX, TILE_PX))
        parity = (abs(tx) + abs(ty)) % 2
        base_color = (26, 35, 48) if parity == 0 else (32, 43, 58)
        surf.fill(base_color)

        step = TILE_PX // 4
        for i in range(1, 4):
            pygame.draw.line(surf, (44, 58, 78), (i * step, 0), (i * step, TILE_PX), 1)
            pygame.draw.line(surf, (44, 58, 78), (0, i * step), (TILE_PX, i * step), 1)

        pygame.draw.rect(surf, (70, 100, 130), (0, 0, TILE_PX, TILE_PX), 1)
        osm_z = SIM_TO_OSM_ZOOM[min(zoom_idx, len(SIM_TO_OSM_ZOOM) - 1)]
        label = self.font_small.render(f"Z{osm_z} [{tx},{ty}]", True, (175, 200, 225))
        surf.blit(label, (8, 8))

        self._sim_cache[key] = surf
        return surf

    def load_osm_tile(self, osm_z: int, ox: int, oy: int):
        key = (osm_z, ox, oy)
        if key in self._osm_cache:
            return self._osm_cache[key]

        primary_candidate = self.real_tiles_dir / str(osm_z) / str(ox) / f"{oy}.png"
        legacy_candidate = self.real_tiles_dir / f"z{osm_z}" / str(ox) / f"{oy}.png"

        chosen = primary_candidate if primary_candidate.exists() else (legacy_candidate if legacy_candidate.exists() else None)
        if chosen is not None and chosen.stat().st_size > 0:
            try:
                raw_img = pygame.image.load(str(chosen)).convert()
                self._osm_cache[key] = raw_img
                return raw_img
            except pygame.error:
                pass

        self._osm_cache[key] = None
        return None


class RAMTileCache:
    def __init__(self, tile_store: TileStore, max_tiles: int = MAX_RAM_TILES):
        self.tile_store = tile_store
        self.max_tiles = max_tiles
        self.tiles = OrderedDict()
        self.total_loads = 0
        self.total_evicts = 0
        self._last_signature = None

    def update_tiles(self, wanted_keys):
        signature = tuple(wanted_keys)
        if signature == self._last_signature:
            return

        wanted_set = set(wanted_keys)
        events = []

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
                new_ordered[k] = self.tile_store.load_sim_tile(k[0], k[1], k[2])
                self.total_loads += 1
                events.append(f"LOAD Z{k[0]}[{k[1]},{k[2]}]")

        while len(new_ordered) > self.max_tiles:
            ev_k, _ = new_ordered.popitem(last=False)
            self.total_evicts += 1
            events.append(f"EVICT Z{ev_k[0]}[{ev_k[1]},{ev_k[2]}]")

        self.tiles = new_ordered
        self._last_signature = tuple(self.tiles.keys())
        if events:
            print(" | ".join(events))


def draw_heading_arrow(surface, cx: int, cy: int, angle_deg_screen: float):
    rad = math.radians(angle_deg_screen)
    tip = (cx + math.sin(rad) * 14, cy - math.cos(rad) * 14)
    left = (cx + math.sin(rad - 2.4) * 10, cy - math.cos(rad - 2.4) * 10)
    right = (cx + math.sin(rad + 2.4) * 10, cy - math.cos(rad + 2.4) * 10)
    pygame.draw.polygon(surface, (0, 230, 140), [tip, left, right])
    pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 3)


def draw_button(surface, rect: pygame.Rect, text: str, font, bg_color, border_color=(95, 130, 170), text_color=(240, 245, 250)):
    pygame.draw.rect(surface, bg_color, rect, border_radius=8)
    pygame.draw.rect(surface, border_color, rect, width=1, border_radius=8)
    lbl = font.render(text, True, text_color)
    lbl_rect = lbl.get_rect(center=rect.center)
    surface.blit(lbl, lbl_rect)


def apply_brightness_overlay(screen: pygame.Surface, brightness_pct: int):
    if brightness_pct >= 100:
        return
    darkness = int(round((100 - brightness_pct) * 2.15))
    darkness = max(0, min(220, darkness))
    dim_surf = pygame.Surface((SCREEN_W, SCREEN_H), pygame.SRCALPHA)
    dim_surf.fill((0, 0, 0, darkness))
    screen.blit(dim_surf, (0, 0))


def main():
    base_dir = Path(__file__).resolve().parent.parent
    gpx_path = base_dir / "data" / "Track02.GPX"
    real_tiles_dir = base_dir / "map_tiles"
    recordings_dir = base_dir / "recordings"

    gpx_points = load_track_points(gpx_path)
    print(f"נטענו {len(gpx_points)} נקודות מתוך {gpx_path.name}")
    print(f"תיקיית אריחים פעילה: {real_tiles_dir} (רמות זום: {SIM_TO_OSM_ZOOM})")

    active_points = list(gpx_points)
    live_points = []
    use_live_gps = False
    last_live_seq = 0
    last_printed_pos = None

    gpx_recorder = GpxRecorder(recordings_dir)
    last_tracked_substate = NavSubState.IDLE_NAV
    last_recorded_sample_key = None

    gps_rx = LiveGpsUdpReceiver(host="0.0.0.0", port=UDP_PORT)
    gps_rx.start()

    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("AMOLED-1.8 Sim Step 4 v2 (Z11..Z16 + Anchored Zoom + GPX)")
    title_font = pygame.font.SysFont("consolas", 18, bold=True)
    font = pygame.font.SysFont("consolas", 14)
    small_font = pygame.font.SysFont("consolas", 12)
    clock = pygame.time.Clock()

    lat0 = active_points[0]["lat"]
    lon0 = active_points[0]["lon"]

    tile_store = TileStore(small_font, real_tiles_dir, lat0, lon0)
    ram_cache = RAMTileCache(tile_store, max_tiles=MAX_RAM_TILES)
    fsm = NavigationStateMachine(boot_duration_sec=1.0)

    idx = 0
    zoom_idx = 4
    heading_up = False
    accum_sec = 0.0
    smoothed_heading_deg = active_points[0]["bearing_deg"]

    # ערכי מבט נוכחיים לשמירת עיגון בזמן שינוי זום
    last_curr_pt = active_points[0]
    last_look_lat = active_points[0]["lat"]
    last_look_lon = active_points[0]["lon"]
    last_active_map_angle = 0.0

    dragging_map = False
    last_drag_pos = (0, 0)
    drag_distance_accum = 0.0

    btn_menu_nav = pygame.Rect(44, 120, 280, 44)
    btn_menu_set = pygame.Rect(44, 178, 280, 44)
    btn_menu_fw = pygame.Rect(44, 236, 280, 44)
    btn_menu_lp = pygame.Rect(44, 294, 280, 44)
    btn_menu_err = pygame.Rect(44, 352, 280, 40)

    btn_sub_back = pygame.Rect(44, 360, 280, 44)
    btn_set_mode = pygame.Rect(44, 124, 280, 42)
    btn_set_zoom = pygame.Rect(44, 176, 280, 42)
    btn_set_bright = pygame.Rect(44, 228, 280, 42)
    btn_set_gps_src = pygame.Rect(44, 280, 280, 42)

    btn_nav_src = pygame.Rect(SCREEN_W - 196, 6, 56, 24)
    btn_nav_set = pygame.Rect(SCREEN_W - 134, 6, 52, 24)
    btn_nav_bright = pygame.Rect(SCREEN_W - 76, 6, 68, 24)

    btn_nav_rec = pygame.Rect(6, SCREEN_H - 42, 102, 34)
    btn_nav_stop = pygame.Rect(114, SCREEN_H - 42, 68, 34)
    btn_nav_center = pygame.Rect(188, SCREEN_H - 42, 86, 34)
    btn_nav_menu = pygame.Rect(280, SCREEN_H - 42, 82, 34)

    def apply_zoom_preserving_look(new_zoom_idx: int):
        nonlocal zoom_idx
        if new_zoom_idx == zoom_idx:
            return
        new_px_per_m = SCREEN_W / ZOOM_LEVELS_M[new_zoom_idx]

        # חשב היכן נמצאת נקודת המבט הנצפית ביחס לרוכב במטרים
        dx_look_m, dy_look_m = offset_meters(
            last_curr_pt["lat"],
            last_curr_pt["lon"],
            last_look_lat,
            last_look_lon,
        )

        # המר את ההיסט המטרי לפיקסלי מסך ברמת הזום החדשה
        new_wx_px = -dx_look_m * new_px_per_m
        new_wy_px = dy_look_m * new_px_per_m

        if heading_up:
            rad_h = math.radians(last_active_map_angle)
            new_pan_dx = new_wx_px * math.cos(rad_h) - new_wy_px * math.sin(rad_h)
            new_pan_dy = new_wx_px * math.sin(rad_h) + new_wy_px * math.cos(rad_h)
        else:
            new_pan_dx, new_pan_dy = new_wx_px, new_wy_px

        fsm.pan_offset_px = [new_pan_dx, new_pan_dy]
        fsm.pan_active = math.hypot(new_pan_dx, new_pan_dy) >= 1.0
        zoom_idx = new_zoom_idx

    def recenter_view():
        fsm.recenter_map()
        if hasattr(fsm, "pan_offset_px"):
            fsm.pan_offset_px = [0.0, 0.0]

    def sync_gpx_recorder_with_fsm(current_pt: dict | None = None):
        nonlocal last_tracked_substate, last_recorded_sample_key
        sub = fsm.nav_substate
        if sub != last_tracked_substate:
            if sub == NavSubState.RECORDING and not gpx_recorder.active:
                gpx_recorder.start_new()
                last_recorded_sample_key = None
            elif sub == NavSubState.RECORDING and gpx_recorder.active and gpx_recorder.paused:
                gpx_recorder.set_paused(False)
            elif sub == NavSubState.PAUSED and gpx_recorder.active:
                gpx_recorder.set_paused(True)
            elif sub == NavSubState.IDLE_NAV and gpx_recorder.active:
                gpx_recorder.close()
                last_recorded_sample_key = None
            last_tracked_substate = sub

        if sub == NavSubState.RECORDING and gpx_recorder.active and not gpx_recorder.paused and current_pt is not None:
            sample_key = (
                round(float(current_pt["lat"]), 7),
                round(float(current_pt["lon"]), 7),
                str(current_pt.get("time")),
            )
            if sample_key != last_recorded_sample_key:
                last_recorded_sample_key = sample_key
                gpx_recorder.record_point(current_pt)

    def switch_gps_source(live: bool):
        nonlocal use_live_gps, active_points, idx, lat0, lon0, smoothed_heading_deg, last_recorded_sample_key
        if live == use_live_gps:
            return
        if fsm.nav_substate != NavSubState.IDLE_NAV:
            fsm.stop_recording()
            sync_gpx_recorder_with_fsm(None)
        use_live_gps = live
        last_recorded_sample_key = None
        if use_live_gps:
            snap = gps_rx.get_snapshot()
            if snap["point"] is not None and not live_points:
                live_points.append(snap["point"])
            active_points = live_points if live_points else [gpx_points[0]]
            idx = len(active_points) - 1
            print("[SRC] Switched GPS source to LIVE UDP (iPhone)")
        else:
            active_points = list(gpx_points)
            idx = 0
            print("[SRC] Switched GPS source to GPX File")
        lat0 = active_points[0]["lat"]
        lon0 = active_points[0]["lon"]
        tile_store.lat0 = lat0
        tile_store.lon0 = lon0
        ram_cache._last_signature = None
        smoothed_heading_deg = active_points[idx]["bearing_deg"]

    running = True
    try:
        while running:
            dt_frame = clock.tick(30) / 1000.0
            fsm.update(dt_frame)
            gps_snap = gps_rx.get_snapshot()

            if gps_snap["point"] is not None and gps_snap["seq"] != last_live_seq:
                last_live_seq = gps_snap["seq"]
                pt = gps_snap["point"]
                live_points.append(pt)
                print(f"[GPS-LIVE] Lat: {pt['lat']:.6f}, Lon: {pt['lon']:.6f} | Speed: {pt['speed_mps'] * 3.6:.1f} km/h")
                if use_live_gps:
                    active_points = live_points
                    idx = len(active_points) - 1
                    if len(active_points) == 1:
                        lat0 = active_points[0]["lat"]
                        lon0 = active_points[0]["lon"]
                        tile_store.lat0 = lat0
                        tile_store.lon0 = lon0
                        ram_cache._last_signature = None
                    if fsm.state in (SystemState.NAV_RECORDING, SystemState.SETTINGS):
                        fsm.on_new_track_sample(idx)

            if not use_live_gps:
                if fsm.state == SystemState.SETTINGS and fsm.nav_substate == NavSubState.RECORDING:
                    accum_sec += dt_frame
                    while accum_sec >= TICK_SECONDS:
                        accum_sec -= TICK_SECONDS
                        idx = (idx + 1) if idx < len(active_points) - 1 else 0
                        fsm.on_new_track_sample(idx)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        if fsm.state == SystemState.NAV_RECORDING:
                            fsm.transition_to(SystemState.MAIN_MENU, "ESC")
                        elif fsm.state == SystemState.SETTINGS:
                            target = fsm.prev_state if fsm.prev_state == SystemState.NAV_RECORDING else SystemState.MAIN_MENU
                            fsm.transition_to(target, "Back from Settings")
                        elif fsm.state == SystemState.LOW_POWER:
                            fsm.transition_to(SystemState.MAIN_MENU, "ESC")
                        elif fsm.state == SystemState.ERROR:
                            fsm.recover_from_error()

                    elif fsm.state == SystemState.MAIN_MENU:
                        if event.key in (pygame.K_1, pygame.K_RETURN):
                            fsm.transition_to(SystemState.NAV_RECORDING, "Start Nav")
                        elif event.key == pygame.K_2:
                            fsm.transition_to(SystemState.SETTINGS, "Open Settings")
                        elif event.key == pygame.K_3:
                            fsm.transition_to(SystemState.FIRMWARE_UPDATE, "Firmware Update")
                        elif event.key == pygame.K_4:
                            fsm.transition_to(SystemState.LOW_POWER, "Manual Low Power")
                        elif event.key == pygame.K_l:
                            switch_gps_source(not use_live_gps)
                        elif event.key == pygame.K_e:
                            fsm.trigger_error("Simulated SD/Sensor Error")

                    elif fsm.state == SystemState.NAV_RECORDING:
                        if event.key == pygame.K_UP:
                            apply_zoom_preserving_look(min(len(ZOOM_LEVELS_M) - 1, zoom_idx + 1))
                        elif event.key == pygame.K_DOWN:
                            apply_zoom_preserving_look(max(0, zoom_idx - 1))
                        elif event.key == pygame.K_m:
                            heading_up = not heading_up
                            smoothed_heading_deg = active_points[idx]["bearing_deg"]
                        elif event.key == pygame.K_t:
                            tile_store.set_real_map(not tile_store.use_real_map)
                        elif event.key == pygame.K_l:
                            switch_gps_source(not use_live_gps)
                        elif event.key == pygame.K_SPACE:
                            fsm.toggle_record_or_pause(idx)
                        elif event.key == pygame.K_s:
                            fsm.stop_recording()
                        elif event.key == pygame.K_c:
                            recenter_view()
                        elif event.key == pygame.K_b:
                            fsm.cycle_brightness()
                        elif event.key == pygame.K_g:
                            fsm.transition_to(SystemState.SETTINGS, "Quick Settings")
                        elif event.key == pygame.K_RIGHT and not use_live_gps:
                            idx = min(len(active_points) - 1, idx + 1)
                            fsm.on_new_track_sample(idx)
                        elif event.key == pygame.K_LEFT and not use_live_gps:
                            idx = max(0, idx - 1)

                    elif fsm.state == SystemState.SETTINGS:
                        if event.key == pygame.K_m:
                            heading_up = not heading_up
                        elif event.key == pygame.K_UP:
                            apply_zoom_preserving_look(min(len(ZOOM_LEVELS_M) - 1, zoom_idx + 1))
                        elif event.key == pygame.K_DOWN:
                            apply_zoom_preserving_look(max(0, zoom_idx - 1))
                        elif event.key == pygame.K_b:
                            fsm.cycle_brightness()
                        elif event.key == pygame.K_l:
                            switch_gps_source(not use_live_gps)

                    elif fsm.state == SystemState.LOW_POWER:
                        if event.key == pygame.K_SPACE:
                            fsm.transition_to(fsm.prev_state, "Wake")

                    elif fsm.state == SystemState.FIRMWARE_UPDATE:
                        if event.key == pygame.K_RETURN and fsm.firmware_progress_pct >= 100:
                            fsm.transition_to(SystemState.POWER_ON, "Reboot after FW")

                elif event.type == pygame.MOUSEBUTTONDOWN and event.button == 1:
                    pos = event.pos
                    if fsm.state == SystemState.MAIN_MENU:
                        if btn_menu_nav.collidepoint(pos):
                            fsm.transition_to(SystemState.NAV_RECORDING, "Touch Nav")
                        elif btn_menu_set.collidepoint(pos):
                            fsm.transition_to(SystemState.SETTINGS, "Touch Settings")
                        elif btn_menu_fw.collidepoint(pos):
                            fsm.transition_to(SystemState.FIRMWARE_UPDATE, "Touch FW")
                        elif btn_menu_lp.collidepoint(pos):
                            fsm.transition_to(SystemState.LOW_POWER, "Touch LowPower")
                        elif btn_menu_err.collidepoint(pos):
                            fsm.trigger_error("Simulated Hardware Fault")

                    elif fsm.state == SystemState.SETTINGS:
                        if btn_set_mode.collidepoint(pos):
                            heading_up = not heading_up
                        elif btn_set_zoom.collidepoint(pos):
                            apply_zoom_preserving_look((zoom_idx + 1) % len(ZOOM_LEVELS_M))
                        elif btn_set_bright.collidepoint(pos):
                            fsm.cycle_brightness()
                        elif btn_set_gps_src.collidepoint(pos):
                            switch_gps_source(not use_live_gps)
                        elif btn_sub_back.collidepoint(pos):
                            target = fsm.prev_state if fsm.prev_state == SystemState.NAV_RECORDING else SystemState.MAIN_MENU
                            fsm.transition_to(target, "Save & Back")

                    elif fsm.state == SystemState.LOW_POWER:
                        fsm.transition_to(fsm.prev_state, "Touch Wake")

                    elif fsm.state == SystemState.FIRMWARE_UPDATE:
                        if btn_sub_back.collidepoint(pos):
                            target = SystemState.POWER_ON if fsm.firmware_progress_pct >= 100 else SystemState.MAIN_MENU
                            fsm.transition_to(target, "FW Exit")

                    elif fsm.state == SystemState.ERROR:
                        if btn_sub_back.collidepoint(pos):
                            fsm.recover_from_error()

                    elif fsm.state == SystemState.NAV_RECORDING:
                        if btn_nav_src.collidepoint(pos):
                            switch_gps_source(not use_live_gps)
                        elif btn_nav_set.collidepoint(pos):
                            fsm.transition_to(SystemState.SETTINGS, "Touch Quick Settings")
                        elif btn_nav_bright.collidepoint(pos):
                            fsm.cycle_brightness()
                        elif btn_nav_rec.collidepoint(pos):
                            fsm.toggle_record_or_pause(idx)
                        elif btn_nav_stop.collidepoint(pos):
                            fsm.stop_recording()
                        elif btn_nav_center.collidepoint(pos):
                            recenter_view()
                        elif btn_nav_menu.collidepoint(pos):
                            fsm.transition_to(SystemState.MAIN_MENU, "Touch Menu")
                        elif 58 <= pos[1] <= SCREEN_H - 48:
                            dragging_map = True
                            last_drag_pos = pos
                            drag_distance_accum = 0.0

                elif event.type == pygame.MOUSEMOTION and dragging_map:
                    if fsm.state == SystemState.NAV_RECORDING:
                        dx = event.pos[0] - last_drag_pos[0]
                        dy = event.pos[1] - last_drag_pos[1]
                        last_drag_pos = event.pos
                        drag_distance_accum += math.hypot(dx, dy)
                        if drag_distance_accum >= 3.0:
                            fsm.apply_touch_pan(dx, dy)

                elif event.type == pygame.MOUSEBUTTONUP and event.button == 1:
                    dragging_map = False

            curr_active_pt = active_points[idx] if active_points else None
            sync_gpx_recorder_with_fsm(curr_active_pt)

            screen.fill((18, 24, 34))

            if fsm.state == SystemState.POWER_ON:
                pygame.draw.rect(screen, (28, 38, 54), (34, 150, 300, 140), border_radius=12)
                screen.blit(title_font.render("AMOLED-1.8 NAV", True, (0, 230, 140)), (102, 175))
                screen.blit(font.render("POWER_ON: Self Check...", True, (220, 230, 240)), (86, 212))
                bar_w = int(240 * min(1.0, fsm.boot_elapsed_sec / fsm.boot_duration_sec))
                pygame.draw.rect(screen, (45, 60, 82), (64, 248, 240, 14), border_radius=6)
                pygame.draw.rect(screen, (0, 210, 130), (64, 248, bar_w, 14), border_radius=6)

            elif fsm.state == SystemState.MAIN_MENU:
                session_num = getattr(fsm, "session_counter", 1)
                src_txt = "LIVE-UDP" if use_live_gps else "GPX"
                udp_txt = f"UDP:{gps_snap['sentences']}msg" if gps_snap["sentences"] > 0 else f"UDP:{UDP_PORT} wait"
                screen.blit(title_font.render("MAIN MENU", True, (240, 245, 250)), (130, 28))
                screen.blit(small_font.render(f"SRC:{src_txt} | {udp_txt} | S#{session_num}", True, (150, 185, 215)), (44, 62))
                nav_lbl = "[1] Resume Navigation" if fsm.recorded_points_count > 0 else "[1] Start Navigation"
                draw_button(screen, btn_menu_nav, nav_lbl, font, (28, 82, 62), (0, 200, 130))
                draw_button(screen, btn_menu_set, "[2] Settings", font, (32, 48, 70))
                draw_button(screen, btn_menu_fw, "[3] Firmware Update", font, (32, 48, 70))
                draw_button(screen, btn_menu_lp, "[4] Low Power / Sleep", font, (32, 48, 70))
                draw_button(screen, btn_menu_err, "[E] Test Error State", small_font, (75, 34, 40), (190, 80, 90))

            elif fsm.state == SystemState.SETTINGS:
                screen.blit(title_font.render("SETTINGS", True, (240, 245, 250)), (136, 34))
                if fsm.nav_substate == NavSubState.RECORDING:
                    screen.blit(small_font.render(f"Recording active ({gpx_recorder.points_written}pt)", True, (0, 230, 130)), (78, 68))
                mode_txt = "HEAD-UP" if heading_up else "NORTH-UP"
                src_lbl = "LIVE UDP (iPhone)" if use_live_gps else "GPX Simulation"
                draw_button(screen, btn_set_mode, f"Map Mode: {mode_txt} [M]", font, (32, 48, 70))
                draw_button(screen, btn_set_zoom, f"Default Zoom: {ZOOM_NAMES[zoom_idx]}", font, (32, 48, 70))
                draw_button(screen, btn_set_bright, f"Brightness: {fsm.brightness_pct}% [B]", font, (32, 48, 70))
                draw_button(screen, btn_set_gps_src, f"GPS: {src_lbl} [L]", font, (28, 68, 92))
                back_lbl = "Back to Navigation [ESC]" if fsm.prev_state == SystemState.NAV_RECORDING else "Back to Menu [ESC]"
                draw_button(screen, btn_sub_back, back_lbl, font, (28, 78, 60), (0, 200, 130))

            elif fsm.state == SystemState.LOW_POWER:
                screen.fill((8, 11, 16))
                screen.blit(title_font.render("LOW POWER / SLEEP", True, (130, 175, 210)), (84, 165))
                screen.blit(font.render("Screen Dimmed & Map Paused", True, (140, 160, 180)), (68, 205))
                screen.blit(small_font.render("Tap screen or press SPACE to wake", True, (110, 135, 160)), (66, 242))

            elif fsm.state == SystemState.FIRMWARE_UPDATE:
                screen.blit(title_font.render("FIRMWARE UPDATE", True, (255, 195, 70)), (96, 56))
                screen.blit(font.render("Nav & Tiles Suspended", True, (210, 220, 230)), (92, 110))
                bar_w = int(260 * (fsm.firmware_progress_pct / 100.0))
                pygame.draw.rect(screen, (40, 52, 70), (54, 170, 260, 22), border_radius=8)
                pygame.draw.rect(screen, (245, 175, 50), (54, 170, bar_w, 22), border_radius=8)
                screen.blit(font.render(f"Progress: {fsm.firmware_progress_pct}%", True, (240, 245, 250)), (126, 206))
                btn_lbl = "Reboot Device" if fsm.firmware_progress_pct >= 100 else "Cancel Update"
                draw_button(screen, btn_sub_back, btn_lbl, font, (42, 58, 82))

            elif fsm.state == SystemState.ERROR:
                screen.fill((36, 16, 20))
                screen.blit(title_font.render("SYSTEM ERROR", True, (255, 100, 110)), (112, 70))
                screen.blit(font.render(fsm.error_message or "Critical Fault", True, (245, 210, 215)), (56, 145))
                draw_button(screen, btn_sub_back, "Acknowledge & Menu", font, (95, 36, 44), (220, 100, 110))

            elif fsm.state == SystemState.NAV_RECORDING:
                if not use_live_gps:
                    accum_sec += dt_frame
                    while accum_sec >= TICK_SECONDS:
                        accum_sec -= TICK_SECONDS
                        idx = (idx + 1) if idx < len(active_points) - 1 else 0
                        fsm.on_new_track_sample(idx)
                        sync_gpx_recorder_with_fsm(active_points[idx])

                curr = active_points[idx]
                pos_key = (round(curr["lat"], 6), round(curr["lon"], 6))
                if pos_key != last_printed_pos:
                    last_printed_pos = pos_key
                    src_tag = "LIVE" if use_live_gps else f"GPX[{idx}]"
                    print(f"[{src_tag}] Lat: {curr['lat']:.6f}, Lon: {curr['lon']:.6f}")

                smoothed_heading_deg = smooth_angle_deg(
                    smoothed_heading_deg,
                    curr["bearing_deg"],
                    HEADING_SMOOTH_FACTOR,
                )
                active_map_angle = smoothed_heading_deg if heading_up else 0.0

                view_width_m = ZOOM_LEVELS_M[zoom_idx]
                tile_size_m = TILE_SIZE_M[zoom_idx]
                px_per_m = SCREEN_W / view_width_m

                pan_dx_px, pan_dy_px = fsm.pan_offset_px
                if heading_up:
                    rad_h = math.radians(-active_map_angle)
                    wx_px = pan_dx_px * math.cos(rad_h) - pan_dy_px * math.sin(rad_h)
                    wy_px = pan_dx_px * math.sin(rad_h) + pan_dy_px * math.cos(rad_h)
                else:
                    wx_px, wy_px = pan_dx_px, pan_dy_px

                # היסט מטרי של מרכז התצוגה ביחס לרוכב (חיובי = מזרח/צפון)
                east_m = -wx_px / px_per_m
                north_m = wy_px / px_per_m
                look_lat, look_lon = meters_to_latlon(curr["lat"], curr["lon"], east_m, north_m)

                last_curr_pt = curr
                last_look_lat = look_lat
                last_look_lon = look_lon
                last_active_map_angle = active_map_angle

                center_tx, center_ty, wanted_keys = select_top5_tiles(
                    look_lat,
                    look_lon,
                    curr["bearing_deg"],
                    zoom_idx,
                    lat0,
                    lon0,
                    tile_size_m,
                    max_tiles=MAX_RAM_TILES,
                )
                ram_cache.update_tiles(wanted_keys)

                screen.fill((0, 0, 0))

                side_px = max(1, int(round(tile_size_m * px_per_m)))
                diag_px = int(math.ceil(math.hypot(SCREEN_W, SCREEN_H))) + side_px * 2 + 40
                if diag_px % 2 == 1:
                    diag_px += 1

                world_surf = pygame.Surface((diag_px, diag_px))
                world_surf.fill((0, 0, 0))
                w_cx = diag_px // 2
                w_cy = diag_px // 2

                # עיגון אחיד של האריחים סביב נקודת המבט הנצפית (look_lat, look_lon) במרכז המסך (CENTER_X, CENTER_Y)
                if tile_store.use_real_map:
                    osm_z = SIM_TO_OSM_ZOOM[min(zoom_idx, len(SIM_TO_OSM_ZOOM) - 1)]
                    center_ox, center_oy, _, _ = resolve_center_tile_and_anchor(look_lat, look_lon, osm_z)
                    lat_t0, lon_l0, lat_b0, lon_r0 = osm_tile_bounds_latlon(center_ox, center_oy, osm_z)
                    osm_w_m, osm_h_m = offset_meters(lat_b0, lon_l0, lat_t0, lon_r0)
                    osm_tile_m = max(10.0, min(abs(osm_w_m), abs(osm_h_m)))
                    radius_tiles = max(2, int(math.ceil((diag_px / px_per_m) / osm_tile_m)) + 1)

                    for ox in range(center_ox - radius_tiles, center_ox + radius_tiles + 1):
                        for oy in range(center_oy - radius_tiles, center_oy + radius_tiles + 1):
                            lat_t, lon_l, lat_b, lon_r = osm_tile_bounds_latlon(ox, oy, osm_z)
                            dx_l, dy_t = offset_meters(look_lat, look_lon, lat_t, lon_l)
                            dx_r, dy_b = offset_meters(look_lat, look_lon, lat_b, lon_r)

                            x1 = int(round(w_cx + dx_l * px_per_m))
                            y1 = int(round(w_cy - dy_t * px_per_m))
                            x2 = int(round(w_cx + dx_r * px_per_m))
                            y2 = int(round(w_cy - dy_b * px_per_m))

                            rect_w = max(1, (x2 - x1) + 1)
                            rect_h = max(1, (y2 - y1) + 1)

                            raw_img = tile_store.load_osm_tile(osm_z, ox, oy)
                            if raw_img is None:
                                pygame.draw.rect(world_surf, (0, 0, 0), pygame.Rect(x1, y1, rect_w, rect_h))
                            else:
                                scaled = pygame.transform.smoothscale(raw_img, (rect_w, rect_h))
                                world_surf.blit(scaled, (x1, y1))
                else:
                    for (_, tx, ty), tile_surf in ram_cache.tiles.items():
                        x_min_m, x_max_m, y_min_m, y_max_m = tile_bounds_meters(tx, ty, tile_size_m)
                        lat_top, lon_left = meters_to_latlon(lat0, lon0, x_min_m, y_max_m)
                        lat_bot, lon_right = meters_to_latlon(lat0, lon0, x_max_m, y_min_m)

                        dx_left, dy_top = offset_meters(look_lat, look_lon, lat_top, lon_left)
                        dx_right, dy_bot = offset_meters(look_lat, look_lon, lat_bot, lon_right)

                        x1 = int(round(w_cx + dx_left * px_per_m))
                        y1 = int(round(w_cy - dy_top * px_per_m))
                        x2 = int(round(w_cx + dx_right * px_per_m))
                        y2 = int(round(w_cy - dy_bot * px_per_m))

                        scaled = pygame.transform.scale(tile_surf, (max(1, (x2 - x1) + 1), max(1, (y2 - y1) + 1)))
                        world_surf.blit(scaled, (x1, y1))

                if heading_up:
                    rotated_world = pygame.transform.rotate(world_surf, active_map_angle)
                    rot_rect = rotated_world.get_rect(center=(CENTER_X, CENTER_Y))
                    screen.blit(rotated_world, rot_rect.topleft)
                else:
                    screen.blit(world_surf, (CENTER_X - w_cx, CENTER_Y - w_cy))

                # ציור המסלול המוקלט ביחס לאותה נקודת עיגון (look_lat, look_lon)
                if len(fsm.recorded_points) > 1:
                    rec_screen_pts = []
                    for pt_idx in fsm.recorded_points:
                        if 0 <= pt_idx < len(active_points):
                            p = active_points[pt_idx]
                            dx_m, dy_m = offset_meters(look_lat, look_lon, p["lat"], p["lon"])
                            ux = CENTER_X + dx_m * px_per_m
                            uy = CENTER_Y - dy_m * px_per_m
                            if heading_up:
                                ux, uy = rotate_screen_around_point(ux, uy, CENTER_X, CENTER_Y, active_map_angle)
                            rec_screen_pts.append((ux, uy))

                    if len(rec_screen_pts) > 1:
                        trail_color = (235, 55, 65) if fsm.nav_substate == NavSubState.RECORDING else (65, 155, 245)
                        pygame.draw.lines(screen, trail_color, False, rec_screen_pts, 4)

                # מיקום הרוכב הנוכחי על גבי המפה הנצפית
                rider_dx_m, rider_dy_m = offset_meters(look_lat, look_lon, curr["lat"], curr["lon"])
                rider_sx = CENTER_X + rider_dx_m * px_per_m
                rider_sy = CENTER_Y - rider_dy_m * px_per_m
                if heading_up:
                    rider_sx, rider_sy = rotate_screen_around_point(rider_sx, rider_sy, CENTER_X, CENTER_Y, active_map_angle)

                arrow_angle = (curr["bearing_deg"] - active_map_angle) % 360.0 if heading_up else curr["bearing_deg"]
                draw_heading_arrow(screen, int(round(rider_sx)), int(round(rider_sy)), arrow_angle)

                speed_kmh = curr["speed_mps"] * 3.6
                mode_str = "H-UP" if heading_up else "N-UP"
                sub_colors = {
                    NavSubState.IDLE_NAV: (160, 195, 225),
                    NavSubState.RECORDING: (0, 230, 130),
                    NavSubState.PAUSED: (255, 195, 65),
                }
                session_num = getattr(fsm, "session_counter", 1)

                pygame.draw.rect(screen, (18, 23, 31), (0, 0, SCREEN_W, 56))
                pygame.draw.rect(screen, (18, 23, 31), (0, SCREEN_H - 48, SCREEN_W, 48))

                screen.blit(font.render(f"{ZOOM_NAMES[zoom_idx]}|{mode_str}", True, (240, 245, 250)), (8, 8))

                src_lbl = "LIVE" if use_live_gps else "GPX"
                src_bg = (24, 92, 65) if (use_live_gps and gps_snap["age_sec"] < 4.0) else ((120, 75, 24) if use_live_gps else (34, 48, 68))
                draw_button(screen, btn_nav_src, f"{src_lbl}[L]", small_font, src_bg)
                draw_button(screen, btn_nav_set, "SET[G]", small_font, (34, 48, 68))
                draw_button(screen, btn_nav_bright, f"BRT {fsm.brightness_pct}%", small_font, (34, 48, 68))

                if use_live_gps:
                    age_s = gps_snap["age_sec"]
                    fix_txt = f"FIX:{age_s:.1f}s" if gps_snap["point"] else f"WAIT UDP:{UDP_PORT}"
                    status_line = f"{fsm.nav_substate.value[:4]} | {fix_txt} | {speed_kmh:4.1f}km/h"
                else:
                    status_line = f"{fsm.nav_substate.value[:4]} | S#{session_num}:{gpx_recorder.points_written}pt | {speed_kmh:4.1f}km/h"
                screen.blit(small_font.render(status_line, True, sub_colors[fsm.nav_substate]), (8, 34))

                is_panned = math.hypot(pan_dx_px, pan_dy_px) >= 1.0 or getattr(fsm, "pan_active", False)
                coord_bg = pygame.Surface((246, 20), pygame.SRCALPHA)
                coord_bg.fill((14, 19, 26, 190))
                screen.blit(coord_bg, (6, 60))
                coord_prefix = "PAN " if is_panned else ""
                coord_txt = f"{coord_prefix}{look_lat:.6f}, {look_lon:.6f}"
                screen.blit(small_font.render(coord_txt, True, (255, 210, 110) if is_panned else (185, 225, 245)), (10, 63))

                if fsm.nav_substate == NavSubState.IDLE_NAV:
                    rec_lbl, rec_bg = "REC [SPACE]", (26, 95, 65)
                elif fsm.nav_substate == NavSubState.RECORDING:
                    rec_lbl, rec_bg = "PAUSE [SPC]", (130, 92, 22)
                else:
                    rec_lbl, rec_bg = "RESUME [SP]", (26, 95, 65)

                draw_button(screen, btn_nav_rec, rec_lbl, small_font, rec_bg)
                draw_button(screen, btn_nav_stop, "STOP [S]", small_font, (85, 36, 42))
                center_bg = (36, 92, 135) if is_panned else (30, 42, 58)
                draw_button(screen, btn_nav_center, "CENTER [C]", small_font, center_bg)
                draw_button(screen, btn_nav_menu, "MENU [ESC]", small_font, (38, 50, 68))

            apply_brightness_overlay(screen, fsm.brightness_pct)
            pygame.display.flip()
    finally:
        gpx_recorder.close()
        gps_rx.stop()
        pygame.quit()


if __name__ == "__main__":
    main()