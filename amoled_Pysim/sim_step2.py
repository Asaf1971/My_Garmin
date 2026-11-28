from pathlib import Path
import math
from collections import OrderedDict
import gpxpy
from geopy.distance import geodesic
import pygame

# --- מידות מסך AMOLED-1.8 ---
SCREEN_W = 368
SCREEN_H = 448
CENTER_X = SCREEN_W // 2
CENTER_Y = SCREEN_H // 2

# --- 4 רמות זום: רוחב תצוגה במטרים וגודל צד של אריח תא שטח במטרים ---
ZOOM_LEVELS_M = [12000.0, 2500.0, 600.0, 150.0]
ZOOM_NAMES = ["Z0: 12km", "Z1: 2.5km", "Z2: 600m", "Z3: 150m"]
TILE_SIZE_M = [8000.0, 2000.0, 500.0, 150.0]
TILE_PX = 256

# --- מיפוי רמות זום של הסימולטור לאריחי OSM מקומיים (ב-data/real_tiles) ---
SIM_TO_OSM_ZOOM = [12, 14, 16, 17]

MAX_RAM_TILES = 5  # אריח נוכחי + עד 4 אריחים גמישים (כולל אלכסונים)
TICK_SECONDS = 1.0  # קצב רענון תואם Strava (פעם בשנייה)
HEADING_SMOOTH_FACTOR = 0.18  # החלקת כיוון מפה למניעת תנודות חדות של GPS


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
    """החלקה מעגלית של זווית בטווח [0, 360) ללא קפיצות סביב 0/360"""
    diff = ((target_deg - current_deg + 180.0) % 360.0) - 180.0
    return (current_deg + diff * alpha) % 360.0


def offset_meters(lat_ref: float, lon_ref: float, lat_pt: float, lon_pt: float):
    """מחזיר (dx_east_m, dy_north_m) של נקודה יחסית לנקודת הייחוס במטרים"""
    mean_lat_rad = math.radians((lat_ref + lat_pt) * 0.5)
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * math.cos(mean_lat_rad)

    dx_m = (lon_pt - lon_ref) * meters_per_deg_lon
    dy_m = (lat_pt - lat_ref) * meters_per_deg_lat
    return dx_m, dy_m


def meters_to_latlon(lat_ref: float, lon_ref: float, dx_east_m: float, dy_north_m: float):
    """ממיר הזזה (dx_east_m, dy_north_m) מנקודת ייחוס לקואורדינטות (lat, lon)"""
    mean_lat_rad = math.radians(lat_ref)
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * math.cos(mean_lat_rad)

    lat = lat_ref + (dy_north_m / meters_per_deg_lat)
    lon = lon_ref + (dx_east_m / meters_per_deg_lon)
    return lat, lon


def latlon_to_osm_xy(lat: float, lon: float, z: int):
    lat_rad = math.radians(lat)
    n = 2.0 ** z
    xtile = int((lon + 180.0) / 360.0 * n)
    ytile = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return xtile, ytile


def osm_tile_bounds_latlon(ox: int, oy: int, z: int):
    """מחזיר (lat_top, lon_left, lat_bot, lon_right) של אריח OSM (ox, oy) בזום z"""
    n = 2.0 ** z
    lon_left = (ox / n) * 360.0 - 180.0
    lon_right = ((ox + 1) / n) * 360.0 - 180.0
    lat_top = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * oy / n))))
    lat_bot = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * (oy + 1) / n))))
    return lat_top, lon_left, lat_bot, lon_right


def rotate_screen_around_center(sx: float, sy: float, angle_deg: float):
    """
    מסובב נקודת מסך (sx, sy) סביב (CENTER_X, CENTER_Y) כך שכיוון angle_deg
    (0=צפון, 90=מזרח) יפנה למעלה (0, -1) על המסך.
    """
    rad = math.radians(angle_deg)
    vx = sx - CENTER_X
    vy = sy - CENTER_Y
    cos_a = math.cos(rad)
    sin_a = math.sin(rad)
    rx = vx * cos_a + vy * sin_a
    ry = -vx * sin_a + vy * cos_a
    return CENTER_X + rx, CENTER_Y + ry


def tile_bounds_meters(tx: int, ty: int, tile_size_m: float):
    """מחזיר (x_min_m, x_max_m, y_min_m, y_max_m) יחסית לנקודת העוגן (lat0, lon0)"""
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
    """
    בחירה גמישה של עד 5 אריחים ב-RAM:
    1. האריח הנוכחי (tx, ty) שבו נמצא הרוכב
    2. עד 4 אריחים סמוכים/אלכסוניים (כולל N/S/E/W ו-NE/NW/SE/SW) לפי קרבה לגבולות וכיוון תנועה
    """
    dx_from_origin, dy_from_origin = offset_meters(lat0, lon0, lat, lon)
    tx = math.floor(dx_from_origin / tile_size_m)
    ty = math.floor(dy_from_origin / tile_size_m)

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
    """מחסן אריחים מקומי התומך במפה מדומה ובמטמון אריחי מפה אמיתיים (data/real_tiles)"""

    def __init__(self, font_small, real_tiles_dir: Path, lat0: float, lon0: float):
        self.font_small = font_small
        self.real_tiles_dir = real_tiles_dir
        self.lat0 = lat0
        self.lon0 = lon0
        self._sim_cache = {}
        self._osm_cache = {}
        self.use_real_map = False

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
        label = self.font_small.render(f"Z{zoom_idx} [{tx},{ty}]", True, (175, 200, 225))
        surf.blit(label, (8, 8))

        self._sim_cache[key] = surf
        return surf

    def load_osm_tile(self, zoom_idx: int, ox: int, oy: int):
        key = (zoom_idx, ox, oy)
        if key in self._osm_cache:
            return self._osm_cache[key]

        candidate = self.real_tiles_dir / f"z{zoom_idx}" / str(ox) / f"{oy}.png"
        if candidate.exists() and candidate.stat().st_size > 0:
            try:
                raw_img = pygame.image.load(str(candidate)).convert()
                self._osm_cache[key] = raw_img
                return raw_img
            except pygame.error:
                pass

        self._osm_cache[key] = None
        return None


class RAMTileCache:
    """מנהל עד 5 אריחים ב-RAM: האריח הנוכחי + 4 האריחים הרלוונטיים ביותר"""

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


def main():
    base_dir = Path(__file__).resolve().parent.parent
    gpx_path = base_dir / "data" / "Track01.GPX"
    real_tiles_dir = base_dir / "data" / "real_tiles"

    points = load_track_points(gpx_path)
    print(f"נטענו {len(points)} נקודות מתוך {gpx_path.name}")

    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("AMOLED-1.8 Sim Step 2 (5 Tiles + Aligned Real Map)")
    font = pygame.font.SysFont("consolas", 15)
    small_font = pygame.font.SysFont("consolas", 12)
    clock = pygame.time.Clock()

    lat0 = points[0]["lat"]
    lon0 = points[0]["lon"]

    tile_store = TileStore(small_font, real_tiles_dir, lat0, lon0)
    ram_cache = RAMTileCache(tile_store, max_tiles=MAX_RAM_TILES)

    idx = 0
    zoom_idx = 2
    heading_up = False
    paused = False
    accum_sec = 0.0
    smoothed_heading_deg = points[0]["bearing_deg"]

    running = True
    while running:
        dt_frame = clock.tick(30) / 1000.0

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_UP:
                    zoom_idx = min(len(ZOOM_LEVELS_M) - 1, zoom_idx + 1)
                elif event.key == pygame.K_DOWN:
                    zoom_idx = max(0, zoom_idx - 1)
                elif event.key == pygame.K_m:
                    heading_up = not heading_up
                    smoothed_heading_deg = points[idx]["bearing_deg"]
                elif event.key == pygame.K_t:
                    tile_store.set_real_map(not tile_store.use_real_map)
                elif event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_RIGHT:
                    idx = min(len(points) - 1, idx + 1)
                elif event.key == pygame.K_LEFT:
                    idx = max(0, idx - 1)

        if not paused:
            accum_sec += dt_frame
            while accum_sec >= TICK_SECONDS:
                accum_sec -= TICK_SECONDS
                if idx < len(points) - 1:
                    idx += 1
                else:
                    idx = 0

        curr = points[idx]
        smoothed_heading_deg = smooth_angle_deg(
            smoothed_heading_deg,
            curr["bearing_deg"],
            HEADING_SMOOTH_FACTOR,
        )
        active_map_angle = smoothed_heading_deg if heading_up else 0.0

        view_width_m = ZOOM_LEVELS_M[zoom_idx]
        tile_size_m = TILE_SIZE_M[zoom_idx]
        px_per_m = SCREEN_W / view_width_m

        center_tx, center_ty, wanted_keys = select_top5_tiles(
            curr["lat"],
            curr["lon"],
            curr["bearing_deg"],
            zoom_idx,
            lat0,
            lon0,
            tile_size_m,
            max_tiles=MAX_RAM_TILES,
        )
        ram_cache.update_tiles(wanted_keys)

        screen.fill((22, 30, 42))

        side_px = max(1, int(round(tile_size_m * px_per_m)))
        diag_px = int(math.ceil(math.hypot(SCREEN_W, SCREEN_H))) + side_px * 2 + 32
        if diag_px % 2 == 1:
            diag_px += 1

        world_surf = pygame.Surface((diag_px, diag_px))
        world_surf.fill((22, 30, 42))
        w_cx = diag_px // 2
        w_cy = diag_px // 2

        if tile_store.use_real_map:
            # 1A. הרכבת מפת OSM אמיתית מעוגנת ישירות לקואורדינטות (lat, lon) של כל אריח
            osm_z = SIM_TO_OSM_ZOOM[min(zoom_idx, len(SIM_TO_OSM_ZOOM) - 1)]
            center_ox, center_oy = latlon_to_osm_xy(curr["lat"], curr["lon"], osm_z)

            lat_t0, lon_l0, lat_b0, lon_r0 = osm_tile_bounds_latlon(center_ox, center_oy, osm_z)
            osm_w_m, osm_h_m = offset_meters(lat_b0, lon_l0, lat_t0, lon_r0)
            osm_tile_m = max(10.0, min(abs(osm_w_m), abs(osm_h_m)))
            radius_tiles = max(2, int(math.ceil((diag_px / px_per_m) / osm_tile_m)) + 1)

            for ox in range(center_ox - radius_tiles, center_ox + radius_tiles + 1):
                for oy in range(center_oy - radius_tiles, center_oy + radius_tiles + 1):
                    raw_img = tile_store.load_osm_tile(zoom_idx, ox, oy)
                    if raw_img is None:
                        continue

                    lat_t, lon_l, lat_b, lon_r = osm_tile_bounds_latlon(ox, oy, osm_z)
                    dx_l, dy_t = offset_meters(curr["lat"], curr["lon"], lat_t, lon_l)
                    dx_r, dy_b = offset_meters(curr["lat"], curr["lon"], lat_b, lon_r)

                    x1 = int(round(w_cx + dx_l * px_per_m))
                    y1 = int(round(w_cy - dy_t * px_per_m))
                    x2 = int(round(w_cx + dx_r * px_per_m))
                    y2 = int(round(w_cy - dy_b * px_per_m))

                    w_t = max(1, (x2 - x1) + 1)
                    h_t = max(1, (y2 - y1) + 1)

                    scaled = pygame.transform.smoothscale(raw_img, (w_t, h_t))
                    world_surf.blit(scaled, (x1, y1))
        else:
            # 1B. הרכבת 5 האריחים המדומים ביישור צפון ישר על משטח העולם המאוחד (+1px למניעת תפר)
            for (_, tx, ty), tile_surf in ram_cache.tiles.items():
                x_min_m, x_max_m, y_min_m, y_max_m = tile_bounds_meters(tx, ty, tile_size_m)

                lat_top, lon_left = meters_to_latlon(lat0, lon0, x_min_m, y_max_m)
                lat_bot, lon_right = meters_to_latlon(lat0, lon0, x_max_m, y_min_m)

                dx_left, dy_top = offset_meters(curr["lat"], curr["lon"], lat_top, lon_left)
                dx_right, dy_bot = offset_meters(curr["lat"], curr["lon"], lat_bot, lon_right)

                x1 = int(round(w_cx + dx_left * px_per_m))
                y1 = int(round(w_cy - dy_top * px_per_m))
                x2 = int(round(w_cx + dx_right * px_per_m))
                y2 = int(round(w_cy - dy_bot * px_per_m))

                w_tile = max(1, (x2 - x1) + 1)
                h_tile = max(1, (y2 - y1) + 1)

                scaled = pygame.transform.scale(tile_surf, (w_tile, h_tile))
                world_surf.blit(scaled, (x1, y1))

        # 2. סיבוב חד-פעמי של כל המפה כמקשה אחת סביב המרכז
        if heading_up:
            rotated_world = pygame.transform.rotate(world_surf, active_map_angle)
            rot_rect = rotated_world.get_rect(center=(CENTER_X, CENTER_Y))
            screen.blit(rotated_world, rot_rect.topleft)
        else:
            screen.blit(world_surf, (CENTER_X - w_cx, CENTER_Y - w_cy))

        # 3. ציור מסלול ה-GPX באותו סיבוב בדיוק סביב מרכז המסך
        screen_pts = []
        for p in points:
            dx_m, dy_m = offset_meters(curr["lat"], curr["lon"], p["lat"], p["lon"])
            ux = CENTER_X + dx_m * px_per_m
            uy = CENTER_Y - dy_m * px_per_m
            if heading_up:
                ux, uy = rotate_screen_around_center(ux, uy, active_map_angle)
            screen_pts.append((ux, uy))

        if len(screen_pts) > 1:
            pygame.draw.lines(screen, (255, 145, 0), False, screen_pts, 3)

        arrow_angle = 0.0 if heading_up else curr["bearing_deg"]
        draw_heading_arrow(screen, CENTER_X, CENTER_Y, arrow_angle)

        # פס עליון ותחתון למידע וסטטוס RAM
        speed_kmh = curr["speed_mps"] * 3.6
        mode_str = "HEAD-UP" if heading_up else "NORTH-UP"
        map_mode_str = "MAP:REAL" if tile_store.use_real_map else "MAP:SIM"
        ram_str = f"RAM:{len(ram_cache.tiles)}/{MAX_RAM_TILES} L:{ram_cache.total_loads} E:{ram_cache.total_evicts}"
        active_coords = " ".join([f"[{k[1]},{k[2]}]" for k in ram_cache.tiles.keys()])

        pygame.draw.rect(screen, (18, 23, 31), (0, 0, SCREEN_W, 58))
        pygame.draw.rect(screen, (18, 23, 31), (0, SCREEN_H - 24, SCREEN_W, 24))

        screen.blit(font.render(f"{ZOOM_NAMES[zoom_idx]} | {mode_str} | {map_mode_str}", True, (240, 245, 250)), (8, 4))
        screen.blit(small_font.render(f"Center[{center_tx},{center_ty}] | {ram_str}", True, (130, 210, 175)), (8, 23))
        screen.blit(small_font.render(f"Active: {active_coords}", True, (165, 190, 215)), (8, 40))
        screen.blit(
            small_font.render(
                f"SPD:{speed_kmh:4.1f}km/h PT:{idx+1}/{len(points)} [T:Map M:Mode UP/DN:Zoom]",
                True,
                (185, 200, 215),
            ),
            (6, SCREEN_H - 19),
        )

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()
