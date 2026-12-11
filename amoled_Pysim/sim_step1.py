from pathlib import Path
import math
import gpxpy
from geopy.distance import geodesic
import pygame

# --- מידות מסך AMOLED-1.8 ---
SCREEN_W = 368
SCREEN_H = 448
CENTER_X = SCREEN_W // 2
CENTER_Y = SCREEN_H // 2

# --- 4 רמות זום: רוחב תא שטח אפקטיבי במטרים לרוחב המסך (368px) ---
ZOOM_LEVELS_M = [12000.0, 2500.0, 600.0, 150.0]
ZOOM_NAMES = ["Z0: 12km", "Z1: 2.5km", "Z2: 600m", "Z3: 150m"]

TICK_SECONDS = 1.0  # קצב רענון תואם Strava (פעם בשנייה)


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


def offset_meters(lat_ref: float, lon_ref: float, lat_pt: float, lon_pt: float):
    """מחזיר (dx_east_m, dy_north_m) של נקודה יחסית לנקודת הייחוס במטרים"""
    mean_lat_rad = math.radians((lat_ref + lat_pt) * 0.5)
    meters_per_deg_lat = 111320.0
    meters_per_deg_lon = 111320.0 * math.cos(mean_lat_rad)

    dx_m = (lon_pt - lon_ref) * meters_per_deg_lon
    dy_m = (lat_pt - lat_ref) * meters_per_deg_lat
    return dx_m, dy_m


def rotate_point(x: float, y: float, angle_rad: float):
    cos_a = math.cos(angle_rad)
    sin_a = math.sin(angle_rad)
    return x * cos_a - y * sin_a, x * sin_a + y * cos_a


def draw_heading_arrow(surface, cx: int, cy: int, angle_deg_screen: float):
    """מצייר משולש/חץ כיוון במרכז המסך"""
    rad = math.radians(angle_deg_screen)
    tip = (cx + math.sin(rad) * 14, cy - math.cos(rad) * 14)
    left = (cx + math.sin(rad - 2.4) * 10, cy - math.cos(rad - 2.4) * 10)
    right = (cx + math.sin(rad + 2.4) * 10, cy - math.cos(rad + 2.4) * 10)
    pygame.draw.polygon(surface, (0, 230, 140), [tip, left, right])
    pygame.draw.circle(surface, (255, 255, 255), (cx, cy), 3)


def main():
    base_dir = Path(__file__).resolve().parent.parent
    gpx_path = base_dir / "data" / "Track01.GPX"

    points = load_track_points(gpx_path)
    print(f"נטענו {len(points)} נקודות מתוך {gpx_path.name}")

    pygame.init()
    screen = pygame.display.set_mode((SCREEN_W, SCREEN_H))
    pygame.display.set_caption("AMOLED-1.8 Sim (368x448)")
    font = pygame.font.SysFont("consolas", 16)
    small_font = pygame.font.SysFont("consolas", 13)
    clock = pygame.time.Clock()

    idx = 0
    zoom_idx = 2  # מתחיל בזום 2 (600m)
    heading_up = False  # False = North-Up, True = Heading-Up
    paused = False
    accum_sec = 0.0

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
                    idx = 0  # לולאה להתחלה לבדיקה רציפה

        curr = points[idx]
        view_width_m = ZOOM_LEVELS_M[zoom_idx]
        px_per_m = SCREEN_W / view_width_m

        # אם Heading-Up פעיל, מסובבים כך שכיוון התנועה של הרוכב פונה למעלה (0 מעלות במסך)
        map_rot_rad = math.radians(curr["bearing_deg"]) if heading_up else 0.0

        screen.fill((12, 16, 22))

        # רשת ייחוס עדינה בקילומטרים/מטרים כדי להרגיש קנה מידה ותזוזה
        grid_step_m = 1000.0 if view_width_m >= 4000 else (250.0 if view_width_m >= 500 else 50.0)
        grid_px = grid_step_m * px_per_m
        if grid_px >= 24:
            offset_x = (CENTER_X) % grid_px
            offset_y = (CENTER_Y) % grid_px
            x = offset_x
            while x < SCREEN_W:
                pygame.draw.line(screen, (26, 34, 46), (x, 0), (x, SCREEN_H), 1)
                x += grid_px
            y = offset_y
            while y < SCREEN_H:
                pygame.draw.line(screen, (26, 34, 46), (0, y), (SCREEN_W, y), 1)
                y += grid_px

        # המרת נקודות המסלול לקואורדינטות מסך יחסית לנקודה הנוכחית שבמרכז
        screen_pts = []
        for p in points:
            dx_m, dy_m = offset_meters(curr["lat"], curr["lon"], p["lat"], p["lon"])
            if heading_up:
                dx_m, dy_m = rotate_point(dx_m, dy_m, map_rot_rad)
            sx = CENTER_X + dx_m * px_per_m
            sy = CENTER_Y - dy_m * px_per_m  # צפון למעלה -> dy חיובי הוא למעלה במסך
            screen_pts.append((sx, sy))

        if len(screen_pts) > 1:
            pygame.draw.lines(screen, (255, 140, 0), False, screen_pts, 3)

        # סימון נקודת ההתחלה
        sx0, sy0 = screen_pts[0]
        pygame.draw.circle(screen, (80, 170, 255), (int(sx0), int(sy0)), 5)

        # חץ כיוון במרכז
        arrow_angle = 0.0 if heading_up else curr["bearing_deg"]
        draw_heading_arrow(screen, CENTER_X, CENTER_Y, arrow_angle)

        # פס מידע עליון ותחתון לקריאות מהירה
        speed_kmh = curr["speed_mps"] * 3.6
        mode_str = "HEAD-UP" if heading_up else "NORTH-UP"
        top_txt = font.render(f"{ZOOM_NAMES[zoom_idx]} | {mode_str}", True, (235, 240, 245))
        bot_txt = small_font.render(
            f"SPD:{speed_kmh:4.1f}km/h  PT:{idx+1}/{len(points)}  [UP/DN:Zoom M:Mode SPC:Pause]",
            True,
            (180, 195, 210),
        )
        pygame.draw.rect(screen, (20, 26, 35), (0, 0, SCREEN_W, 28))
        pygame.draw.rect(screen, (20, 26, 35), (0, SCREEN_H - 24, SCREEN_W, 24))
        screen.blit(top_txt, (10, 5))
        screen.blit(bot_txt, (8, SCREEN_H - 19))

        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()