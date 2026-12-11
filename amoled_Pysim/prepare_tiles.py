import math
import os
import time
from pathlib import Path
import urllib.request
import urllib.error


# --- הגדרות מלבן שטח (שנה לגבולות הרכיבה שלך) ---
MIN_LAT = 32.435373
MAX_LAT = 32.935373
MIN_LON = 34.857853
MAX_LON = 35.357853

ZOOM_LEVELS = [16] #15, 16]  # התאם לרמות ה-Z שלך
OUT_DIR = Path("map_tiles")
TILE_SERVER_URL = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"
USER_AGENT = "GarminAMOLED18Sim/1.0 (local-dev-cache)"

REQUEST_DELAY_SEC = 0.15
MAX_RETRIES = 3


def deg2num(lat_deg: float, lon_deg: float, zoom: int) -> tuple[int, int]:
    lat_rad = math.radians(lat_deg)
    n = 2.0 ** zoom
    xtile = int((lon_deg + 180.0) / 360.0 * n)
    ytile = int(
        (1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n
    )
    return xtile, ytile


def bbox_tile_range(min_lat: float, max_lat: float, min_lon: float, max_lon: float, zoom: int):
    x1, y_top = deg2num(max_lat, min_lon, zoom)
    x2, y_bot = deg2num(min_lat, max_lon, zoom)
    x_min, x_max = min(x1, x2), max(x1, x2)
    y_min, y_max = min(y_top, y_bot), max(y_top, y_bot)
    max_idx = (2 ** zoom) - 1
    return (
        max(0, x_min),
        min(max_idx, x_max),
        max(0, y_min),
        min(max_idx, y_max),
    )


def download_tile(url: str, out_file: Path) -> bool:
    for attempt in range(1, MAX_RETRIES + 1):
        try:
            req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
            with urllib.request.urlopen(req, timeout=15) as resp:
                data = resp.read()
                if len(data) > 0:
                    out_file.parent.mkdir(parents=True, exist_ok=True)
                    tmp_file = out_file.with_suffix(".tmp")
                    tmp_file.write_bytes(data)
                    tmp_file.replace(out_file)
                    return True
        except (urllib.error.URLError, TimeoutError, OSError):
            if attempt < MAX_RETRIES:
                time.sleep(0.5 * attempt)
    return False


def main():
    # 1. תכנון מקדים והדפסת נפח בכל רמת זום
    plan = []
    total_tiles = 0
    for z in ZOOM_LEVELS:
        x_min, x_max, y_min, y_max = bbox_tile_range(MIN_LAT, MAX_LAT, MIN_LON, MAX_LON, z)
        nx = x_max - x_min + 1
        ny = y_max - y_min + 1
        count = nx * ny
        total_tiles += count
        plan.append((z, x_min, x_max, y_min, y_max, nx, ny, count))
        print(f"Z={z}: X=[{x_min}..{x_max}] ({nx}), Y=[{y_min}..{y_max}] ({ny}) -> {count} אריחים")

    print(f"סה\"כ אריחים מתוכננים בכל הרמות: {total_tiles}")

    failed = []
    downloaded = 0
    skipped = 0

    # 2. הורדת מטריצה מלאה לכל רמת זום
    for z, x_min, x_max, y_min, y_max, _, _, _ in plan:
        for x in range(x_min, x_max + 1):
            for y in range(y_min, y_max + 1):
                out_file = OUT_DIR / str(z) / str(x) / f"{y}.png"
                if out_file.exists() and out_file.stat().st_size > 0:
                    skipped += 1
                    continue

                url = TILE_SERVER_URL.format(z=z, x=x, y=y)
                ok = download_tile(url, out_file)
                if ok:
                    downloaded += 1
                else:
                    failed.append((z, x, y, url))
                time.sleep(REQUEST_DELAY_SEC)

    print(f"הסתיים: הורדו={downloaded}, קיימים={skipped}, נכשלו={len(failed)}")
    if failed:
        log_path = OUT_DIR / "failed_tiles.txt"
        with log_path.open("w", encoding="utf-8") as f:
            for z, x, y, url in failed:
                f.write(f"{z}/{x}/{y} -> {url}\n")
        print(f"נשמרה רשימת אריחים שנכשלו ב-{log_path}")


if __name__ == "__main__":
    main()