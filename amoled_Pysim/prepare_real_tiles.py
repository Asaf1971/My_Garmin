from pathlib import Path
import math
import time
import urllib.request
import urllib.error
import gpxpy

TILE_SERVER_URL = "https://tile.openstreetmap.org/{z}/{x}/{y}.png"
USER_AGENT = "GarminAMOLED18Sim/1.0 (local-dev-cache)"
# מיפוי רמות הזום של הסימולטור (Z0..Z3) לרמות זום סטנדרטיות ב-Slippy Map
SIM_TO_OSM_ZOOM = [12, 14, 16, 17]


def latlon_to_tile_xy(lat: float, lon: float, z: int):
    lat_rad = math.radians(lat)
    n = 2.0 ** z
    xtile = int((lon + 180.0) / 360.0 * n)
    ytile = int((1.0 - math.asinh(math.tan(lat_rad)) / math.pi) / 2.0 * n)
    return xtile, ytile


def main():
    base_dir = Path(__file__).resolve().parent.parent
    gpx_path = base_dir / "data" / "Track01.GPX"
    out_root = base_dir / "data" / "real_tiles"

    
    with open(gpx_path, "r", encoding="utf-8") as f:
        gpx = gpxpy.parse(f)

    lats, lons = [], []
    for trk in gpx.tracks:
        for seg in trk.segments:
            for p in seg.points:
                lats.append(p.latitude)
                lons.append(p.longitude)

    if not lats:
        raise ValueError(f"לא נמצאו נקודות ב-{gpx_path}")

    # מרווח שוליים קטן סביב המסלול כדי לכלול גם שכונות/שבילים סמוכים
    pad_deg = 0.015
    min_lat, max_lat = min(lats) - pad_deg, max(lats) + pad_deg
    min_lon, max_lon = min(lons) - pad_deg, max(lons) + pad_deg

    downloaded = 0
    skipped = 0
    failed = 0

    for sim_z, osm_z in enumerate(SIM_TO_OSM_ZOOM):
        x_min, y_max = latlon_to_tile_xy(min_lat, min_lon, osm_z)
        x_max, y_min = latlon_to_tile_xy(max_lat, max_lon, osm_z)

        x_start, x_end = min(x_min, x_max), max(x_min, x_max)
        y_start, y_end = min(y_min, y_max), max(y_min, y_max)

        for x in range(x_start, x_end + 1):
            for y in range(y_start, y_end + 1):
                out_file = out_root / f"z{sim_z}" / str(x) / f"{y}.png"
                if out_file.exists() and out_file.stat().st_size > 0:
                    skipped += 1
                    continue

                out_file.parent.mkdir(parents=True, exist_ok=True)
                url = TILE_SERVER_URL.format(z=osm_z, x=x, y=y)
                req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})

                try:
                    with urllib.request.urlopen(req, timeout=10) as resp:
                        data = resp.read()
                    out_file.write_bytes(data)
                    downloaded += 1
                    time.sleep(0.15)  # שמירה על קצב פניות מנומס לשרת
                except (urllib.error.URLError, TimeoutError, OSError) as exc:
                    failed += 1
                    print(f"אזהרה: לא הצלחתי להוריד Z{sim_z} ({osm_z}/{x}/{y}): {exc}")

    print(f"סיום הכנת אריחים: הורדו={downloaded}, קיימים במטמון={skipped}, נכשלו={failed}")
    print(f"נתיב אריחים: {out_root}")


if __name__ == "__main__":
    main()