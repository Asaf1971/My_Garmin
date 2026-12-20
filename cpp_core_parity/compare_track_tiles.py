"""Compare desktop tile requests with firmware tile coordinates for GPX points.

Run with the VS Code Python environment:
    .venv\\Scripts\\python.exe cpp_core_parity\\compare_track_tiles.py --report C:\\path\\report.csv

The desktop's tile loader is intercepted: reported tiles are requested
coordinates, not evidence that files exist or were loaded from an SD card.
"""

import argparse
import csv
import json
import subprocess
import sys
import tempfile
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import pygame

from amoled_Pysim import nav_core
from amoled_Pysim.comm_and_io import (
    GpsSample, GpxTrackLoader, MapOrientation, NavTickInput, RenderSnapshot,
)
from amoled_Pysim.Garmin_pydisp import NavigationDisplayRenderer
from cpp_core_parity.verify_comm_and_io import build_harness


ZOOM = 14
SCENARIOS = (
    ("NU", MapOrientation.NORTH_UP, (0.0, 0.0)),
    ("HU", MapOrientation.HEAD_UP, (0.0, 0.0)),
    ("NU_pan_a", MapOrientation.NORTH_UP, (120.0, -80.0)),
    ("NU_pan_b", MapOrientation.NORTH_UP, (-120.0, 80.0)),
    ("HU_pan_a", MapOrientation.HEAD_UP, (120.0, -80.0)),
    ("HU_pan_b", MapOrientation.HEAD_UP, (-120.0, 80.0)),
)


class TileRecorder(NavigationDisplayRenderer):
    def __init__(self):
        super().__init__()
        self.requested = set()

    def _load_osm_tile(self, pygame_module, zoom, tile_x, tile_y):
        self.requested.add((zoom, tile_x, tile_y))
        return None


def desktop_tiles(renderer, surface, snapshot, active_tiles):
    renderer.requested.clear()
    frame = renderer.render(snapshot, active_tiles=active_tiles)
    centers = []
    original = nav_core.resolve_center_tile_and_anchor

    def record_center(lat, lon, zoom):
        result = original(lat, lon, zoom)
        centers.append((zoom, result[0], result[1]))
        return result

    nav_core.resolve_center_tile_and_anchor = record_center
    try:
        renderer._draw_osm_map(pygame, surface, frame)
    finally:
        nav_core.resolve_center_tile_and_anchor = original
    if len(centers) != 1:
        raise RuntimeError(f"Expected one desktop center calculation, got {len(centers)}")
    return centers[0], set(renderer.requested)


def request(proc, message):
    proc.stdin.write(message + "\n")
    proc.stdin.flush()
    response = proc.stdout.readline()
    if not response:
        raise RuntimeError(f"C++ harness terminated while handling {message!r}")
    return [int(value) for value in response.strip().split("|")]


def firmware_tiles(proc, snapshot, keys):
    if not keys:
        raise RuntimeError("Navigation engine returned no active tiles")
    pan_x, pan_y = snapshot.pan_offset_px
    center = request(proc, f"P|{snapshot.lat:.17g}|{snapshot.lon:.17g}|{ZOOM}|"
                     f"{snapshot.heading_deg:.17g}|{snapshot.map_orientation}|"
                     f"{int(snapshot.pan_active)}|{pan_x:.17g}|{pan_y:.17g}")
    if len(center) != 2:
        raise RuntimeError(f"Unexpected C++ center response: {center}")
    center_x, center_y = center
    selected = set()
    invalid = []
    for key in keys:
        result = request(proc, f"Y|{keys[0][1]}|{keys[0][2]}|{key[1]}|{key[2]}|"
                         f"{center_x}|{center_y}")
        if len(result) != 3:
            raise RuntimeError(f"Unexpected C++ tile response: {result}")
        valid, x, y = result
        if valid:
            selected.add((ZOOM, x, y))
        else:
            invalid.append(key)
    return (ZOOM, center_x, center_y), selected, invalid


def encode(value):
    return json.dumps(value, separators=(",", ":"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report", type=Path, required=True)
    args = parser.parse_args()
    points = GpxTrackLoader(ROOT / "data" / "track01.gpx").load()[:300]
    if len(points) != 300:
        raise RuntimeError(f"Expected 300 GPX track points, got {len(points)}")

    renderer = TileRecorder()
    surface = pygame.Surface((renderer.width, renderer.height))
    engines = {name: nav_core.NavigationEngine() for name, _, _ in SCENARIOS}
    fields = (
        "point", "scenario", "lat", "lon", "heading_deg", "zoom", "orientation",
        "pan_x", "pan_y", "active_tiles", "desktop_center", "firmware_center",
        "center_result", "desktop_requested", "firmware_selected", "desktop_only",
        "firmware_only", "invalid_keys", "subset_result", "exact_set_result",
    )
    totals = {name: Counter() for name, _, _ in SCENARIOS}

    with tempfile.TemporaryDirectory(prefix="track_tile_compare_") as tmp:
        executable = build_harness(Path(tmp))
        with subprocess.Popen([str(executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              text=True, bufsize=1) as proc:
            with args.report.open("w", newline="", encoding="utf-8") as report:
                writer = csv.DictWriter(report, fieldnames=fields)
                writer.writeheader()
                for index, point in enumerate(points):
                    for name, orientation, pan in SCENARIOS:
                        active = pan != (0.0, 0.0)
                        sample = GpsSample(
                            "GPX", index, float(index), point["lat"], point["lon"],
                            point["ele"], point["speed_mps"], point["bearing_deg"],
                        )
                        solution = engines[name].step(NavTickInput(
                            1.0, float(index), (sample,), orientation, ZOOM, pan, active,
                            renderer.width,
                        ))
                        snapshot = RenderSnapshot(
                            lat=solution.lat, lon=solution.lon,
                            heading_deg=solution.heading_deg, zoom=ZOOM,
                            map_orientation=orientation.value, pan_active=active,
                            pan_offset_px=pan,
                        )
                        desktop_center, desktop = desktop_tiles(
                            renderer, surface, snapshot, solution.active_tiles,
                        )
                        firmware_center, firmware, invalid = firmware_tiles(
                            proc, snapshot, solution.active_tiles,
                        )
                        center_ok = desktop_center == firmware_center
                        subset_ok = not invalid and firmware <= desktop
                        exact_ok = not invalid and firmware == desktop
                        totals[name].update(
                            cases=1, center_pass=int(center_ok),
                            subset_pass=int(subset_ok), exact_pass=int(exact_ok),
                        )
                        writer.writerow({
                            "point": index + 1, "scenario": name,
                            "lat": snapshot.lat, "lon": snapshot.lon,
                            "heading_deg": snapshot.heading_deg, "zoom": ZOOM,
                            "orientation": orientation.value, "pan_x": pan[0], "pan_y": pan[1],
                            "active_tiles": encode(solution.active_tiles),
                            "desktop_center": encode(desktop_center),
                            "firmware_center": encode(firmware_center),
                            "center_result": "PASS" if center_ok else "FAIL",
                            "desktop_requested": encode(sorted(desktop)),
                            "firmware_selected": encode(sorted(firmware)),
                            "desktop_only": encode(sorted(desktop - firmware)),
                            "firmware_only": encode(sorted(firmware - desktop)),
                            "invalid_keys": encode(invalid),
                            "subset_result": "PASS" if subset_ok else "FAIL",
                            "exact_set_result": "PASS" if exact_ok else "FAIL",
                        })
            proc.stdin.close()
            if proc.wait() != 0:
                raise RuntimeError("C++ harness failed")

    for name, _, _ in SCENARIOS:
        count = totals[name]
        print(f"{name}: cases={count['cases']} center_pass={count['center_pass']} "
              f"subset_pass={count['subset_pass']} exact_pass={count['exact_pass']}")
    print(f"Report: {args.report}")
    return int(any(count["exact_pass"] != count["cases"] for count in totals.values()))


if __name__ == "__main__":
    raise SystemExit(main())
