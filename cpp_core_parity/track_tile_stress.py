"""Replay track01 through the shared selector and C++ firmware-geometry cache probe."""

import argparse
import csv
import json
import math
import subprocess
import sys
import tempfile
import time
from collections import OrderedDict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from PIL import Image

from amoled_Pysim.comm_and_io import GpsSample, GpxTrackLoader, MapOrientation, NavTickInput
from amoled_Pysim.nav_core import NavigationEngine
from amoled_Pysim.osm_render_tiles import select_osm_tiles
from cpp_core_parity.compare_track_tiles import SCENARIOS

PIXELS = 368 * 448
DEADLINE_MS = 500.0


class DesktopCache:
    def __init__(self):
        self.items = OrderedDict()
        self.hits = self.misses = self.evictions = 0

    def load(self, keys):
        pinned = set(keys)
        available = []
        errors = []
        load_ms = 0.0
        for key in keys:
            if key in self.items:
                self.hits += 1
                self.items.move_to_end(key)
                available.append(True)
                continue
            self.misses += 1
            if len(self.items) == 32:
                victim = next((candidate for candidate in self.items if candidate not in pinned), None)
                if victim is None:
                    raise RuntimeError("No unpinned cache entry")
                del self.items[victim]
                self.evictions += 1
            z, x, y = key
            started = time.perf_counter()
            try:
                paths = [ROOT / root / str(z) / str(x) / f"{y}.{ext}"
                         for root in ("map_tiles", "tiles") for ext in ("png", "bin")]
                path = next((candidate for candidate in paths if candidate.exists()), None)
                if path is None:
                    raise FileNotFoundError(f"no PNG or BIN for z={z} x={x} y={y}")
                if path.suffix == ".bin":
                    if path.stat().st_size != 256 * 256 * 2:
                        raise ValueError(f"invalid BIN size: {path}")
                    with path.open("rb") as tile_file:
                        if len(tile_file.read()) != 256 * 256 * 2:
                            raise OSError(f"short BIN read: {path}")
                else:
                    with Image.open(path) as image:
                        image.load()
                        if image.size != (256, 256):
                            raise ValueError(f"invalid tile dimensions {image.size}: {path}")
            except (OSError, ValueError) as exc:
                available.append(False)
                errors.append(str(exc))
                load_ms += (time.perf_counter() - started) * 1000
                continue
            load_ms += (time.perf_counter() - started) * 1000
            self.items[key] = None
            available.append(True)
        return available, errors, load_ms


def build_probe(directory):
    source = ROOT / "cpp_core_parity" / "track_tile_probe.cpp"
    core = ROOT / "cpp_core_parity"
    hybrid = ROOT / "hw" / "esp32_amoled_v2" / "src" / "hybrid_amoled"
    (directory / "CMakeLists.txt").write_text(
        'cmake_minimum_required(VERSION 3.16)\nproject(probe LANGUAGES CXX)\n'
        'set(CMAKE_CXX_STANDARD 17)\n'
        f'add_executable(probe [[{source}]])\n'
        f'target_include_directories(probe PRIVATE [[{core}]] [[{hybrid}]])\n',
        encoding="utf-8",
    )
    subprocess.run(["cmake", "-S", str(directory), "-B", str(directory / "build")],
                   check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", str(directory / "build"), "--config", "Release"],
                   check=True, stdout=subprocess.DEVNULL)
    for path in (directory / "build" / "Release" / "probe.exe",
                 directory / "build" / "probe", directory / "build" / "probe.exe"):
        if path.exists():
            return path
    raise RuntimeError("Probe executable not found")


def send(proc, request):
    proc.stdin.write(request + "\n")
    proc.stdin.flush()
    response = proc.stdout.readline()
    if not response:
        raise RuntimeError("C++ geometry probe terminated")
    return response.strip()


def replay(proc, name, orientation, pan, points, writer, faults, freeplay=False):
    if send(proc, "R") != "OK":
        raise RuntimeError("Cache reset failed")
    engine, cache = NavigationEngine(), DesktopCache()
    failures = 0
    max_uncovered = max_selection_gaps = 0
    late = 0
    last = None
    for index, point in enumerate(points):
        if freeplay:
            zoom = 11 + (index // 23) % 6
            orientation = MapOrientation.HEAD_UP if (index // 17) % 2 else MapOrientation.NORTH_UP
            pan = (round(300 * math.sin(index / 13), 3), round(260 * math.cos(index / 19), 3))
        else:
            zoom = 14
        sample = GpsSample("GPX", index, float(index), point["lat"], point["lon"],
                           point["ele"], point["speed_mps"], point["bearing_deg"])
        solution = engine.step(NavTickInput(1.0, float(index), (sample,), orientation,
                                            zoom, pan, pan != (0, 0), 368))
        heading = solution.heading_deg if orientation == MapOrientation.HEAD_UP else 0.0
        try:
            keys = select_osm_tiles(solution.lat, solution.lon, zoom, heading, pan, 368, 448)
        except ValueError as exc:
            failures += 1
            faults.write(json.dumps({"mode": name, "point": index + 1,
                                     "error": str(exc)}) + "\n")
            writer.writerow((name, index + 1, zoom, orientation.value, pan[0], pan[1],
                             "", "", "", "", "", "", "", "", "",
                             cache.hits, cache.misses, cache.evictions, "", str(exc)))
            continue
        available, errors, load_ms = cache.load(keys)
        request = (f"V {solution.lat:.17g} {solution.lon:.17g} {zoom} "
                   f"{solution.heading_deg:.17g} {int(orientation == MapOrientation.HEAD_UP)} "
                   f"{int(pan != (0, 0))} {pan[0]:.17g} {pan[1]:.17g} {len(keys)}")
        for key, exists in zip(keys, available):
            request += f" {key[1]} {key[2]} {int(exists)}"
        result = [int(value) for value in send(proc, request).split("|")]
        if len(result) != 9:
            raise RuntimeError(f"Unexpected probe result: {result}")
        cx, cy, uncovered, selection_gaps, missing, hits, misses, evictions, pinned = result
        if (hits, misses, evictions) != (cache.hits, cache.misses, cache.evictions):
            raise RuntimeError(f"Desktop/C++ cache mismatch at {name} point {index + 1}")
        pct = uncovered * 100 / PIXELS
        max_uncovered = max(max_uncovered, pct)
        max_selection_gaps = max(max_selection_gaps, selection_gaps)
        too_slow = load_ms > DEADLINE_MS
        late += int(too_slow)
        if uncovered or missing or too_slow:
            failures += 1
            faults.write(json.dumps({"mode": name, "point": index + 1, "zoom": zoom,
                                     "orientation": orientation.value, "pan": pan,
                                     "uncovered_pixels": uncovered, "selection_gaps": selection_gaps,
                                     "missing": errors,
                                     "desktop_load_ms": load_ms, "deadline_ms": DEADLINE_MS}) + "\n")
        writer.writerow((name, index + 1, zoom, orientation.value, pan[0], pan[1],
                         cx, cy, json.dumps(keys, separators=(",", ":")), uncovered, pct,
                         selection_gaps, missing, f"{load_ms:.3f}", int(too_slow),
                         hits, misses, evictions, pinned, ""))
        last = result
    if last is None:
        raise RuntimeError(f"No probe frames completed for {name}")
    hits, misses, evictions, pinned = last[5:]
    return {"mode": name, "points": len(points), "failures": failures,
            "max_uncovered_pct": max_uncovered, "max_selection_gap_pixels": max_selection_gaps,
            "late_frames": late,
            "hits": hits, "misses": misses, "hit_rate_pct": 100 * hits / (hits + misses),
            "evictions": evictions, "pinned_eviction_attempts": pinned}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--points", type=int, help="Limit GPX points; default is the full track")
    args = parser.parse_args()
    if not args.output_dir.is_dir() or (args.points is not None and args.points <= 0):
        parser.error("output directory must exist and points must be positive")
    points = GpxTrackLoader(ROOT / "data" / "track01.gpx").load()
    if args.points is not None:
        points = points[:args.points]
    with tempfile.TemporaryDirectory(prefix="track_probe_") as tmp:
        exe = build_probe(Path(tmp))
        with subprocess.Popen([str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              text=True, bufsize=1) as proc:
            with (args.output_dir / "track_tile_stress.csv").open("w", newline="", encoding="utf-8") as f, \
                 (args.output_dir / "track_tile_faults.jsonl").open("w", encoding="utf-8") as faults:
                writer = csv.writer(f)
                writer.writerow(("mode", "point", "zoom", "orientation", "pan_x", "pan_y",
                                 "center_x", "center_y", "render_tiles", "uncovered_pixels",
                                 "uncovered_pct", "selection_gap_pixels", "missing_tiles", "desktop_load_ms", "late",
                                 "hits", "misses", "evictions", "pinned_eviction_attempts", "error"))
                summaries = []
                for name, orientation, pan in SCENARIOS:
                    summary = replay(proc, name, orientation, pan, points, writer, faults)
                    summaries.append(summary)
                    print(json.dumps(summary), flush=True)
                summary = replay(proc, "FREEPLAY", MapOrientation.NORTH_UP, (0, 0),
                                 points, writer, faults, freeplay=True)
                summaries.append(summary)
                print(json.dumps(summary), flush=True)
            proc.stdin.close()
            if proc.wait() != 0:
                raise RuntimeError("C++ probe failed")
    (args.output_dir / "track_tile_summary.json").write_text(
        json.dumps({"points_per_mode": len(points), "prefetch": False,
                    "desktop_load_deadline_ms": DEADLINE_MS, "modes": summaries}, indent=2),
        encoding="utf-8",
    )
    return int(any(item["failures"] or item["pinned_eviction_attempts"] for item in summaries))


if __name__ == "__main__":
    raise SystemExit(main())
