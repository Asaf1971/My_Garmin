"""Compare tile selection and cache lifecycle for every track01 point.

Run ``python cpp_core_parity\\compare_tiles.py`` after building core_cli.
Each step reports the center, ordered tiles, changes, loads and evictions;
divergences also include the complete input and both implementations' values.
The deterministic sequence exercises zooms 11-16, both orientations and pan.
"""

import argparse
import json
import math
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.comm_and_io import GpsSample, MapOrientation, NavTickInput
from amoled_Pysim.nav_core import NavigationEngine
from cpp_core_parity.compare_core import find_executable, load_route


def find_track01() -> Path:
    matches = sorted(
        path for path in (PROJECT_ROOT / "data").iterdir()
        if path.is_file() and path.suffix.lower() == ".gpx"
        and "track01" in path.stem.lower()
    )
    if len(matches) != 1:
        raise FileNotFoundError(f"Expected one track01 GPX file in data; found: {matches}")
    return matches[0]


def track_ticks(route):
    for index, point in enumerate(route):
        phase = index % 8
        pan_offsets = ((80.0, -60.0), (0.0, 0.0), (220.0, -140.0), (-190.0, 125.0))
        pan_x, pan_y = pan_offsets[phase % len(pan_offsets)]
        yield {
            "command": "nav_step",
            "seq": index + 1,
            "dt_sec": 1.0,
            "sim_time_sec": float(index + 1),
            "lat": point["lat"],
            "lon": point["lon"],
            "ele": point.get("ele", 0.0),
            "speed_mps": point.get("speed_mps", 0.0),
            "bearing_deg": point.get("bearing_deg", 0.0),
            "zoom_level": 11 + (index // 8) % 6,
            "map_orientation": "HEAD_UP" if phase < 4 else "NORTH_UP",
            "pan_active": phase % 4 >= 2,
            "pan_x": pan_x,
            "pan_y": pan_y,
            "viewport_width": 368 if phase % 2 == 0 else 240,
        }


def python_step(engine, request):
    samples = ()
    if request.get("has_sample", True):
        samples = (GpsSample(
            source="GPX",
            seq=request["seq"],
            timestamp_sec=request["sim_time_sec"],
            lat=request["lat"],
            lon=request["lon"],
            alt_m=request["ele"],
            speed_mps=request["speed_mps"],
            bearing_deg=request["bearing_deg"],
        ),)
    solution = engine.step(NavTickInput(
        dt_sec=request["dt_sec"],
        sim_time_sec=request["sim_time_sec"],
        gps_samples=samples,
        map_orientation=MapOrientation(request["map_orientation"]),
        zoom_level=request["zoom_level"],
        pan_offset_px=(request["pan_x"], request["pan_y"]),
        pan_active=request["pan_active"],
        viewport_width=request["viewport_width"],
    ))
    return {
        "heading_deg": solution.heading_deg,
        "active_tiles": [list(tile) for tile in solution.active_tiles],
        "cache_tiles": [list(tile) for tile in engine.tile_cache.tiles],
        "tile_events": engine.tile_cache.last_events[:],
        "total_loads": engine.tile_cache.total_loads,
        "total_evicts": engine.tile_cache.total_evicts,
    }


def compare_ticks(ticks, exe, output=sys.stdout):
    engine = NavigationEngine()
    previous_tiles = []
    previous_cpp_tiles = []
    mismatches = 0
    step_count = 0

    with subprocess.Popen(
        [str(exe)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
        text=True, bufsize=1,
    ) as process:
        def exchange(request):
            process.stdin.write(json.dumps(request, allow_nan=False) + "\n")
            process.stdin.flush()
            line = process.stdout.readline()
            if not line:
                raise RuntimeError(f"C++ CLI terminated without a response: {request!r}")
            response = json.loads(line)
            if response.get("type") == "error":
                raise RuntimeError(f"C++ CLI error: {response}; input={request!r}")
            return response

        if exchange({"command": "init"})["type"] != "ready":
            raise RuntimeError("C++ CLI did not initialize")

        for index, request in enumerate(ticks):
            expected = python_step(engine, request)
            actual = exchange(request)
            if actual.pop("type", None) != "nav_step":
                raise RuntimeError(f"Unexpected C++ response at step {index}: {actual!r}")
            differences = {}
            for field, value in expected.items():
                equal = (
                    math.isclose(value, actual[field], rel_tol=1e-12, abs_tol=1e-10)
                    if field == "heading_deg" else value == actual[field]
                )
                if not equal:
                    differences[field] = {"python": value, "cpp": actual[field]}

            active = expected["active_tiles"]
            cpp_active = actual["active_tiles"]
            added = [tile for tile in active if tile not in previous_tiles]
            removed = [tile for tile in previous_tiles if tile not in active]
            cpp_added = [tile for tile in cpp_active if tile not in previous_cpp_tiles]
            cpp_removed = [tile for tile in previous_cpp_tiles if tile not in cpp_active]
            for field, value, cpp_value in (
                ("center", active[0] if active else None, cpp_active[0] if cpp_active else None),
                ("added", added, cpp_added),
                ("removed", removed, cpp_removed),
            ):
                if value != cpp_value:
                    differences[field] = {"python": value, "cpp": cpp_value}
            report = {
                "step": index,
                "status": "DIFF" if differences else "MATCH",
                "center": active[0] if active else None,
                "active_tiles": active,
                "added": added,
                "removed": removed,
                "replacement": {"added": added, "removed": removed} if added and removed else None,
                "loads": [event for event in expected["tile_events"] if event.startswith("LOAD ")],
                "evictions": [event for event in expected["tile_events"] if event.startswith("EVICT ")],
            }
            if differences:
                mismatches += 1
                report["input"] = request
                report["differences"] = differences
            print(json.dumps(report), file=output)
            previous_tiles = active
            previous_cpp_tiles = cpp_active
            step_count += 1

        if exchange({"command": "shutdown"})["type"] != "bye":
            raise RuntimeError("C++ CLI did not shut down cleanly")

    if process.returncode != 0:
        raise RuntimeError(f"C++ CLI exited with code {process.returncode}")
    print(
        f"SUMMARY: steps={step_count} matched={step_count - mismatches} "
        f"diff_steps={mismatches} full_parity={'YES' if step_count and not mismatches else 'NO'} "
        f"loads={engine.tile_cache.total_loads} evictions={engine.tile_cache.total_evicts}",
        file=output,
    )
    return 0 if step_count and not mismatches else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gpx", type=Path, help="Override the auto-detected track01 GPX file")
    parser.add_argument("--exe", help="Path to the C++ core CLI executable")
    args = parser.parse_args()
    track = args.gpx if args.gpx is not None else find_track01()
    route = load_route(track)
    print(f"TRACK: {track} points={len(route)}")
    return compare_ticks(track_ticks(route), find_executable(args.exe))


if __name__ == "__main__":
    raise SystemExit(main())
