import argparse
import json
import math
import subprocess
import sys
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.comm_and_io import (
    GpsSample,
    MapOrientation,
    NavTickInput,
    capture_solution_snapshot,
)
from amoled_Pysim.nav_core import NavigationEngine
from amoled_Pysim.state_machine import NavigationStateMachine, NavSubState, SystemState


def load_route(path: Path) -> list[dict]:
    try:
        from amoled_Pysim.comm_and_io import load_track_points
        points = load_track_points(path)
    except ImportError:
        import xml.etree.ElementTree as ET

        root = ET.parse(path).getroot()
        points = []
        ns = {"gpx": "http://www.topografix.com/GPX/1/1"}
        for trkpt in root.findall(".//gpx:trkpt", ns):
            lat = float(trkpt.attrib["lat"])
            lon = float(trkpt.attrib["lon"])
            ele_node = trkpt.find("gpx:ele", ns)
            points.append({
                "lat": lat,
                "lon": lon,
                "ele": float(ele_node.text) if ele_node is not None else 0.0,
                "speed_mps": 0.0,
                "bearing_deg": 0.0,
            })
        if not points:
            raise ValueError("No GPX track points found")
    return points


def float_equal(left: float, right: float, atol: float, rtol: float) -> bool:
    return math.isclose(float(left), float(right), rel_tol=rtol, abs_tol=atol)


def compact_tiles(value) -> list[list[int]]:
    return [[int(t[0]), int(t[1]), int(t[2])] for t in value]


def compare_step(step: int, py: dict, cpp: dict, atol: float, rtol: float) -> list[str]:
    differences = []
    scalar_fields = (
        "state",
        "nav_substate",
        "gps_status",
        "gps_lost_sec",
        "pos_uncertainty_m",
        "lat",
        "lon",
        "heading_deg",
        "distance_km",
        "speed_kmh",
        "elev_gain_m",
        "brightness_pct",
        "pan_active",
        "map_orientation",
        "tile_cache_count",
    )
    float_fields = {
        "gps_lost_sec",
        "pos_uncertainty_m",
        "lat",
        "lon",
        "heading_deg",
        "distance_km",
        "speed_kmh",
        "elev_gain_m",
    }
    for field in scalar_fields:
        if field not in py or field not in cpp:
            differences.append(f"{field}: missing")
            continue
        left, right = py[field], cpp[field]
        if field in float_fields:
            equal = float_equal(left, right, atol, rtol)
        else:
            equal = left == right
        if not equal:
            differences.append(f"{field}: py={left!r}, cpp={right!r}")

    if py["pan_offset_px"] != cpp["pan_offset_px"]:
        px_ok = all(
            float_equal(a, b, atol, rtol)
            for a, b in zip(py["pan_offset_px"], cpp["pan_offset_px"])
        )
        if not px_ok:
            differences.append(
                f"pan_offset_px: py={py['pan_offset_px']!r}, cpp={cpp['pan_offset_px']!r}"
            )

    py_tiles = py["active_tiles"]
    cpp_tiles = cpp["active_tiles"]
    if py_tiles != cpp_tiles:
        differences.append(f"active_tiles: py={py_tiles!r}, cpp={cpp_tiles!r}")

    snapshot_fields = (
        "state",
        "gps_status",
        "gps_lost_sec",
        "pos_uncertainty_m",
        "lat",
        "lon",
        "heading_deg",
        "rec_state",
        "distance_km",
        "speed_kmh",
        "elev_gain_m",
        "brightness_pct",
        "zoom",
        "map_orientation",
    )
    for field in snapshot_fields:
        left, right = py["snapshot"][field], cpp["snapshot"][field]
        equal = (
            float_equal(left, right, atol, rtol)
            if field in float_fields
            else left == right
        )
        if not equal:
            differences.append(f"snapshot.{field}: py={left!r}, cpp={right!r}")

    return differences


def python_step(state, engine, route, step_index, dt, sim_time, orientation, cycle_recording):
    if state.state == SystemState.POWER_ON:
        state.update(dt)
        if state.state == SystemState.MAIN_MENU:
            state.transition_to(SystemState.NAV_RECORDING, "E2E route scheduler startup")
    if cycle_recording:
        state.handle_event("CYCLE_RECORDING", {"point_idx": step_index})

    route_index = min(step_index, len(route) - 1)
    point = route[route_index]
    sample = GpsSample(
        source="GPX",
        seq=route_index + 1,
        timestamp_sec=sim_time,
        lat=float(point["lat"]),
        lon=float(point["lon"]),
        alt_m=float(point.get("ele", point.get("alt_m", 0.0))),
        speed_mps=float(point.get("speed_mps", 0.0)),
        bearing_deg=float(point.get("bearing_deg", 0.0)),
        valid=True,
    )
    tick = NavTickInput(
        dt_sec=dt,
        sim_time_sec=sim_time,
        gps_samples=(sample,),
        map_orientation=orientation,
        zoom_level=14,
        pan_offset_px=tuple(state.pan_offset_px),
        pan_active=state.pan_active,
        viewport_width=368,
    )
    solution = engine.step(tick)
    if state.nav_substate == NavSubState.RECORDING:
        state.on_new_track_sample(route_index)

    snapshot = capture_solution_snapshot(
        solution,
        state=state.state.value,
        batt_pct=100,
        map_orientation=orientation,
        rec_state=state.nav_substate.value,
        brightness_pct=state.brightness_pct,
        zoom=14,
        pan_active=state.pan_active,
        pan_offset_px=tuple(state.pan_offset_px),
    )
    return {
        "state": state.state.value,
        "nav_substate": state.nav_substate.value,
        "gps_status": solution.gps_status.value,
        "gps_lost_sec": solution.gps_lost_sec,
        "pos_uncertainty_m": solution.pos_uncertainty_m,
        "lat": solution.lat,
        "lon": solution.lon,
        "heading_deg": solution.heading_deg,
        "distance_km": solution.distance_km,
        "speed_kmh": solution.speed_kmh,
        "elev_gain_m": solution.elev_gain_m,
        "brightness_pct": state.brightness_pct,
        "pan_active": state.pan_active,
        "pan_offset_px": [state.pan_offset_px[0], state.pan_offset_px[1]],
        "map_orientation": orientation.value,
        "tile_cache_count": len(engine.tile_cache.tiles),
        "active_tiles": compact_tiles(solution.active_tiles),
        "snapshot": {
            "state": snapshot.state,
            "gps_status": snapshot.gps_status.value,
            "gps_lost_sec": snapshot.gps_lost_sec,
            "pos_uncertainty_m": snapshot.pos_uncertainty_m,
            "lat": snapshot.lat,
            "lon": snapshot.lon,
            "heading_deg": snapshot.heading_deg,
            "rec_state": snapshot.rec_state,
            "distance_km": snapshot.distance_km,
            "speed_kmh": snapshot.speed_kmh,
            "elev_gain_m": snapshot.elev_gain_m,
            "brightness_pct": snapshot.brightness_pct,
            "zoom": snapshot.zoom,
            "map_orientation": snapshot.map_orientation,
        },
    }


def find_executable(explicit: str | None) -> Path:
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    candidates.extend([
        PROJECT_ROOT / "cpp_core_parity" / "core_cli.exe",
        PROJECT_ROOT / "cpp_core_parity" / "build" / "Release" / "core_cli.exe",
        PROJECT_ROOT / "cpp_core_parity" / "build" / "core_cli.exe",
    ])
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        "C++ core executable not found; build it first or pass --exe"
    )


def application_control_error(exe: Path, error: OSError) -> RuntimeError:
    winerror = getattr(error, "winerror", None)
    if winerror == 4551 or "4551" in str(error):
        return RuntimeError(
            f"Windows Application Control blocked '{exe}'. "
            "Smart App Control has no supported per-app Run Anyway bypass. "
            "Sign every generated executable with a certificate from a CA in the "
            "Microsoft Trusted Root Program, timestamp it, rebuild, and retry."
        )
    return RuntimeError(f"Could not start C++ executable '{exe}': {error}")


def show_policy_diagnostics(exe: Path) -> int:
    if sys.platform != "win32":
        print("Policy diagnostics are available only on Windows.")
        return 1

    import os

    print(f"Executable: {exe}")
    if exe.is_file():
        signature = subprocess.run(
            [
                "powershell.exe",
                "-NoProfile",
                "-Command",
                "$s = Get-AuthenticodeSignature -LiteralPath "
                "$args[0]; "
                "[pscustomobject]@{Status=$s.Status.ToString(); "
                "StatusMessage=$s.StatusMessage; "
                "Signer=$s.SignerCertificate.Subject; "
                "Thumbprint=$s.SignerCertificate.Thumbprint} | "
                "ConvertTo-Json",
                str(exe),
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        print(signature.stdout.strip() or "Authenticode signature: none")

    events = subprocess.run(
        [
            "powershell.exe",
            "-NoProfile",
            "-Command",
            "$ErrorActionPreference='SilentlyContinue'; "
            "Get-WinEvent -FilterHashtable @{LogName='Microsoft-Windows-CodeIntegrity/Operational';Id=3077} "
            "-MaxEvents 10 | Select TimeCreated,Id,Message | "
            "Format-List | Out-String",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    if events.stdout.strip():
        print("\nRecent Code Integrity 3077 blocks:")
        print(events.stdout.strip())
    else:
        print("\nNo recent Code Integrity 3077 events were readable.")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare Python and C++ navigation cores")
    parser.add_argument(
        "--gpx",
        default=str(PROJECT_ROOT / "data" / "Track_test.gpx"),
    )
    parser.add_argument("--exe")
    parser.add_argument("--steps", type=int, default=50)
    parser.add_argument("--atol", type=float, default=1e-6)
    parser.add_argument("--rtol", type=float, default=1e-7)
    parser.add_argument(
        "--check-exe",
        action="store_true",
        help="Only launch the C++ executable and verify JSON-line startup",
    )
    parser.add_argument(
        "--policy-info",
        action="store_true",
        help="Print Authenticode and recent Windows Code Integrity diagnostics",
    )
    args = parser.parse_args()

    exe = find_executable(args.exe)
    if args.policy_info:
        return show_policy_diagnostics(exe)
    try:
        process = subprocess.Popen(
            [str(exe)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
    except OSError as error:
        raise application_control_error(exe, error) from error

    if args.check_exe:
        try:
            process.stdin.write(json.dumps({
                "command": "init",
                "route": [],
                "zoom_level": 14,
            }) + "\n")
            process.stdin.flush()
            ready = json.loads(process.stdout.readline())
            print(json.dumps(ready, sort_keys=True))
            if ready.get("type") != "ready":
                return 1
            return 0
        finally:
            try:
                process.stdin.write(json.dumps({"command": "shutdown"}) + "\n")
                process.stdin.flush()
                process.stdin.close()
            except Exception:
                pass
            process.wait(timeout=2)

    route = load_route(Path(args.gpx))
    step_count = min(args.steps, len(route))

    try:
        process.stdin.write(json.dumps({
            "command": "init",
            "route": [],
            "zoom_level": 14,
        }) + "\n")
        process.stdin.flush()
        ready = json.loads(process.stdout.readline())
        if ready.get("type") != "ready":
            raise RuntimeError(f"C++ CLI init failed: {ready}")

        state = NavigationStateMachine(boot_duration_sec=1.0)
        engine = NavigationEngine()
        orientation = MapOrientation.HEAD_UP
        mismatches = 0
        for index in range(step_count):
            sim_time = float(index + 1)
            toggle = index == 2
            cycle = index == 0
            if toggle:
                orientation = engine.toggle_map_orientation()

            py = python_step(
                state,
                engine,
                route,
                index,
                1.0,
                sim_time,
                orientation,
                cycle,
            )
            request = {
                "command": "step",
                "dt_sec": 1.0,
                "sim_time_sec": sim_time,
                "zoom_level": 14,
                "toggle_orientation": toggle,
                "cycle_recording": cycle,
                "lat": route[min(index, len(route) - 1)]["lat"],
                "lon": route[min(index, len(route) - 1)]["lon"],
                "ele": route[min(index, len(route) - 1)].get("ele", route[min(index, len(route) - 1)].get("alt_m", 0.0)),
                "speed_mps": route[min(index, len(route) - 1)].get("speed_mps", 0.0),
                "bearing_deg": route[min(index, len(route) - 1)].get("bearing_deg", 0.0),
            }
            if not toggle:
                request["map_orientation"] = orientation.value
            process.stdin.write(json.dumps(request) + "\n")
            process.stdin.flush()
            cpp = json.loads(process.stdout.readline())
            if cpp.get("type") == "error":
                raise RuntimeError(cpp["error"])

            differences = compare_step(index, py, cpp, args.atol, args.rtol)
            if differences:
                mismatches += 1
                print(f"step {index:03d}: DIFF")
                for difference in differences:
                    print(f"  - {difference}")
            else:
                print(
                    f"step {index:03d}: MATCH "
                    f"{cpp['gps_status']} lat={cpp['lat']:.6f} lon={cpp['lon']:.6f}"
                )

        print(
            f"SUMMARY: steps={step_count} matched={step_count - mismatches} "
            f"diff_steps={mismatches}"
        )
        if mismatches:
            return 1
        return 0
    finally:
        if process.poll() is None:
            try:
                process.stdin.write(json.dumps({"command": "shutdown"}) + "\n")
                process.stdin.flush()
                process.stdin.close()
            except Exception:
                pass
            process.wait(timeout=2)


if __name__ == "__main__":
    raise SystemExit(main())
