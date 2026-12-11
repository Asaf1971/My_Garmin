"""Architecture checks for the modular runtime, independent of PC runners."""

import ast
from pathlib import Path
from unittest.mock import patch

import pytest


ROOT = Path(__file__).resolve().parents[1]
RUNTIME_PATTERNS = {
    "navigation": ("amoled_Pysim/nav_core*.py",),
    "state": ("amoled_Pysim/state_machine*.py",),
    "scheduler": ("amoled_Pysim/step_schedular*.py",),
    "io": ("amoled_Pysim/comm_and_io*.py", "amoled_Pysim/gps_udp_receiver*.py"),
    "ui": ("amoled_Pysim/ui_controls*.py",),
    "display": ("amoled_Pysim/Render_display*.py", "display/IMOLED_disp*.py"),
}
FORBIDDEN_IMPORTS = {
    "navigation": {
        "time", "datetime", "asyncio", "sched", "threading",
        "pygame", "PIL", "IMOLED_disp", "Render_display", "display",
        "socket", "requests", "urllib", "http", "ftplib", "pathlib",
        "os", "io", "json", "gpxpy", "xml", "state_machine", "importlib",
    },
    "state": {
        "time", "datetime", "asyncio", "sched", "threading", "pygame", "PIL",
        "IMOLED_disp", "Render_display", "display", "socket", "requests", "urllib", "importlib",
    },
    "scheduler": {"time", "datetime", "asyncio", "sched", "threading", "pygame", "PIL", "socket", "importlib"},
    "ui": {
        "time", "datetime", "asyncio", "sched", "threading", "pygame", "PIL",
        "socket", "requests", "urllib", "gpxpy", "xml", "gps_udp_receiver", "importlib",
    },
    "display": {"socket", "requests", "urllib", "gpxpy", "xml", "gps_udp_receiver", "state_machine", "importlib"},
    "io": {"pygame", "PIL", "Render_display", "IMOLED_disp", "display"},
}
FILE_NETWORK_CALLS = {
    "open", "read_text", "read_bytes", "write_text", "write_bytes",
    "socket", "urlopen", "urlretrieve", "connect", "recv", "recvfrom",
    "send", "sendto", "request",
}
GPS_IO_NAMES = {
    "gpxpy", "socket", "gps_udp_receiver", "GpxTrackLoader", "GpxStreamBridge",
    "UdpGpsBridge", "GpsStreamMux", "load_track_points", "parse_nmea",
    "recvfrom", "sendto",
}
PC_ONLY_PATTERNS = (
    "amoled_Pysim/run_e2e_demo*.py",
    "amoled_Pysim/sim_*.py",
    "amoled_Pysim/prepare*.py",
    "amoled_Pysim/esp32_budget_sim.py",
)
REVIEWED_EXCEPTIONS = {
    ("amoled_Pysim/state_machine.py", "stop_recording", "gpx_recorder", "state-recording-io"),
    ("amoled_Pysim/state_machine.py", "stop_recording", "_gpx_recorder", "state-recording-io"),
}


def _name(node):
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        prefix = _name(node.value)
        return f"{prefix}.{node.attr}" if prefix else node.attr
    return ""


def _scope(node, parents):
    while node in parents:
        node = parents[node]
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            return node
    return None


def _imports(node):
    if isinstance(node, ast.Import):
        for alias in node.names:
            yield alias.name, alias.asname or alias.name.split(".")[0]
    elif isinstance(node, ast.ImportFrom):
        module = node.module or ""
        for alias in node.names:
            name = f"{module}.{alias.name}" if module else alias.name
            yield name, alias.asname or alias.name


def find_violations(source, path, layer):
    """Return (file, line, symbol, rule, explanation) for detectable violations."""
    tree = ast.parse(source, filename=str(path))
    parents = {child: node for node in ast.walk(tree) for child in ast.iter_child_nodes(node)}
    aliases = {}
    violations = []

    def report(node, symbol, rule, explanation):
        violations.append((str(path), node.lineno, symbol, rule, explanation))

    for node in ast.walk(tree):
        if not isinstance(node, (ast.Import, ast.ImportFrom)):
            continue
        for imported, local in _imports(node):
            aliases[local] = imported
            parts = imported.split(".")
            forbidden = FORBIDDEN_IMPORTS[layer].intersection(parts)
            if forbidden:
                report(node, imported, "forbidden-import", f"{layer} must not import {sorted(forbidden)[0]}")
            if layer in {"ui", "display"} and set(parts).intersection(GPS_IO_NAMES):
                report(node, imported, "gps-io", "GPS parsing and streaming belong at the I/O boundary")
            if layer in {"ui", "display"} and "GPS_LOST_IMU_MAX_SEC" in parts:
                report(node, imported, "gps-threshold", "GPS-loss thresholds belong in navigation")

    for node in ast.walk(tree):
        scope = _scope(node, parents)
        scope_name = scope.name if scope else "<module>"
        if layer == "state" and (
            (isinstance(node, ast.Constant) and node.value in ("gpx_recorder", "_gpx_recorder"))
            or (isinstance(node, ast.Attribute) and node.attr in ("gpx_recorder", "_gpx_recorder"))
        ):
            symbol = node.value if isinstance(node, ast.Constant) else node.attr
            report(node, f"{scope_name}:{symbol}", "state-recording-io", "state handling directly references a GPX recorder")
        if isinstance(node, (ast.Import, ast.ImportFrom)) and layer == "display":
            for imported, _ in _imports(node):
                if imported.split(".")[0] == "pygame" and scope_name != "draw":
                    report(node, imported, "pygame-boundary", "pygame belongs in the explicit draw method")
        if isinstance(node, ast.Call):
            name = _name(node.func)
            base, _, suffix = name.partition(".")
            resolved = aliases.get(base, base) + (f".{suffix}" if suffix else "")
            leaf = resolved.rsplit(".", 1)[-1]
            if layer != "io" and leaf in {"__import__", "import_module"}:
                report(node, resolved, "dynamic-import", "dynamic imports bypass static dependency checks")
            if layer == "navigation" and leaf in FILE_NETWORK_CALLS:
                report(node, resolved, "navigation-io", "navigation must receive data, not perform file or network I/O")
            if layer in {"ui", "display"} and (
                leaf in GPS_IO_NAMES or any(part in GPS_IO_NAMES for part in resolved.split("."))
            ):
                report(node, resolved, "gps-io", "GPS parsing and streaming belong at the I/O boundary")
            if layer == "display" and leaf in {"classify_gps_loss_status", "NavigationEngine"}:
                report(node, resolved, "gps-logic", "display must consume navigation results, not compute them")
            if layer == "display" and (
                base.startswith("pygame") or resolved.split(".")[0] == "pygame"
            ) and scope_name not in {"draw", "_draw_osm_map", "_draw_amoled_hud", "_load_osm_tile"}:
                report(node, resolved, "pygame-boundary", "frame and HUD construction must not draw with pygame")
            if (
                layer == "display"
                and base == "surface"
                and leaf in {"blit", "fill", "set_clip"}
                and scope_name not in {"draw", "_draw_osm_map", "_draw_amoled_hud"}
            ):
                report(node, resolved, "pygame-boundary", "surface drawing belongs in the draw backend")
        if layer in {"ui", "display"} and isinstance(node, (ast.Assign, ast.AnnAssign, ast.Compare)):
            text = ast.unparse(node).lower()
            constants = {
                child.value for child in ast.walk(node)
                if isinstance(child, ast.Constant)
                and isinstance(child.value, (int, float))
                and not isinstance(child.value, bool)
            }
            if constants.intersection({300, 300.0, 300000}) and (
                ("gps" in text or "nav_fail" in text)
                and any(word in text for word in ("lost", "loss", "timeout", "threshold", "limit", "sec"))
            ):
                report(node, scope_name, "gps-threshold", "GPS-loss thresholds belong in navigation")
            elif isinstance(node, ast.Compare) and (
                "gps_lost_sec" in text or "gps_loss_sec" in text
            ):
                report(node, scope_name, "gps-logic", "GPS-loss classification belongs in navigation")
    return sorted(set(violations))


def runtime_files():
    for layer, patterns in RUNTIME_PATTERNS.items():
        for pattern in patterns:
            yield from ((layer, path) for path in sorted(ROOT.glob(pattern)))


def test_modular_runtime_architecture():
    files = list(runtime_files())
    assert {layer for layer, _ in files} == set(RUNTIME_PATTERNS)
    for patterns in RUNTIME_PATTERNS.values():
        for pattern in patterns:
            assert list(ROOT.glob(pattern)), f"No files matched runtime pattern {pattern}"
    checked = {path for _, path in files}
    for directory in ("amoled_Pysim", "display"):
        for path in (ROOT / directory).rglob("*.py"):
            relative = path.relative_to(ROOT)
            assert path in checked or any(relative.match(pattern) for pattern in PC_ONLY_PATTERNS), (
                f"Classify application file as a runtime layer or PC-only tool: {relative}"
            )
    violations = []
    for layer, path in files:
        violations.extend(find_violations(path.read_text(encoding="utf-8"), path.relative_to(ROOT), layer))
    unexpected = []
    for violation in violations:
        path, _, symbol, rule, _ = violation
        scope, _, name = symbol.partition(":")
        key = (Path(path).as_posix(), scope, name, rule)
        if key not in REVIEWED_EXCEPTIONS:
            unexpected.append(violation)
    assert not unexpected, "\n" + "\n".join(
        f"{path}:{line}: {rule}: {symbol}: {explanation}"
        for path, line, symbol, rule, explanation in unexpected
    )


@pytest.mark.parametrize(
    ("layer", "source", "expected_rule"),
    [
        ("navigation", "import time as clock\n", "forbidden-import"),
        ("navigation", "from pathlib import Path\nPath('x').read_text()\n", "navigation-io"),
        ("navigation", "from display import IMOLED_disp\n", "forbidden-import"),
        ("navigation", "import socket as net\nnet.socket()\n", "forbidden-import"),
        ("navigation", "__import__('time')\n", "dynamic-import"),
        ("state", "import time\n", "forbidden-import"),
        ("state", "def stop():\n    self.gpx_recorder.close()\n", "state-recording-io"),
        ("scheduler", "from datetime import datetime\n", "forbidden-import"),
        ("ui", "import pygame\n", "forbidden-import"),
        ("io", "import pygame\n", "forbidden-import"),
        ("display", "def render():\n    import pygame as pg\n    pg.draw.line()\n", "pygame-boundary"),
        ("display", "from gpxpy import parse\n", "forbidden-import"),
        ("display", "def hud():\n    return nav_core.classify_gps_loss_status(1, False)\n", "gps-logic"),
        ("display", "def render(surface):\n    surface.blit(image, (0, 0))\n", "pygame-boundary"),
        ("ui", "def read():\n    return load_track_points('x')\n", "gps-io"),
        ("ui", "from comm_and_io import GpxStreamBridge as Stream\n", "gps-io"),
        ("display", "if gps_lost_sec > 300:\n    pass\n", "gps-threshold"),
        ("display", "if snapshot.gps_lost_sec > limit:\n    pass\n", "gps-logic"),
        ("display", "from nav_core import GPS_LOST_IMU_MAX_SEC\n", "gps-threshold"),
    ],
)
def test_architecture_detector_rejects_violations(layer, source, expected_rule):
    assert expected_rule in {v[3] for v in find_violations(source, "fixture.py", layer)}


@pytest.mark.parametrize(
    ("layer", "source"),
    [
        ("ui", "DOUBLE_TAP_TIMEOUT_MS = 300\n"),
        ("display", "def draw_hud(draw):\n    draw.text((62, 300), 'x')\n"),
        ("display", "def draw(self, surface, frame):\n    import pygame\n    pygame.draw.line(surface, 1, 2, 3)\n"),
        ("display", "def hud(snapshot):\n    return snapshot.gps_status\n"),
        ("navigation", "def step(dt_sec):\n    return dt_sec + 1\n"),
        ("navigation", "def lookup(data):\n    return data.get('lat')\n"),
    ],
)
def test_architecture_detector_allows_valid_boundaries(layer, source):
    assert not find_violations(source, "fixture.py", layer)


def test_scheduler_preserves_contracts_through_rendering():
    from amoled_Pysim import comm_and_io as comm, nav_core
    from amoled_Pysim.Render_display import DisplayRenderer
    from amoled_Pysim.step_schedular import StepScheduler

    delivered = []
    renderer = DisplayRenderer(mode="hardware", hardware_sink=delivered.append)
    engine = nav_core.NavigationEngine()
    scheduler = StepScheduler(navigation_engine=engine, renderer=renderer)
    event = comm.UiEvent(
        comm.UiEventType.BTN_BOTTOM_LONG,
        timestamp_ms=1,
        payload={"timestamp_ms": 1, "hold_ms": 4000},
    )
    routed = comm.route_ui_event(event, current_state="NAV_RECORDING")
    assert routed.command_type == "BTN_BOTTOM_POWER_OFF"
    assert routed.payload["hold_ms"] == 4000

    with patch.object(engine, "step", wraps=engine.step) as step:
        result = scheduler.run_step(dt_sec=0.25)
    tick = step.call_args.args[0]
    assert isinstance(tick, comm.NavTickInput)
    assert tick.dt_sec == 0.25
    assert tick.sim_time_sec == 0.25
    assert len(tick.gps_samples) == 1
    assert isinstance(tick.gps_samples[0], comm.GpsSample)
    assert isinstance(result.solution, comm.NavSolution)
    assert isinstance(result.snapshot, comm.RenderSnapshot)
    assert result.frame.snapshot is result.snapshot
    assert delivered == [result.frame]
    for field in ("lat", "lon", "gps_status", "gps_lost_sec", "speed_kmh", "distance_km"):
        assert getattr(result.snapshot, field) == getattr(result.solution, field)
    assert result.frame.hud.gps_status == result.solution.gps_status.value


@pytest.mark.parametrize("status", ["GPS", "IMU", "NAV_FAIL"])
def test_hardware_frame_displays_navigation_status_without_pygame(status):
    from amoled_Pysim.comm_and_io import NavGpsStatus, RenderSnapshot
    from amoled_Pysim.Render_display import DisplayRenderer

    renderer = DisplayRenderer(mode="hardware")
    snapshot = RenderSnapshot(gps_status=NavGpsStatus(status), gps_lost_sec=301)
    with patch.dict("sys.modules", {"pygame": None}):
        frame = renderer.render(snapshot)
        with pytest.raises(RuntimeError, match="mode='pygame'"):
            renderer.draw(object(), frame)
    assert frame.hud.gps_status == status
    assert frame.snapshot is snapshot


def test_saved_position_io_reports_invalid_input(tmp_path):
    from amoled_Pysim.comm_and_io import read_last_known_position

    with pytest.raises(FileNotFoundError):
        read_last_known_position(tmp_path / "missing.json")
    path = tmp_path / "position.json"
    for text in ('{"lat": 91, "lon": 0}', '{"lat": 1, "lon": 2, "alt_m": NaN}', '[]'):
        path.write_text(text, encoding="utf-8")
        with pytest.raises(ValueError):
            read_last_known_position(path)
