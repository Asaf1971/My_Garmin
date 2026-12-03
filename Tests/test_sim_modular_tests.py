import ast
import importlib
from pathlib import Path
import sys
import types

import pytest

from amoled_Pysim import comm_and_io
from amoled_Pysim.comm_and_io import voltage_to_battery_pct
from amoled_Pysim.state_machine import NavSubState, SystemState


class FakeSurface:
    def __init__(self, size, flags=0, events=None):
        self.size = size
        self.flags = flags
        self.events = events
        self.fills = []
        self.blit_calls = []

    def fill(self, color):
        self.fills.append(color)
        if self.events is not None:
            self.events.append(("scene-fill", color))

    def blit(self, image, position):
        self.blit_calls.append((image, position))


class FakeText:
    def __init__(self, text):
        self.text = text

    def get_rect(self, center=None):
        return center

    def get_width(self):
        return len(self.text)


class FakeFont:
    def __init__(self, rendered):
        self.rendered = rendered

    def render(self, text, antialias, color):
        self.rendered.append(text)
        return FakeText(text)


class FakeRect:
    def __init__(self, x, y, width, height):
        self.x = x
        self.y = y
        self.width = width
        self.height = height
        self.center = (x + width // 2, y + height // 2)

    def collidepoint(self, point):
        px, py = point
        return self.x <= px <= self.x + self.width and self.y <= py <= self.y + self.height


def make_pygame(event_frames, events):
    pygame = types.ModuleType("pygame")
    pygame.Surface = lambda size, flags=0: FakeSurface(size, flags)
    pygame.SRCALPHA = 1
    pygame.Rect = FakeRect
    pygame.error = RuntimeError
    pygame.QUIT = "quit"
    pygame.KEYDOWN = "keydown"
    pygame.MOUSEBUTTONDOWN = "mouse-down"
    pygame.MOUSEMOTION = "mouse-motion"
    pygame.MOUSEBUTTONUP = "mouse-up"
    pygame.init = lambda: None
    pygame.quit = lambda: None
    pygame.font = types.SimpleNamespace(
        SysFont=lambda *args, **kwargs: FakeFont(events.rendered_text)
    )
    screen = FakeSurface((368, 448), events=events.timeline)
    pygame.display = types.SimpleNamespace(
        set_mode=lambda size: screen,
        set_caption=lambda caption: None,
        flip=lambda: events.timeline.append(("flip",)),
    )
    pygame.time = types.SimpleNamespace(
        Clock=lambda: types.SimpleNamespace(tick=lambda fps: 1000)
    )
    pygame.event = types.SimpleNamespace(
        get=lambda: event_frames.pop(0) if event_frames else []
    )
    pygame.draw = types.SimpleNamespace(
        line=lambda *args, **kwargs: None,
        rect=lambda *args, **kwargs: None,
        polygon=lambda *args, **kwargs: None,
        circle=lambda *args, **kwargs: None,
        lines=lambda *args, **kwargs: None,
    )
    pygame.image = types.SimpleNamespace(
        load=lambda path: types.SimpleNamespace(convert=lambda: FakeSurface((1, 1)))
    )
    pygame.transform = types.SimpleNamespace(
        scale=lambda image, size: image,
        smoothscale=lambda image, size: image,
        rotate=lambda image, angle: image,
    )
    return pygame, screen


class HarnessEvents:
    def __init__(self):
        self.timeline = []
        self.rendered_text = []


class FakeRecorder:
    active = False
    paused = False
    points_written = 0

    def __init__(self, recordings_dir):
        pass

    def close(self):
        pass


class FakeGpsReceiver:
    def __init__(self, host, port):
        pass

    def get_snapshot(self):
        return {"point": None, "seq": 0, "age_sec": 0.0, "sentences": 0}

    def stop(self):
        pass


class FakeBridge:
    def __init__(self, receiver, queue):
        pass

    def start(self):
        pass

    def poll(self, sim_time_s):
        return None


class FakeBudgetSimulator:
    def __init__(self, *args, **kwargs):
        pass

    def run_substep(self, fn, *args, **kwargs):
        return fn(*args, **kwargs), 0.0

    def evaluate_tick(self, **kwargs):
        return types.SimpleNamespace(warnings=[])

    def close(self, print_summary=False):
        pass


class FakeTileStore:
    def __init__(self, font_small, real_tiles_dir, lat0, lon0):
        self.font_small = font_small
        self.lat0 = lat0
        self.lon0 = lon0
        self.use_real_map = False

    def set_real_map(self, enabled):
        self.use_real_map = enabled

    def load_sim_tile(self, zoom_idx, tx, ty):
        return FakeSurface((256, 256))


class FakeCache:
    def __init__(self, loader, max_tiles):
        self.tiles = {(0, 0, 0): FakeSurface((256, 256))}

    def invalidate(self):
        pass

    def update_tiles(self, keys):
        return []


class FakeBatteryAdapter:
    def __init__(
        self,
        initial_voltage_v=7.3,
        brightness_pct=100,
        charger_connected=False,
        tau_charge=1.0,
        command_queue=None,
    ):
        self.voltage_v = initial_voltage_v
        self.brightness_pct = brightness_pct
        self.charger_connected = charger_connected
        self.charger_reads = []
        self.charger_sets = []
        self.step_calls = []

    def read_charger_connected(self):
        self.charger_reads.append(self.charger_connected)
        return self.charger_connected

    def set_charger_connected(self, connected):
        self.charger_connected = bool(connected)
        self.charger_sets.append(self.charger_connected)
        return True

    def read_voltage(self):
        return self.voltage_v

    def set_brightness_pct(self, brightness_pct):
        self.brightness_pct = brightness_pct

    def step_and_read(
        self,
        dt_s,
        brightness_pct=None,
        charger_connected=None,
        sim_time_s=0.0,
    ):
        self.step_calls.append({
            "dt_s": dt_s,
            "brightness_pct": brightness_pct,
            "charger_connected": charger_connected,
            "sim_time_s": sim_time_s,
        })
        if brightness_pct is not None:
            self.brightness_pct = brightness_pct
        if charger_connected is not None:
            self.charger_connected = bool(charger_connected)
        return types.SimpleNamespace(
            voltage_v=self.voltage_v,
            charger_connected=self.charger_connected,
            brightness_norm=self.brightness_pct / 100.0,
            tau_discharge_s=30.0,
        )


class FakeFsm:
    def __init__(self, state, brightness_pct):
        self.state = state
        self.brightness_pct = brightness_pct
        self.prev_state = SystemState.MAIN_MENU
        self.nav_substate = NavSubState.IDLE_NAV
        self.session_counter = 1
        self.recorded_points = []
        self.pan_offset_px = [0.0, 0.0]
        self.pan_active = False
        self.boot_elapsed_sec = 0.0
        self.boot_duration_sec = 1.0
        self.firmware_progress_pct = 0
        self.error_message = ""
        self.battery_calls = []

    @property
    def recorded_points_count(self):
        return len(self.recorded_points)

    def update_battery_logic(self, **kwargs):
        self.battery_calls.append(kwargs)
        return {}

    def handle_event(self, event_type, payload):
        return True

    def stop_recording(self):
        pass


def import_sim(monkeypatch, pygame):
    monkeypatch.setitem(sys.modules, "pygame", pygame)
    module_name = "amoled_Pysim.sim_modular"
    if module_name in sys.modules:
        return importlib.reload(sys.modules[module_name])
    return importlib.import_module(module_name)


def run_main(monkeypatch, state, brightness_pct=100, event_frames=None):
    if event_frames is None:
        event_frames = [[types.SimpleNamespace(type="quit")]]
    events = HarnessEvents()
    pygame, screen = make_pygame(event_frames, events)
    sim = import_sim(monkeypatch, pygame)
    points = [{
        "lat": 31.0,
        "lon": 35.0,
        "bearing_deg": 0.0,
        "speed_mps": 0.0,
    }]
    fsm = FakeFsm(state, brightness_pct)
    batteries = []

    def make_battery(**kwargs):
        battery = FakeBatteryAdapter(**kwargs)
        batteries.append(battery)
        return battery

    monkeypatch.setattr(sim.comm_and_io, "load_track_points", lambda path: points)
    monkeypatch.setattr(sim.comm_and_io, "GpxRecorder", FakeRecorder)
    monkeypatch.setattr(sim.comm_and_io, "UdpGpsBridge", FakeBridge)
    monkeypatch.setattr(sim, "LiveGpsUdpReceiver", FakeGpsReceiver)
    monkeypatch.setattr(sim.esp32_budget_sim, "Esp32BudgetSimulator", FakeBudgetSimulator)
    monkeypatch.setattr(sim.esp32_budget_sim, "BatteryIoAdapter", make_battery)
    monkeypatch.setattr(sim, "NavigationStateMachine", lambda **kwargs: fsm)
    monkeypatch.setattr(sim, "PygameTileStore", FakeTileStore)
    monkeypatch.setattr(sim.nav_core, "RAMTileCache", FakeCache)
    monkeypatch.setattr(sim.nav_core, "select_top5_tiles", lambda *args: (None, None, []))
    monkeypatch.setattr(sim.nav_core, "meters_to_latlon", lambda lat, lon, east, north: (lat, lon))
    monkeypatch.setattr(sim.nav_core, "offset_meters", lambda *args: (0.0, 0.0))
    monkeypatch.setattr(sim.nav_core, "tile_bounds_meters", lambda *args: (0.0, 0.0, 0.0, 0.0))
    monkeypatch.setattr(sim, "print", lambda *args, **kwargs: None, raising=False)
    return sim, fsm, batteries, events, screen


def test_sim_module_imports_with_expected_screen_and_zoom_defaults(monkeypatch):
    events = HarnessEvents()
    pygame, _ = make_pygame([], events)
    sim = import_sim(monkeypatch, pygame)

    assert sim.SCREEN_W == 368
    assert sim.SCREEN_H == 448
    assert sim.SIM_TO_OSM_ZOOM == [11, 12, 13, 14, 15, 16]
    assert sim.TICK_SECONDS == 1.0
    assert callable(sim.main)


def test_sim_delegates_battery_logic_and_has_no_local_thresholds(monkeypatch):
    sim, fsm, batteries, _, _ = run_main(
        monkeypatch,
        SystemState.MAIN_MENU,
        event_frames=[[types.SimpleNamespace(type="quit")]],
    )
    assert sim.voltage_to_battery_pct is comm_and_io.voltage_to_battery_pct
    converted_voltages = []
    original_converter = sim.voltage_to_battery_pct

    def spy_converter(voltage_v):
        converted_voltages.append(voltage_v)
        return original_converter(voltage_v)

    monkeypatch.setattr(sim, "voltage_to_battery_pct", spy_converter)
    sim.main()

    assert converted_voltages == [batteries[0].voltage_v]
    assert fsm.battery_calls == [{
        "battery_pct": original_converter(batteries[0].voltage_v),
        "battery_voltage_v": batteries[0].voltage_v,
        "charger_connected": False,
    }]

    tree = ast.parse(Path(sim.__file__).read_text(encoding="utf-8"))
    forbidden_calls = {
        "update_battery_low_power",
        "toggle_charger",
        "draw_charger_button_highlighted",
    }
    ast_nodes = list(ast.walk(tree))
    forbidden_identifiers = set()
    for node in ast_nodes:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            forbidden_identifiers.add(node.name)
        if isinstance(node, ast.Attribute):
            forbidden_identifiers.add(node.attr)
        if isinstance(node, ast.Name):
            forbidden_identifiers.add(node.id)
    assert not forbidden_identifiers & forbidden_calls
    assert not {
        node.id
        for node in ast_nodes
        if isinstance(node, ast.Name)
    } & {"LOW_POWER_ENTER_PCT", "SAFE_MODE_VOLTAGE_V"}
    for node in ast_nodes:
        if not isinstance(node, ast.Compare):
            continue
        compared_names = {
            child.id for child in ast.walk(node) if isinstance(child, ast.Name)
        }
        compared_names.update(
            child.attr
            for child in ast.walk(node)
            if isinstance(child, ast.Attribute)
        )
        if {"battery_pct", "battery_voltage_v", "voltage_v"} & compared_names:
            assert not any(
                isinstance(child, ast.Constant)
                and isinstance(child.value, (int, float))
                and child.value in (2, 2.0, 20, 20.0)
                for child in ast.walk(node)
            )

    battery_assignment = next(
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "battery_pct" for target in node.targets)
    )
    assert isinstance(battery_assignment.value, ast.Call)
    assert isinstance(battery_assignment.value.func, ast.Name)
    assert battery_assignment.value.func.id == "voltage_to_battery_pct"
    assert ast.unparse(battery_assignment.value.args[0]) == "reading.voltage_v"


def test_safe_mode_charger_click_updates_state_used_on_following_tick(monkeypatch):
    mouse_down = types.SimpleNamespace(
        type="mouse-down",
        button=1,
        pos=(200, 42),
    )
    events = [
        [mouse_down],
        [],
        [types.SimpleNamespace(type="quit")],
    ]
    sim, fsm, batteries, _, _ = run_main(
        monkeypatch,
        SystemState.SAFE_MODE,
        brightness_pct=0,
        event_frames=events,
    )
    sim.main()

    battery = batteries[0]
    assert {
        "charger_sets": battery.charger_sets,
        "charger_reads": battery.charger_reads,
        "battery_step_states": [
            call["charger_connected"] for call in battery.step_calls
        ],
        "fsm_states": [call["charger_connected"] for call in fsm.battery_calls],
    } == {
        "charger_sets": [True],
        "charger_reads": [False, True, True],
        "battery_step_states": [False, True, True],
        "fsm_states": [False, True, True],
    }


def test_overlay_runs_once_per_frame_before_safe_mode_charger_button(monkeypatch):
    sim, _, _, events, _ = run_main(
        monkeypatch,
        SystemState.SAFE_MODE,
        brightness_pct=0,
        event_frames=[[], [types.SimpleNamespace(type="quit")]],
    )
    original_overlay = sim.apply_brightness_overlay
    original_draw_button = sim.draw_button
    overlay_calls = []
    charger_buttons = []

    def overlay_spy(screen, brightness_pct):
        original_overlay(screen, brightness_pct)
        overlay_calls.append(brightness_pct)
        events.timeline.append(("overlay", brightness_pct))

    def draw_button_spy(screen, rect, *args, **kwargs):
        original_draw_button(screen, rect, *args, **kwargs)
        if (rect.x, rect.y, rect.width, rect.height) == (180, 32, 74, 20):
            charger_buttons.append(rect)
            events.timeline.append(("charger-button", rect))

    monkeypatch.setattr(sim, "apply_brightness_overlay", overlay_spy)
    monkeypatch.setattr(sim, "draw_button", draw_button_spy)
    sim.main()

    assert overlay_calls == [0, 0]
    assert len(charger_buttons) == 2
    assert charger_buttons[0] is charger_buttons[1]
    assert events.timeline.count(("flip",)) == 2
    for frame_index in range(2):
        fill_index = next(i for i, item in enumerate(events.timeline) if item[0] == "scene-fill")
        overlay_index = next(i for i, item in enumerate(events.timeline) if item[0] == "overlay")
        button_index = next(i for i, item in enumerate(events.timeline) if item[0] == "charger-button")
        flip_index = next(i for i, item in enumerate(events.timeline) if item[0] == "flip")
        assert fill_index < overlay_index < button_index < flip_index
        del events.timeline[:flip_index + 1]


@pytest.mark.parametrize("state", [SystemState.NAV_RECORDING, SystemState.SETTINGS])
def test_navigation_and_settings_render_without_unbound_battery_values(monkeypatch, state):
    sim, fsm, batteries, events, _ = run_main(
        monkeypatch,
        state,
        event_frames=[[types.SimpleNamespace(type="quit")]],
    )
    sim.main()

    assert batteries
    assert fsm.battery_calls
    if state == SystemState.SETTINGS:
        assert not any("[LP]" in text for text in events.rendered_text)


def test_tile_store_draws_labels_and_caches_missing_osm_tiles(monkeypatch, tmp_path):
    events = HarnessEvents()
    pygame, _ = make_pygame([], events)
    sim = import_sim(monkeypatch, pygame)
    font = FakeFont(events.rendered_text)
    store = sim.PygameTileStore(font, tmp_path, 31.0, 35.0)

    tile = store.load_sim_tile(4, 3, -2)

    assert isinstance(tile, FakeSurface)
    assert tile.size == (sim.TILE_PX, sim.TILE_PX)
    assert any("Z15 [3,-2]" in text for text in events.rendered_text)
    assert store.load_osm_tile(15, 123, 456) is None
    assert (15, 123, 456) in store._osm_cache


def test_brightness_overlay_respects_limits(monkeypatch):
    events = HarnessEvents()
    pygame, screen = make_pygame([], events)
    sim = import_sim(monkeypatch, pygame)

    sim.apply_brightness_overlay(screen, 100)
    assert screen.blit_calls == []

    sim.apply_brightness_overlay(screen, 50)
    assert len(screen.blit_calls) == 1
    overlay, position = screen.blit_calls[0]
    assert isinstance(overlay, FakeSurface)
    assert position == (0, 0)
    assert overlay.fills == [(0, 0, 0, 70)]
