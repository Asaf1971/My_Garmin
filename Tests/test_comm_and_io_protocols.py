"""Deterministic protocol tests for comm_and_io without UI or hardware dependencies."""

import math
import socket
import sys
import time
import unittest
from dataclasses import FrozenInstanceError, fields
from datetime import datetime, timedelta, timezone
from pathlib import Path


_PROJECT_ROOT = Path(__file__).resolve().parents[1]
_SIMULATOR_DIR = _PROJECT_ROOT / "amoled_Pysim"
if str(_SIMULATOR_DIR) not in sys.path:
    sys.path.insert(0, str(_SIMULATOR_DIR))

import comm_and_io as comm


def valid_payload(event_type):
    """Return a minimal schema-valid payload for a UI event type."""
    payloads = {
        comm.UiEventType.BTN_TOP_SHORT: {
            "timestamp_ms": 10,
            "active_overlay": comm.OverlayType.NONE,
        },
        comm.UiEventType.BTN_TOP_LONG: {"timestamp_ms": 10, "hold_ms": 1000},
        comm.UiEventType.BTN_BOTTOM_SHORT: {
            "timestamp_ms": 10,
            "active_overlay": comm.OverlayType.NONE,
        },
        comm.UiEventType.BTN_BOTTOM_LONG: {
            "timestamp_ms": 10,
            "hold_ms": comm.BOTTOM_LONG_PRESS_MIN_MS,
        },
        comm.UiEventType.OPEN_OVERLAY: {
            "overlay": comm.OverlayType.BRIGHTNESS,
            "timeout_ms": 3000,
        },
        comm.UiEventType.CLOSE_OVERLAY: {
            "reason": comm.CloseOverlayReason.USER_TAP,
        },
        comm.UiEventType.OVERLAY_STEP_UP: {
            "target": comm.OverlayType.BRIGHTNESS,
            "step": 1,
        },
        comm.UiEventType.OVERLAY_STEP_DOWN: {
            "target": comm.OverlayType.BRIGHTNESS,
            "step": 1,
        },
        comm.UiEventType.SET_BRIGHTNESS_PCT: {"pct": 73},
        comm.UiEventType.SET_ZOOM_LEVEL: {"zoom": 14},
        comm.UiEventType.MAP_PAN_DELTA: {"dx_px": 2, "dy_px": -3},
        comm.UiEventType.MAP_RECENTER: {"timestamp_ms": 10},
        comm.UiEventType.OPEN_SETTINGS: {"timestamp_ms": 10},
        comm.UiEventType.TOGGLE_MAP_ORIENTATION: {"timestamp_ms": 10},
        comm.UiEventType.CLOSE_SETTINGS: {"timestamp_ms": 10},
        comm.UiEventType.SELECT_SETTING: {"setting": comm.SettingKey.BRIGHTNESS},
        comm.UiEventType.ADJUST_SETTING: {
            "setting": comm.SettingKey.BRIGHTNESS,
            "delta": 1,
        },
        comm.UiEventType.SET_MAP_PAN: {
            "pan_offset_px": (12.5, -8.0),
            "pan_active": True,
        },
        comm.UiEventType.SELECT_MAIN_MENU_CARD: {"card": comm.MainMenuCard.NAVIGATION},
        comm.UiEventType.ACTIVATE_MAIN_MENU_CARD: {"card": comm.MainMenuCard.NAVIGATION},
        comm.UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS: {"delta": 1},
    }
    return payloads[event_type]


def make_event(event_type, payload=None):
    return comm.UiEvent(
        event_type=event_type,
        timestamp_ms=123,
        payload=valid_payload(event_type) if payload is None else payload,
    )


class MessageAndSnapshotProtocolTests(unittest.TestCase):
    def test_all_event_types_have_schema_definitions(self):
        self.assertEqual(len(comm.UiEventType), 21)
        self.assertEqual(set(comm.UiEventType), set(comm.UI_EVENT_PAYLOAD_SCHEMAS))
        self.assertIn(comm.UiEventType.TOGGLE_MAP_ORIENTATION, comm.UI_EVENT_PAYLOAD_SCHEMAS)

        self.assertNotIn("source", {item.name for item in fields(comm.UiEvent)})

    def test_protocol_enum_values(self):
        self.assertEqual(
            [item.value for item in comm.MapOrientation],
            ["HEAD_UP", "NORTH_UP"],
        )
        self.assertEqual(
            [item.value for item in comm.OverlayType],
            ["NONE", "BRIGHTNESS", "ZOOM"],
        )
        self.assertEqual(
            [item.value for item in comm.CloseOverlayReason],
            ["TIMEOUT", "USER_TAP", "STATE_CHANGE"],
        )
        self.assertEqual(
            [item.value for item in comm.GuardStatus],
            ["OK", "IGNORED_IN_STATE", "INVALID_PAYLOAD"],
        )
        self.assertEqual(
            [item.value for item in comm.RouteStatus],
            ["ROUTED", "IGNORED", "REJECTED"],
        )

    def test_protocol_boundary_constants(self):
        self.assertEqual(
            (comm.BRIGHTNESS_MIN_PCT, comm.BRIGHTNESS_MAX_PCT),
            (0, 100),
        )
        self.assertEqual((comm.ZOOM_MIN_LEVEL, comm.ZOOM_MAX_LEVEL), (11, 16))
        self.assertEqual(comm.LONG_PRESS_MIN_MS, 1000)
        self.assertEqual(comm.BOTTOM_LONG_PRESS_MIN_MS, 1500)
        self.assertEqual(comm.POWER_ON_HOLD_MIN_MS, 4000)
        self.assertEqual(comm.POWER_OFF_HOLD_MIN_MS, 4000)
        self.assertEqual(comm.DEFAULT_OVERLAY_TIMEOUT_MS, 3000)
        self.assertEqual(comm.DEFAULT_OVERLAY_STEP, 1)

    def test_render_snapshot_defaults_and_frozen_fields(self):
        snapshot = comm.RenderSnapshot()
        self.assertIsNone(snapshot.clock_hhmm)
        self.assertEqual(snapshot.state, "IDLE_NAV")
        self.assertEqual(snapshot.gps_status, comm.NavGpsStatus.GPS)
        self.assertEqual(snapshot.map_orientation, comm.MapOrientation.HEAD_UP.value)
        self.assertEqual(snapshot.active_overlay, comm.OverlayType.NONE)

        for item in fields(snapshot):
            with self.subTest(field=item.name):
                with self.assertRaises((FrozenInstanceError, AttributeError)):
                    setattr(snapshot, item.name, getattr(snapshot, item.name))

    def test_clock_formatting_is_utc_and_wraps_deterministically(self):
        clock = comm.clock_hhmm_from_timestamp
        self.assertEqual(clock(datetime(2024, 1, 1, 12, 34, tzinfo=timezone(timedelta(hours=2)))), "10:34")
        self.assertEqual(clock(datetime(2024, 1, 1, 12, 34)), "12:34")
        self.assertEqual(clock(86399, elapsed_sec=1), "00:00")
        self.assertEqual(clock(-60), "23:59")
        for invalid in (None, True, float("nan"), float("inf"), 10 ** 1000, "12:34"):
            self.assertIsNone(clock(invalid))
        self.assertIsNone(clock(0, elapsed_sec=10 ** 1000))
        self.assertEqual(comm.build_render_snapshot(None, clock_hhmm="12:34").clock_hhmm, "12:34")
        with self.assertRaises(ValueError):
            comm.build_render_snapshot(None, clock_hhmm=1234)


class GuardAndRouterProtocolTests(unittest.TestCase):
    def test_main_menu_events_validate_payloads_and_state(self):
        for event_type in (comm.UiEventType.SELECT_MAIN_MENU_CARD,
                           comm.UiEventType.ACTIVATE_MAIN_MENU_CARD,
                           comm.UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS):
            event = make_event(event_type)
            self.assertTrue(comm.route_ui_event(event, "MAIN_MENU").routed)
            self.assertEqual(comm.route_ui_event(event, "NAV_RECORDING").status, comm.RouteStatus.IGNORED)
        for delta in (-2, 0, 2, True):
            event = make_event(comm.UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS, {"delta": delta})
            self.assertEqual(comm.route_ui_event(event, "MAIN_MENU").status, comm.RouteStatus.REJECTED)

    def test_every_event_routes_deterministically_with_a_valid_payload(self):
        for event_type in comm.UiEventType:
            with self.subTest(event_type=event_type):
                state = "IDLE_NAV"
                if event_type == comm.UiEventType.MAP_PAN_DELTA:
                    state = "NAV_RECORDING"
                elif event_type == comm.UiEventType.SET_MAP_PAN:
                    state = "RECORDING"
                elif event_type == comm.UiEventType.OPEN_SETTINGS:
                    state = "MAIN_MENU"
                elif event_type in (
                    comm.UiEventType.SELECT_MAIN_MENU_CARD,
                    comm.UiEventType.ACTIVATE_MAIN_MENU_CARD,
                    comm.UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS,
                ):
                    state = "MAIN_MENU"
                elif event_type in (
                    comm.UiEventType.CLOSE_SETTINGS,
                    comm.UiEventType.SELECT_SETTING,
                    comm.UiEventType.ADJUST_SETTING,
                ):
                    state = "SETTINGS"
                guarded = comm.guard_ui_event(make_event(event_type), current_state=state)
                routed = comm.route_ui_event(make_event(event_type), current_state=state)
                self.assertEqual(guarded.status, comm.GuardStatus.OK)
                self.assertEqual(routed.status, comm.RouteStatus.ROUTED)
                self.assertTrue(routed.routed)
                self.assertIsNotNone(routed.command_type)

    def test_non_positive_payload_timestamp_ms_is_rejected(self):
        timestamped_event_types = (
            comm.UiEventType.TOGGLE_MAP_ORIENTATION,
            comm.UiEventType.BTN_TOP_SHORT,
            comm.UiEventType.BTN_TOP_LONG,
            comm.UiEventType.MAP_RECENTER,
            comm.UiEventType.OPEN_SETTINGS,
            comm.UiEventType.CLOSE_SETTINGS,
        )
        for event_type in timestamped_event_types:
            for timestamp_ms in (0, -1):
                with self.subTest(event_type=event_type, timestamp_ms=timestamp_ms):
                    payload = valid_payload(event_type)
                    payload["timestamp_ms"] = timestamp_ms
                    guarded = comm.guard_ui_event(make_event(event_type, payload))
                    routed = comm.route_ui_event(make_event(event_type, payload))
                    self.assertEqual(guarded.status, comm.GuardStatus.INVALID_PAYLOAD)
                    self.assertEqual(
                        guarded.reason,
                        "Invalid timestamp_ms: must be > 0",
                    )
                    self.assertEqual(routed.status, comm.RouteStatus.REJECTED)
                    self.assertIsNone(routed.command_type)

    def test_positive_payload_timestamp_ms_routes_normally(self):
        for event_type in (
            comm.UiEventType.TOGGLE_MAP_ORIENTATION,
            comm.UiEventType.BTN_TOP_SHORT,
            comm.UiEventType.MAP_RECENTER,
            comm.UiEventType.OPEN_SETTINGS,
            comm.UiEventType.CLOSE_SETTINGS,
        ):
            with self.subTest(event_type=event_type):
                payload = valid_payload(event_type)
                payload["timestamp_ms"] = 1
                state = "MAIN_MENU" if event_type == comm.UiEventType.OPEN_SETTINGS else (
                    "SETTINGS" if event_type == comm.UiEventType.CLOSE_SETTINGS else "IDLE_NAV"
                )
                guarded = comm.guard_ui_event(make_event(event_type, payload), current_state=state)
                routed = comm.route_ui_event(make_event(event_type, payload), current_state=state)
                self.assertEqual(guarded.status, comm.GuardStatus.OK)
                self.assertEqual(routed.status, comm.RouteStatus.ROUTED)

    def test_negative_event_timestamp_ms_is_rejected(self):
        event = comm.UiEvent(
            event_type=comm.UiEventType.TOGGLE_MAP_ORIENTATION,
            timestamp_ms=-1,
            payload={"timestamp_ms": 1},
        )
        guarded = comm.guard_ui_event(event)
        routed = comm.route_ui_event(event)
        self.assertEqual(guarded.status, comm.GuardStatus.INVALID_PAYLOAD)
        self.assertEqual(routed.status, comm.RouteStatus.REJECTED)

    def test_brightness_quantization_and_boundaries(self):
        cases = (
            (-100, 5),
            (0, 5),
            (73, 80),
            (100, 100),
            (250, 100),
        )
        for raw, expected in cases:
            with self.subTest(raw=raw):
                result = comm.route_ui_event(
                    make_event(comm.UiEventType.SET_BRIGHTNESS_PCT, {"pct": raw})
                )
                self.assertEqual(result.status, comm.RouteStatus.ROUTED)
                self.assertEqual(result.payload["pct"], expected)

    def test_zoom_levels_are_clamped_and_invalid_types_rejected(self):
        for value, expected in (
            (comm.ZOOM_MIN_LEVEL, comm.ZOOM_MIN_LEVEL),
            (comm.ZOOM_MAX_LEVEL, comm.ZOOM_MAX_LEVEL),
            (comm.ZOOM_MIN_LEVEL - 4, comm.ZOOM_MIN_LEVEL),
            (comm.ZOOM_MAX_LEVEL + 4, comm.ZOOM_MAX_LEVEL),
        ):
            with self.subTest(value=value):
                result = comm.route_ui_event(
                    make_event(comm.UiEventType.SET_ZOOM_LEVEL, {"zoom": value})
                )
                self.assertEqual(result.status, comm.RouteStatus.ROUTED)
                self.assertEqual(result.payload["zoom"], expected)

        for invalid in (True, "14"):
            with self.subTest(invalid=invalid):
                result = comm.route_ui_event(
                    make_event(comm.UiEventType.SET_ZOOM_LEVEL, {"zoom": invalid})
                )
                self.assertEqual(result.status, comm.RouteStatus.REJECTED)
                self.assertIsNone(result.command_type)

    def test_overlay_payloads_and_each_close_reason(self):
        opened = comm.route_ui_event(
            make_event(
                comm.UiEventType.OPEN_OVERLAY,
                {
                    "overlay": comm.OverlayType.ZOOM,
                    "timeout_ms": comm.DEFAULT_OVERLAY_TIMEOUT_MS,
                },
            )
        )
        self.assertEqual(opened.status, comm.RouteStatus.ROUTED)

        for reason in comm.CloseOverlayReason:
            with self.subTest(reason=reason):
                closed = comm.route_ui_event(
                    make_event(comm.UiEventType.CLOSE_OVERLAY, {"reason": reason})
                )
                self.assertEqual(closed.status, comm.RouteStatus.ROUTED)

        invalid_payloads = (
            (comm.UiEventType.OPEN_OVERLAY, {"overlay": comm.OverlayType.NONE}),
            (
                comm.UiEventType.OPEN_OVERLAY,
                {"overlay": "ZOOM", "timeout_ms": 3000},
            ),
            (
                comm.UiEventType.OPEN_OVERLAY,
                {"overlay": comm.OverlayType.ZOOM, "timeout_ms": "3000"},
            ),
            (comm.UiEventType.CLOSE_OVERLAY, {"reason": "USER_TAP"}),
            (comm.UiEventType.CLOSE_OVERLAY, {}),
        )
        for event_type, payload in invalid_payloads:
            with self.subTest(event_type=event_type, payload=payload):
                result = comm.route_ui_event(make_event(event_type, payload))
                self.assertEqual(result.status, comm.RouteStatus.REJECTED)
                self.assertIsNone(result.command_type)

    def test_long_press_thresholds_and_bottom_short_press(self):
        for event_type, minimum in (
            (comm.UiEventType.BTN_TOP_LONG, comm.LONG_PRESS_MIN_MS),
            (comm.UiEventType.BTN_BOTTOM_LONG, comm.BOTTOM_LONG_PRESS_MIN_MS),
        ):
            for hold_ms, expected in (
                (minimum - 1, comm.RouteStatus.IGNORED),
                (minimum, comm.RouteStatus.ROUTED),
                (minimum + 1, comm.RouteStatus.ROUTED),
                (2999, comm.RouteStatus.ROUTED),
                (4000, comm.RouteStatus.ROUTED),
                (5000, comm.RouteStatus.ROUTED),
            ):
                with self.subTest(event_type=event_type, hold_ms=hold_ms):
                    payload = {"timestamp_ms": 20, "hold_ms": hold_ms}
                    result = comm.route_ui_event(make_event(event_type, payload))
                    self.assertEqual(result.status, expected)

        for hold_ms, expected_command in (
            (1000, "STOP_RECORD"),
            (2999, "STOP_RECORD"),
            (3000, "BTN_TOP_LONG"),
            (3999, "BTN_TOP_LONG"),
            (4000, "BTN_TOP_LONG"),
            (5000, "BTN_TOP_LONG"),
        ):
            with self.subTest(hold_ms=hold_ms):
                result = comm.route_ui_event(
                    make_event(
                        comm.UiEventType.BTN_TOP_LONG,
                        {"timestamp_ms": 20, "hold_ms": hold_ms},
                    )
                )
                self.assertEqual(result.status, comm.RouteStatus.ROUTED)
                self.assertEqual(result.command_type, expected_command)

        for hold_ms, expected_command in (
            (1500, "BTN_BOTTOM_LONG"),
            (3999, "BTN_BOTTOM_LONG"),
            (4000, "BTN_BOTTOM_POWER_OFF"),
            (5000, "BTN_BOTTOM_POWER_OFF"),
        ):
            with self.subTest(hold_ms=hold_ms):
                result = comm.route_ui_event(
                    make_event(
                        comm.UiEventType.BTN_BOTTOM_LONG,
                        {"timestamp_ms": 20, "hold_ms": hold_ms},
                    )
                )
                self.assertEqual(result.status, comm.RouteStatus.ROUTED)
                self.assertEqual(result.command_type, expected_command)

        for invalid_hold_ms in (True, "3000", 1000.5, None):
            with self.subTest(invalid_hold_ms=invalid_hold_ms):
                result = comm.route_ui_event(
                    make_event(
                        comm.UiEventType.BTN_TOP_LONG,
                        {"timestamp_ms": 20, "hold_ms": invalid_hold_ms},
                    )
                )
                self.assertEqual(result.status, comm.RouteStatus.REJECTED)
                self.assertIsNone(result.command_type)

        bottom_short = comm.route_ui_event(make_event(comm.UiEventType.BTN_BOTTOM_SHORT))
        self.assertEqual(bottom_short.status, comm.RouteStatus.ROUTED)

    def test_missing_fields_wrong_keys_and_wrong_types_are_rejected(self):
        invalid_events = (
            (comm.UiEventType.SET_BRIGHTNESS_PCT, {}),
            (comm.UiEventType.SET_BRIGHTNESS_PCT, {"brightness_pct": 73}),
            (comm.UiEventType.SET_BRIGHTNESS_PCT, {"pct": True}),
            (comm.UiEventType.SET_BRIGHTNESS_PCT, {"pct": "73"}),
            (comm.UiEventType.SET_ZOOM_LEVEL, {"zoom_level": 14}),
            (comm.UiEventType.OPEN_OVERLAY, {"overlay": comm.OverlayType.ZOOM}),
            (comm.UiEventType.MAP_PAN_DELTA, {"dx_px": 2}),
            (comm.UiEventType.MAP_PAN_DELTA, {"dx_px": "2", "dy_px": 1}),
            (
                comm.UiEventType.SET_MAP_PAN,
                {"pan_offset_px": (float("nan"), 0.0), "pan_active": True},
            ),
            (comm.UiEventType.OVERLAY_STEP_UP, {"target": comm.OverlayType.ZOOM}),
            (comm.UiEventType.BTN_TOP_LONG, {"timestamp_ms": 20}),
            (comm.UiEventType.BTN_TOP_LONG, {"timestamp_ms": 20, "hold_ms": True}),
        )
        for event_type, payload in invalid_events:
            with self.subTest(event_type=event_type, payload=payload):
                guard = comm.guard_ui_event(make_event(event_type, payload))
                route = comm.route_ui_event(make_event(event_type, payload))
                self.assertEqual(guard.status, comm.GuardStatus.INVALID_PAYLOAD)
                self.assertEqual(route.status, comm.RouteStatus.REJECTED)
                self.assertIsNone(route.command_type)

    def test_each_schema_field_rejects_a_value_of_the_wrong_type(self):
        for event_type, schema in comm.UI_EVENT_PAYLOAD_SCHEMAS.items():
            for key, expected_type in schema.items():
                with self.subTest(event_type=event_type, key=key):
                    payload = valid_payload(event_type)
                    if expected_type is int:
                        payload[key] = True
                    elif expected_type is bool:
                        payload[key] = 1
                    elif expected_type is tuple:
                        payload[key] = [1.0, 2.0]
                    else:
                        payload[key] = next(iter(expected_type)).value
                    result = comm.route_ui_event(make_event(event_type, payload))
                    self.assertEqual(result.status, comm.RouteStatus.REJECTED)
                    self.assertIsNone(result.command_type)

        malformed = comm.UiEvent(comm.UiEventType.SET_BRIGHTNESS_PCT, payload=None)
        self.assertEqual(
            comm.route_ui_event(malformed).status,
            comm.RouteStatus.REJECTED,
        )

    def test_map_pan_is_gated_by_state(self):
        for event_type in (
            comm.UiEventType.MAP_PAN_DELTA,
            comm.UiEventType.MAP_RECENTER,
        ):
            for state in (
                "IDLE_NAV",
                "RECORDING",
                "PAUSED",
                "NAV_RECORDING",
                "NAV_PAUSED",
                "MAIN_MENU",
                "LOW_POWER",
            ):
                with self.subTest(event_type=event_type, state=state):
                    result = comm.route_ui_event(
                        make_event(event_type),
                        current_state=state,
                    )
                    expected = (
                        comm.RouteStatus.ROUTED
                        if state in (
                            "IDLE_NAV",
                            "RECORDING",
                            "PAUSED",
                            "NAV_RECORDING",
                            "NAV_PAUSED",
                        )
                        else comm.RouteStatus.IGNORED
                    )
                    self.assertEqual(result.status, expected)

        self.assertEqual(
            comm.route_ui_event(
                make_event(comm.UiEventType.SET_MAP_PAN),
                current_state="SETTINGS",
            ).status,
            comm.RouteStatus.ROUTED,
        )
        self.assertEqual(
            comm.route_ui_event(
                make_event(comm.UiEventType.SET_MAP_PAN),
                current_state="POWER_OFF",
            ).status,
            comm.RouteStatus.IGNORED,
        )

    def test_settings_events_are_gated_to_menu_and_settings_states(self):
        open_result = comm.route_ui_event(
            make_event(comm.UiEventType.OPEN_SETTINGS),
            current_state="NAV_RECORDING",
        )
        self.assertEqual(open_result.status, comm.RouteStatus.ROUTED)
        self.assertEqual(
            comm.route_ui_event(
                make_event(comm.UiEventType.OPEN_SETTINGS),
                current_state="POWER_OFF",
            ).status,
            comm.RouteStatus.IGNORED,
        )
        for event_type in (
            comm.UiEventType.CLOSE_SETTINGS,
            comm.UiEventType.SELECT_SETTING,
            comm.UiEventType.ADJUST_SETTING,
        ):
            with self.subTest(event_type=event_type):
                self.assertEqual(
                    comm.route_ui_event(
                        make_event(event_type),
                        current_state="SETTINGS",
                    ).status,
                    comm.RouteStatus.ROUTED,
                )
                self.assertEqual(
                    comm.route_ui_event(
                        make_event(event_type),
                        current_state="NAV_RECORDING",
                    ).status,
                    comm.RouteStatus.IGNORED,
                )


class QueueAndIoBoundaryTests(unittest.TestCase):
    def test_command_queue_fifo_clear_and_overflow_count(self):
        queue = comm.DeterministicCommandQueue(max_queue_len=2)
        first = comm.SimMessage("FIRST", {"n": 1}, sim_time_s=1.0)
        second = comm.SimMessage("SECOND", {"n": 2}, sim_time_s=2.0)
        self.assertTrue(queue.push(first))
        self.assertTrue(queue.push(second))
        self.assertFalse(queue.push("THIRD"))
        self.assertEqual(queue.dropped_count, 1)

        self.assertEqual(queue.pop_all(), [first, second])
        self.assertEqual(len(queue), 0)
        self.assertEqual(queue.pop_all(), [])
        self.assertTrue(queue.push("AFTER_CLEAR"))
        self.assertEqual([msg.msg_type for msg in queue.pop_all()], ["AFTER_CLEAR"])

    def test_io_adapter_enqueues_only_routed_events_and_counts_results(self):
        queue = comm.DeterministicCommandQueue()
        adapter = comm.IoBoundaryAdapter(queue)
        sample = comm.IoSampleInput(
            raw_events=[
                (comm.UiEventType.SET_BRIGHTNESS_PCT, {"pct": 73}, 100),
                (comm.UiEventType.MAP_PAN_DELTA, {"dx_px": 1, "dy_px": 2}, 101),
                (comm.UiEventType.SET_ZOOM_LEVEL, {"zoom": "bad"}, 102),
            ]
        )

        summary = adapter.sample_and_route(
            sample,
            current_state="MAIN_MENU",
            sim_time_s=4.5,
        )

        self.assertEqual(summary.routed_count, 1)
        self.assertEqual(summary.ignored_count, 1)
        self.assertEqual(summary.rejected_count, 1)
        self.assertEqual(
            (adapter.total_routed, adapter.total_ignored, adapter.total_rejected),
            (1, 1, 1),
        )
        messages = queue.pop_all()
        self.assertEqual(len(messages), 1)
        self.assertIsInstance(messages[0], comm.SimMessage)
        self.assertEqual(messages[0].msg_type, "SET_BRIGHTNESS_PCT")
        self.assertEqual(messages[0].payload, {"pct": 80})
        self.assertEqual(messages[0].sim_time_s, 4.5)

    def test_battery_and_charger_helpers_are_stateless_conversions(self):
        self.assertEqual(comm.voltage_to_battery_pct(1.0), 0.0)
        self.assertEqual(comm.voltage_to_battery_pct(4.8), 20.0)
        self.assertEqual(comm.voltage_to_battery_pct(25.0), 100.0)
        self.assertAlmostEqual(comm.voltage_to_battery_pct(13.0), 54.1666666667)
        self.assertFalse(comm.read_charger_connected(False))
        self.assertTrue(comm.read_charger_connected(True))
        self.assertTrue(comm.read_charger_connected(source_fn=lambda: True))
        self.assertFalse(comm.read_charger_connected(source_fn=lambda: False))


def valid_gps_sample(**overrides):
    values = {
        "source": "GPX",
        "seq": 1,
        "timestamp_sec": 1.0,
        "lat": 47.0,
        "lon": 8.0,
        "alt_m": 500.0,
        "speed_mps": 2.0,
        "bearing_deg": 370.0,
        "valid": True,
    }
    values.update(overrides)
    return comm.GpsSample(**values)


class FakeGpsReceiver:
    def __init__(self, snapshot):
        self.snapshot = snapshot

    def get_snapshot(self):
        return self.snapshot


class GpsStreamingAndNavigationContractTests(unittest.TestCase):
    def test_missing_altitude_dict_does_not_invent_zero_elevation(self):
        for point, expected in (({"lat": 47, "lon": 8}, False),
                                ({"lat": 47, "lon": 8, "ele": None}, False),
                                ({"lat": 47, "lon": 8, "has_altitude": True}, False),
                                ({"lat": 47, "lon": 8, "alt_m": 0}, True)):
            sample = comm.point_dict_to_gps_sample(point, source="GPX", seq=1, timestamp_sec=1)
            self.assertEqual(sample.altitude_available, expected)

    def test_validate_gps_sample_rejects_invalid_values_without_raising(self):
        invalid_samples = (
            object(),
            valid_gps_sample(valid=False),
            valid_gps_sample(source="OTHER"),
            valid_gps_sample(seq=-1),
            valid_gps_sample(seq=True),
            valid_gps_sample(seq="1"),
            valid_gps_sample(timestamp_sec=-0.1),
            valid_gps_sample(timestamp_sec=math.nan),
            valid_gps_sample(lat=math.inf),
            valid_gps_sample(lat=90.1),
            valid_gps_sample(lat=-90.1),
            valid_gps_sample(lon=math.nan),
            valid_gps_sample(lon=180.1),
            valid_gps_sample(lon=-180.1),
            valid_gps_sample(speed_mps=-0.1),
            valid_gps_sample(speed_mps=math.inf),
            valid_gps_sample(alt_m=math.nan),
            valid_gps_sample(bearing_deg=-math.inf),
        )
        for sample in invalid_samples:
            with self.subTest(sample=sample):
                result = comm.validate_gps_sample(sample)
                self.assertFalse(result.accepted)
                self.assertIsNone(result.sample)
                self.assertTrue(result.reason)

        valid = comm.validate_gps_sample(valid_gps_sample())
        self.assertTrue(valid.accepted)
        self.assertEqual(valid.sample.bearing_deg, 10.0)

    def test_invalid_stream_samples_count_as_rejected_without_clearing_gps_loss(self):
        receiver = FakeGpsReceiver({
            "point": {"lat": 91.0, "lon": 8.0},
            "seq": 1,
        })
        bridge = comm.UdpGpsBridge(receiver)
        self.assertEqual(bridge.poll_samples(sim_time_s=3.0), [])
        self.assertEqual(bridge.rejected_samples, 1)
        self.assertEqual(bridge.packets_forwarded, 0)
        receiver.snapshot = {
            "point": {"lat": 47.0, "lon": 8.0},
            "seq": 2,
        }
        accepted = bridge.poll_samples(sim_time_s=4.0)
        self.assertEqual([sample.seq for sample in accepted], [2])
        self.assertEqual(bridge.packets_forwarded, 1)

        last_solution = comm.NavSolution(
            lat=47.0,
            lon=8.0,
            speed_kmh=0.0,
            heading_deg=0.0,
            gps_status=comm.NavGpsStatus.IMU,
            gps_lost_sec=12.5,
        )
        solution_guard = comm.NavSolutionGuard(last_solution)
        tick_result = comm.validate_nav_tick_input(
            comm.NavTickInput(
                dt_sec=1.0,
                sim_time_sec=4.0,
                gps_samples=(valid_gps_sample(valid=False),),
            )
        )
        self.assertTrue(tick_result.valid)
        self.assertEqual(tick_result.rejected_samples, 1)
        self.assertEqual(tick_result.tick_input.gps_samples, ())
        self.assertEqual(solution_guard.last_valid.gps_lost_sec, 12.5)

    def test_gpx_stream_advances_by_tick_and_obeys_loop(self):
        points = [
            {"lat": 47.0, "lon": 8.0},
            {"lat": 47.1, "lon": 8.1},
            {"lat": 47.2, "lon": 8.2},
        ]
        bridge = comm.GpxStreamBridge(points, tick_seconds=0.5, loop=True)
        bridge.start(reset=True)

        for dt in (0.0, -0.5, math.nan, math.inf):
            with self.subTest(dt=dt):
                self.assertEqual(bridge.poll_samples(dt, sim_time_sec=1.0), [])
                self.assertEqual(bridge.current_index, 0)

        first = bridge.poll_samples(0.25, sim_time_sec=1.25)
        self.assertEqual([(sample.seq, sample.lat) for sample in first], [(1, 47.0)])
        self.assertEqual(bridge.current_index, 0)

        second = bridge.poll_samples(0.25, sim_time_sec=1.5)
        self.assertEqual([(sample.seq, sample.lat) for sample in second], [(2, 47.1)])
        third = bridge.poll_samples(0.5, sim_time_sec=2.0)
        self.assertEqual([(sample.seq, sample.lat) for sample in third], [(3, 47.2)])
        wrapped = bridge.poll_samples(0.5, sim_time_sec=2.5)
        self.assertEqual([(sample.seq, sample.lat) for sample in wrapped], [(4, 47.0)])
        self.assertEqual(bridge.current_index, 0)

        non_looping = comm.GpxStreamBridge(points[:2], tick_seconds=0.5, loop=False)
        non_looping.start(reset=True)
        emitted = non_looping.poll_samples(0.1, sim_time_sec=0.1)
        self.assertEqual([sample.seq for sample in emitted], [1])
        emitted = non_looping.poll_samples(0.5, sim_time_sec=0.6)
        self.assertEqual([sample.seq for sample in emitted], [2])
        self.assertEqual(non_looping.current_index, 1)
        self.assertEqual(non_looping.poll_samples(0.5, sim_time_sec=1.1), [])
        self.assertFalse(non_looping.active)

    def test_default_gpx_stream_is_two_hz_and_test_zoom_mapping_is_bounded(self):
        bridge = comm.GpxStreamBridge([{"lat": 47.0, "lon": 8.0}])
        self.assertEqual(bridge.tick_seconds, 0.5)
        self.assertEqual(
            [comm.zoom_level_from_test_index(index) for index in range(6)],
            list(range(comm.ZOOM_MIN_LEVEL, comm.ZOOM_MAX_LEVEL + 1)),
        )
        for invalid in (-1, 6, True, 2.0):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                comm.zoom_level_from_test_index(invalid)

    def test_invalid_gpx_point_increments_its_rejection_counter(self):
        bridge = comm.GpxStreamBridge(
            [{"lat": math.nan, "lon": 8.0}],
            tick_seconds=1.0,
        )
        bridge.start(reset=True)
        self.assertEqual(bridge.poll_samples(0.25, sim_time_sec=0.25), [])
        self.assertEqual(bridge.rejected_samples, 1)
        self.assertEqual(bridge.current_index, 0)

    def test_gps_stream_mux_places_normalized_monotonic_samples_in_ticks(self):
        gpx = comm.GpxStreamBridge(
            [
                {"lat": 47.0, "lon": 8.0},
                {"lat": 47.1, "lon": 8.1},
            ],
            tick_seconds=0.5,
        )
        gpx.start(reset=True)
        mux = comm.GpsStreamMux(gpx_bridge=gpx)

        gpx_ticks = [
            mux.build_tick_input(dt_sec=0.25, sim_time_sec=1.0),
            mux.build_tick_input(dt_sec=0.25, sim_time_sec=1.25),
        ]
        gpx_samples = [tick.gps_samples[0] for tick in gpx_ticks]
        self.assertEqual([sample.source for sample in gpx_samples], ["GPX", "GPX"])
        self.assertEqual([sample.seq for sample in gpx_samples], [1, 2])
        self.assertTrue(all(isinstance(sample, comm.GpsSample) for sample in gpx_samples))

        receiver = FakeGpsReceiver({
            "point": {"lat": 47.0, "lon": 8.0},
            "seq": 10,
        })
        udp = comm.UdpGpsBridge(receiver)
        live_mux = comm.GpsStreamMux(udp_bridge=udp)
        live_mux.set_live_gps(True)

        first_tick = live_mux.build_tick_input(dt_sec=0.1, sim_time_sec=2.0)
        receiver.snapshot = {
            "point": {"lat": 47.1, "lon": 8.1},
            "seq": 11,
        }
        second_tick = live_mux.build_tick_input(dt_sec=0.1, sim_time_sec=2.1)
        udp_samples = [first_tick.gps_samples[0], second_tick.gps_samples[0]]
        self.assertEqual([sample.source for sample in udp_samples], ["UDP", "UDP"])
        self.assertEqual([sample.seq for sample in udp_samples], [10, 11])
        self.assertTrue(all(isinstance(sample, comm.GpsSample) for sample in udp_samples))
        self.assertEqual(
            [sample.timestamp_sec for sample in udp_samples],
            [2.0, 2.1],
        )

    def test_live_udp_mux_receives_wifi_nmea_as_gps_sample(self):
        from amoled_Pysim.track_gps_udp import format_rmc

        mux, bridge = comm.create_live_gps_stream_mux("127.0.0.1", 0)
        receiver = bridge.udp_receiver
        try:
            port = receiver._sock.getsockname()[1]
            sample = comm.GpsSample(
                source="GPX", seq=1, timestamp_sec=0.0,
                lat=47.1234, lon=8.5678, speed_mps=1.5, bearing_deg=124.0,
            )
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(format_rmc(sample), ("127.0.0.1", port))
            tick = None
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline and tick is None:
                candidate = mux.build_tick_input(dt_sec=0.5, sim_time_sec=1.0)
                if candidate.gps_samples:
                    tick = candidate
                else:
                    time.sleep(0.01)
            self.assertIsNotNone(tick)
            received = tick.gps_samples[0]
            self.assertIsInstance(received, comm.GpsSample)
            self.assertEqual(received.source, "UDP")
            self.assertAlmostEqual(received.lat, sample.lat, places=5)
            self.assertAlmostEqual(received.lon, sample.lon, places=5)
        finally:
            bridge.stop()

    def test_nav_tick_validation_rejects_bad_time_and_nonfinite_fields(self):
        invalid_ticks = (
            comm.NavTickInput(dt_sec=0.0, sim_time_sec=0.0),
            comm.NavTickInput(dt_sec=-0.1, sim_time_sec=0.0),
            comm.NavTickInput(dt_sec=math.nan, sim_time_sec=0.0),
            comm.NavTickInput(dt_sec=math.inf, sim_time_sec=0.0),
            comm.NavTickInput(dt_sec=1.0, sim_time_sec=math.nan),
            comm.NavTickInput(dt_sec=1.0, sim_time_sec=math.inf),
            comm.NavTickInput(dt_sec=1.0, sim_time_sec=0.0, pan_offset_px=(math.nan, 0.0)),
            comm.NavTickInput(dt_sec=1.0, sim_time_sec=0.0, pan_offset_px=(0.0, -math.inf)),
            comm.NavTickInput(dt_sec=1.0, sim_time_sec=0.0, viewport_width=0),
        )
        for tick in invalid_ticks:
            with self.subTest(tick=tick):
                result = comm.validate_nav_tick_input(tick)
                self.assertFalse(result.valid)
                self.assertIsNone(result.tick_input)

        filtered = comm.validate_nav_tick_input(
            comm.NavTickInput(
                dt_sec=0.5,
                sim_time_sec=1.0,
                gps_samples=(
                    valid_gps_sample(seq=1),
                    valid_gps_sample(seq=2, lon=math.inf),
                ),
            )
        )
        self.assertTrue(filtered.valid)
        self.assertEqual(filtered.rejected_samples, 1)
        self.assertEqual([sample.seq for sample in filtered.tick_input.gps_samples], [1])

    def test_solution_guard_and_snapshot_builder_fall_back_on_invalid_outputs(self):
        good_solution = comm.NavSolution(
            lat=47.0,
            lon=8.0,
            speed_kmh=12.0,
            heading_deg=361.0,
            gps_status=comm.NavGpsStatus.GPS,
            gps_lost_sec=0.0,
        )
        guard = comm.NavSolutionGuard(good_solution)
        accepted = guard.last_valid
        self.assertEqual(accepted.heading_deg, 1.0)

        fallback_snapshot = comm.build_render_snapshot(
            accepted,
            state="NAV_RECORDING",
            batt_pct=75,
        )
        invalid_solutions = (
            comm.NavSolution(
                lat=47.0,
                lon=8.0,
                speed_kmh=math.nan,
                heading_deg=0.0,
            ),
            comm.NavSolution(
                lat=math.inf,
                lon=8.0,
                speed_kmh=0.0,
                heading_deg=0.0,
            ),
            comm.NavSolution(
                lat=47.0,
                lon=8.0,
                speed_kmh=0.0,
                heading_deg=0.0,
                gps_status="INVALID",
            ),
        )
        for invalid in invalid_solutions:
            with self.subTest(invalid=invalid):
                safe_solution = guard.accept_or_fallback(invalid)
                self.assertEqual(safe_solution, accepted)
                self.assertEqual(
                    comm.build_render_snapshot(
                        invalid,
                        fallback_snapshot=fallback_snapshot,
                    ),
                    fallback_snapshot,
                )
        self.assertEqual(guard.fault_count, len(invalid_solutions))
        self.assertEqual(guard.last_valid, accepted)

        safe_snapshot = comm.build_render_snapshot(
            guard.accept_or_fallback(invalid_solutions[0]),
            batt_pct=math.nan,
        )
        self.assertTrue(math.isfinite(safe_snapshot.speed_kmh))
        self.assertEqual(safe_snapshot.lat, accepted.lat)
        self.assertEqual(safe_snapshot.batt_pct, 0)

    def test_capture_solution_snapshot_valid_solution_and_orientation(self):
        candidate = comm.NavSolution(
            lat=47.25,
            lon=8.25,
            speed_kmh=18.0,
            heading_deg=361.0,
            distance_km=2.5,
        )
        snapshot = comm.capture_solution_snapshot(
            candidate,
            state="NAV_RECORDING",
            batt_pct=81,
            map_orientation=comm.MapOrientation.NORTH_UP,
        )

        self.assertEqual(snapshot.lat, 47.25)
        self.assertEqual(snapshot.lon, 8.25)
        self.assertAlmostEqual(snapshot.heading_deg, 1.0)
        self.assertEqual(snapshot.map_orientation, comm.MapOrientation.NORTH_UP.value)
        self.assertEqual(snapshot.state, "NAV_RECORDING")
        self.assertEqual(snapshot.batt_pct, 81)

    def test_capture_solution_snapshot_invalid_solution_falls_back_and_faults(self):
        accepted = comm.NavSolution(
            lat=47.0,
            lon=8.0,
            speed_kmh=12.0,
            heading_deg=90.0,
            gps_status=comm.NavGpsStatus.GPS,
        )
        guard = comm.NavSolutionGuard(accepted)
        fallback_snapshot = comm.build_render_snapshot(
            accepted,
            state="NAV_RECORDING",
            batt_pct=70,
        )
        invalid = comm.NavSolution(
            lat=47.0,
            lon=8.0,
            speed_kmh=math.nan,
            heading_deg=0.0,
        )

        snapshot = comm.capture_solution_snapshot(
            invalid,
            guard=guard,
            fallback_snapshot=fallback_snapshot,
            map_orientation=comm.MapOrientation.NORTH_UP,
        )

        self.assertEqual(snapshot.heading_deg, accepted.heading_deg)
        self.assertEqual(snapshot.map_orientation, comm.MapOrientation.NORTH_UP.value)
        self.assertEqual(snapshot.lat, accepted.lat)
        self.assertEqual(guard.fault_count, 1)
        self.assertEqual(guard.last_valid, accepted)

    def test_capture_solution_snapshot_none_candidate_uses_fallback_or_default(self):
        guard = comm.NavSolutionGuard()
        fallback_snapshot = comm.RenderSnapshot(
            state="NAV_PAUSED",
            batt_pct=55,
            map_orientation=comm.MapOrientation.NORTH_UP.value,
        )

        snapshot = comm.capture_solution_snapshot(
            None,
            guard=guard,
            fallback_snapshot=fallback_snapshot,
            map_orientation=comm.MapOrientation.NORTH_UP,
        )
        self.assertEqual(snapshot, fallback_snapshot)
        self.assertEqual(guard.fault_count, 1)

        default_snapshot = comm.capture_solution_snapshot(None)
        self.assertEqual(default_snapshot.gps_status, comm.NavGpsStatus.NAV_FAIL)


if __name__ == "__main__":
    unittest.main()
