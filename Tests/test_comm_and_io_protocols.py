"""Deterministic protocol tests for comm_and_io without UI or hardware dependencies."""

import sys
import unittest
from dataclasses import FrozenInstanceError, fields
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
        comm.UiEventType.BTN_BOTTOM_LONG: {"timestamp_ms": 10, "hold_ms": 1000},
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
    }
    return payloads[event_type]


def make_event(event_type, payload=None):
    return comm.UiEvent(
        event_type=event_type,
        timestamp_ms=123,
        payload=valid_payload(event_type) if payload is None else payload,
    )


class MessageAndSnapshotProtocolTests(unittest.TestCase):
    def test_all_fourteen_event_types_have_schema_definitions(self):
        self.assertEqual(len(comm.UiEventType), 14)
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
        self.assertEqual(comm.DEFAULT_OVERLAY_TIMEOUT_MS, 3000)
        self.assertEqual(comm.DEFAULT_OVERLAY_STEP, 1)

    def test_render_snapshot_defaults_and_frozen_fields(self):
        snapshot = comm.RenderSnapshot()
        self.assertEqual(snapshot.state, "IDLE_NAV")
        self.assertEqual(snapshot.gps_status, "GREEN_FIX")
        self.assertEqual(snapshot.map_orientation, comm.MapOrientation.HEAD_UP.value)
        self.assertEqual(snapshot.active_overlay, comm.OverlayType.NONE)

        for item in fields(snapshot):
            with self.subTest(field=item.name):
                with self.assertRaises((FrozenInstanceError, AttributeError)):
                    setattr(snapshot, item.name, getattr(snapshot, item.name))


class GuardAndRouterProtocolTests(unittest.TestCase):
    def test_every_event_routes_deterministically_with_a_valid_payload(self):
        for event_type in comm.UiEventType:
            with self.subTest(event_type=event_type):
                state = "IDLE_NAV"
                if event_type == comm.UiEventType.MAP_PAN_DELTA:
                    state = "NAV_RECORDING"
                guarded = comm.guard_ui_event(make_event(event_type), current_state=state)
                routed = comm.route_ui_event(make_event(event_type), current_state=state)
                self.assertEqual(guarded.status, comm.GuardStatus.OK)
                self.assertEqual(routed.status, comm.RouteStatus.ROUTED)
                self.assertTrue(routed.routed)
                self.assertIsNotNone(routed.command_type)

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
        for event_type in (comm.UiEventType.BTN_TOP_LONG, comm.UiEventType.BTN_BOTTOM_LONG):
            for hold_ms, expected in (
                (comm.LONG_PRESS_MIN_MS - 1, comm.RouteStatus.IGNORED),
                (comm.LONG_PRESS_MIN_MS, comm.RouteStatus.ROUTED),
                (comm.LONG_PRESS_MIN_MS + 1, comm.RouteStatus.ROUTED),
            ):
                with self.subTest(event_type=event_type, hold_ms=hold_ms):
                    payload = {"timestamp_ms": 20, "hold_ms": hold_ms}
                    result = comm.route_ui_event(make_event(event_type, payload))
                    self.assertEqual(result.status, expected)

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
        for state in ("IDLE_NAV", "NAV_RECORDING", "MAIN_MENU", "LOW_POWER"):
            with self.subTest(state=state):
                result = comm.route_ui_event(
                    make_event(comm.UiEventType.MAP_PAN_DELTA),
                    current_state=state,
                )
                expected = (
                    comm.RouteStatus.ROUTED
                    if state in ("IDLE_NAV", "NAV_RECORDING")
                    else comm.RouteStatus.IGNORED
                )
                self.assertEqual(result.status, expected)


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


if __name__ == "__main__":
    unittest.main()
