"""Headless end-to-end smoke tests for the deterministic route scheduler."""

import builtins
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from display import IMOLED_disp
from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.comm_and_io import MapOrientation, NavGpsStatus, RenderSnapshot
from amoled_Pysim.step_schedular import StepScheduler, run_e2e_route
from amoled_Pysim.state_machine import SystemState


_TWO_POINT_GPX = """<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <trk><name>Test route</name><trkseg>
    <trkpt lat="47.0000" lon="8.0000"><ele>400</ele><time>2024-01-01T00:00:00Z</time></trkpt>
    <trkpt lat="47.0005" lon="8.0005"><ele>405</ele><time>2024-01-01T00:00:10Z</time></trkpt>
    <trkpt lat="47.0010" lon="8.0010"><ele>410</ele><time>2024-01-01T00:00:20Z</time></trkpt>
  </trkseg></trk>
</gpx>
"""


class StepSchedulerEndToEndTests(unittest.TestCase):
    def test_loads_route_and_transitions_power_on_into_navigation(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            route_path = Path(temp_dir) / "route.gpx"
            route_path.write_text(_TWO_POINT_GPX, encoding="utf-8")

            results = run_e2e_route(route_path, steps=2, dt_sec=1.0)

        self.assertEqual(len(results), 2)
        self.assertEqual(results[0].system_state, SystemState.NAV_RECORDING)
        self.assertEqual(results[0].route_index, 0)
        self.assertEqual(results[1].route_index, 1)
        self.assertAlmostEqual(results[0].snapshot.lat, 47.0)
        self.assertAlmostEqual(results[1].snapshot.lat, 47.0005)
        self.assertEqual(results[0].snapshot.gps_status, NavGpsStatus.GPS)

    def test_orientation_control_updates_next_snapshot_and_frame(self):
        renderer = DisplayRenderer()
        scheduler = StepScheduler(renderer=renderer)
        head_up = scheduler.run_step()
        self.assertEqual(head_up.snapshot.map_orientation, MapOrientation.HEAD_UP.value)
        self.assertEqual(head_up.frame.hud.orientation_label, "HU ^")

        control = head_up.frame.orientation_control
        clicked = renderer.handle_click(
            (control.x + control.width // 2, control.y + control.height // 2)
        )
        self.assertEqual(scheduler.map_orientation, MapOrientation.NORTH_UP)
        north_up = scheduler.run_step()

        self.assertTrue(clicked)
        self.assertEqual(north_up.snapshot.map_orientation, MapOrientation.NORTH_UP.value)
        self.assertEqual(north_up.frame.hud.orientation_label, "NU N")
        self.assertNotEqual(head_up.frame.route_points, north_up.frame.route_points)

        scheduler.run_step(toggle_orientation=True)
        self.assertEqual(scheduler.map_orientation, MapOrientation.HEAD_UP)

    def test_headless_display_frame_contains_map_route_rider_and_hud(self):
        scheduler = StepScheduler()
        result = scheduler.run_step()
        frame = result.frame

        self.assertEqual((frame.width, frame.height), (368, 448))
        self.assertEqual(frame.snapshot, result.snapshot)
        self.assertEqual(len(frame.route_points), len(scheduler.route_points))
        self.assertEqual(frame.rider_position, (184.0, 224.0))
        self.assertTrue(frame.hud.gps_status)
        self.assertTrue(frame.hud.battery_status.endswith("%"))
        self.assertTrue(frame.active_tiles)

    def test_orientation_hitbox_matches_rendered_amoled_control(self):
        on_toggle = Mock()
        renderer = DisplayRenderer(on_orientation_toggle=on_toggle)
        frame = renderer.render(RenderSnapshot())
        control = frame.orientation_control

        control_x0, control_y0, control_x1, control_y1 = (
            IMOLED_disp.ORIENTATION_CONTROL_BOUNDS
        )
        self.assertEqual(
            (control.x, control.y, control.width, control.height),
            (control_x0, control_y0, control_x1 - control_x0 + 1, control_y1 - control_y0 + 1),
        )
        self.assertTrue(renderer.handle_click((control.x, control.y)))
        on_toggle.assert_called_once_with()
        self.assertFalse(renderer.handle_click((control.x + control.width, control.y)))

    def test_hardware_mode_delivers_headless_frame_to_sink(self):
        sink = Mock()
        renderer = DisplayRenderer(mode="hardware", hardware_sink=sink)
        original_import = builtins.__import__

        def import_without_pygame(name, *args, **kwargs):
            if name == "pygame":
                raise AssertionError("frame construction must not import pygame")
            return original_import(name, *args, **kwargs)

        with patch("builtins.__import__", side_effect=import_without_pygame):
            frame = renderer.render(RenderSnapshot())

        sink.assert_called_once_with(frame)
        self.assertEqual(frame.hud.orientation_label, "HU ^")


if __name__ == "__main__":
    unittest.main()
