"""Headless end-to-end smoke tests for the deterministic route scheduler."""

import builtins
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from PIL import Image

from amoled_Pysim import nav_core
from display import IMOLED_disp
from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.comm_and_io import (
    MapOrientation,
    NavGpsStatus,
    OverlayType,
    RenderSnapshot,
    ZOOM_MAX_LEVEL,
    ZOOM_MIN_LEVEL,
)
from amoled_Pysim.step_schedular import StepScheduler, run_e2e_route
from amoled_Pysim.state_machine import (
    NavSubState,
    NavigationStateMachine,
    SystemState,
)
from amoled_Pysim.ui_controls import (
    zoom_level_from_slider_y,
    zoom_level_to_slider_y,
)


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
    def test_recording_states_render_in_their_non_overlapping_top_bar_bounds(self):
        scheduler = StepScheduler()
        idle = scheduler.run_step()
        self.assertEqual(idle.snapshot.rec_state, NavSubState.IDLE_NAV.value)

        recording = scheduler.run_step(cycle_recording=True)
        self.assertEqual(recording.snapshot.rec_state, NavSubState.RECORDING.value)

        paused = scheduler.run_step(cycle_recording=True)
        self.assertEqual(paused.snapshot.rec_state, NavSubState.PAUSED.value)

        stopped = scheduler.run_step(cycle_recording=True)
        self.assertEqual(stopped.snapshot.rec_state, NavSubState.IDLE_NAV.value)

        badge_x0, badge_y0, badge_x1, badge_y1 = IMOLED_disp.REC_STATUS_BOUNDS
        orientation_x0, _, orientation_x1, _ = IMOLED_disp.ORIENTATION_CONTROL_BOUNDS
        self.assertGreater(badge_x0, orientation_x1)
        self.assertGreater(badge_x0, 48)
        self.assertGreater(badge_x0, 112)
        self.assertGreater(badge_x0, 190)
        self.assertGreater(badge_x0, 236)
        self.assertLess(badge_x1, IMOLED_disp.SCREEN_W - 48)
        self.assertGreaterEqual(badge_y0, 0)
        self.assertLess(badge_y1, IMOLED_disp.TOP_BAR_END_Y)
        self.assertGreater(badge_x0, orientation_x0)

        base_map = Image.new("RGB", (IMOLED_disp.SCREEN_W, IMOLED_disp.SCREEN_H))
        cases = (
            (idle.snapshot.rec_state, (0, 0, 0), False),
            (recording.snapshot.rec_state, (239, 68, 68), True),
            (paused.snapshot.rec_state, (234, 179, 8), True),
            (stopped.snapshot.rec_state, (0, 0, 0), False),
            ("REC", (239, 68, 68), True),
            ("PAUSE", (234, 179, 8), True),
            ("IDLE", (0, 0, 0), False),
        )
        for rec_state, expected_color, visible in cases:
            with self.subTest(rec_state=rec_state):
                image = IMOLED_disp.render_amoled_hud(base_map, rec_state=rec_state)
                edge_point = ((badge_x0 + badge_x1) // 2, badge_y0)
                self.assertEqual(image.getpixel(edge_point), expected_color)
                if visible:
                    self.assertEqual(
                        image.getpixel((badge_x0 + 4, (badge_y0 + badge_y1) // 2)),
                        (18, 18, 20),
                    )
                    label_pixels = sum(
                        image.getpixel((x, y)) == expected_color
                        for x in range(badge_x0 + 4, badge_x1 - 3)
                        for y in range(badge_y0 + 4, badge_y1 - 3)
                    )
                    self.assertGreater(label_pixels, 0)

    def test_zoom_controls_update_snapshot_and_zoom_overlay_expires_after_inactivity(self):
        scheduler = StepScheduler(zoom_level=14)
        scheduler.run_step()
        scheduler.ui_controls.open_zoom_overlay()
        scheduler.ui_controls.step_zoom(1)
        zoomed = scheduler.run_step()
        self.assertEqual(zoomed.snapshot.zoom, 15)
        self.assertEqual(zoomed.snapshot.active_overlay, OverlayType.ZOOM)
        self.assertEqual(zoomed.frame.active_tiles, zoomed.solution.active_tiles)
        self.assertEqual(
            {tile[0] for tile in zoomed.solution.active_tiles},
            {nav_core.zoom_level_to_idx(15)},
        )

        slider_top = zoom_level_to_slider_y(ZOOM_MAX_LEVEL)
        self.assertEqual(
            zoom_level_from_slider_y(slider_top),
            ZOOM_MAX_LEVEL,
        )
        for level in range(ZOOM_MIN_LEVEL, ZOOM_MAX_LEVEL + 1):
            self.assertEqual(zoom_level_from_slider_y(zoom_level_to_slider_y(level)), level)
        scheduler.ui_controls.set_zoom_from_slider(slider_top)
        max_zoom = scheduler.run_step()
        self.assertEqual(max_zoom.snapshot.zoom, ZOOM_MAX_LEVEL)
        self.assertEqual(max_zoom.snapshot.active_overlay, OverlayType.ZOOM)

        scheduler.ui_controls.open_zoom_overlay()
        opened = scheduler.run_step(dt_sec=1.0)
        still_open = scheduler.run_step(dt_sec=1.9)
        expired = scheduler.run_step(dt_sec=0.1)
        self.assertEqual(opened.snapshot.active_overlay, OverlayType.ZOOM)
        self.assertEqual(still_open.snapshot.active_overlay, OverlayType.ZOOM)
        self.assertEqual(expired.snapshot.active_overlay, OverlayType.NONE)

    def test_zoom_overlay_renders_from_snapshot(self):
        scheduler = StepScheduler()
        scheduler.run_step()
        scheduler.ui_controls.open_zoom_overlay()
        result = scheduler.run_step()
        base_map = Image.new("RGB", (IMOLED_disp.SCREEN_W, IMOLED_disp.SCREEN_H))

        def draw_hud(frame):
            surface = Mock()
            surface.get_size.return_value = base_map.size
            pygame_module = SimpleNamespace(
                image=SimpleNamespace(
                    tostring=Mock(return_value=base_map.tobytes()),
                    fromstring=Mock(
                        side_effect=lambda pixels, size, mode: Image.frombytes(
                            mode,
                            size,
                            pixels,
                        )
                    ),
                )
            )
            DisplayRenderer._draw_amoled_hud(pygame_module, surface, frame)
            return surface.blit.call_args.args[0]

        overlay = draw_hud(result.frame)
        hidden = draw_hud(DisplayRenderer().render(RenderSnapshot()))
        self.assertNotEqual(overlay.getpixel((355, 200)), (0, 0, 0))
        self.assertEqual(hidden.getpixel((355, 200)), (0, 0, 0))

    def test_brightness_overlay_flows_through_snapshot_and_renders_within_bounds(self):
        scheduler = StepScheduler()
        scheduler.run_step()
        scheduler.ui_controls.open_brightness_overlay()
        scheduler.step_active_overlay(-1)
        result = scheduler.run_step()
        self.assertEqual(result.snapshot.brightness_pct, 80)
        self.assertEqual(result.snapshot.active_overlay, OverlayType.BRIGHTNESS)

        base_map = Image.new("RGB", (IMOLED_disp.SCREEN_W, IMOLED_disp.SCREEN_H))
        surface = Mock()
        surface.get_size.return_value = base_map.size
        pygame_module = SimpleNamespace(
            image=SimpleNamespace(
                tostring=Mock(return_value=base_map.tobytes()),
                fromstring=Mock(
                    side_effect=lambda pixels, size, mode: Image.frombytes(
                        mode,
                        size,
                        pixels,
                    )
                ),
            )
        )
        DisplayRenderer._draw_amoled_hud(pygame_module, surface, result.frame)
        overlay = surface.blit.call_args.args[0]
        hidden_frame = DisplayRenderer().render(RenderSnapshot())
        hidden_surface = Mock()
        hidden_surface.get_size.return_value = base_map.size
        hidden_pygame = SimpleNamespace(
            image=SimpleNamespace(
                tostring=Mock(return_value=base_map.tobytes()),
                fromstring=Mock(
                    side_effect=lambda pixels, size, mode: Image.frombytes(
                        mode,
                        size,
                        pixels,
                    )
                ),
            )
        )
        DisplayRenderer._draw_amoled_hud(hidden_pygame, hidden_surface, hidden_frame)
        hidden = hidden_surface.blit.call_args.args[0]

        self.assertNotEqual(overlay.getpixel((10, 200)), (0, 0, 0))
        self.assertEqual(overlay.getpixel((57, 200)), (0, 0, 0))
        self.assertEqual(hidden.getpixel((10, 200)), (0, 0, 0))

    def test_power_mode_brightness_is_propagated_to_render_snapshot(self):
        state_machine = NavigationStateMachine()
        self.assertTrue(state_machine.set_brightness_pct(80))
        state_machine.update_battery_logic(
            battery_pct=15.0,
            battery_voltage_v=4.2,
            charger_connected=False,
        )
        scheduler = StepScheduler(state_machine=state_machine)
        low_power = scheduler.run_step()
        self.assertEqual(low_power.snapshot.brightness_pct, 20)
        self.assertEqual(scheduler.ui_controls.brightness_pct, 80)

        state_machine.update_battery_logic(
            battery_pct=10.0,
            battery_voltage_v=2.1,
            charger_connected=False,
        )
        safe_mode = scheduler.run_step()
        self.assertEqual(safe_mode.snapshot.brightness_pct, 5)

        state_machine.update_battery_logic(
            battery_pct=40.0,
            battery_voltage_v=12.0,
            charger_connected=True,
        )
        recovered = scheduler.run_step()
        self.assertEqual(recovered.snapshot.brightness_pct, 80)

    def test_snapshot_brightness_proportionally_dims_the_rendered_screen(self):
        base_map = Image.new(
            "RGB",
            (IMOLED_disp.SCREEN_W, IMOLED_disp.SCREEN_H),
            (200, 100, 50),
        )

        def draw_at_brightness(brightness_pct):
            snapshot = RenderSnapshot(brightness_pct=brightness_pct)
            frame = DisplayRenderer().render(snapshot)
            surface = Mock()
            surface.get_size.return_value = base_map.size
            pygame_module = SimpleNamespace(
                image=SimpleNamespace(
                    tostring=Mock(return_value=base_map.tobytes()),
                    fromstring=Mock(
                        side_effect=lambda pixels, size, mode: Image.frombytes(
                            mode,
                            size,
                            pixels,
                        )
                    ),
                )
            )
            DisplayRenderer._draw_amoled_hud(pygame_module, surface, frame)
            return snapshot, surface.blit.call_args.args[0]

        full_brightness_snapshot, full_brightness = draw_at_brightness(100)
        half_brightness_snapshot, half_brightness = draw_at_brightness(50)
        _, no_brightness = draw_at_brightness(0)

        self.assertEqual(full_brightness.getpixel((300, 200)), (200, 100, 50))
        self.assertEqual(half_brightness.getpixel((300, 200)), (100, 50, 25))
        self.assertEqual(no_brightness.getpixel((300, 200)), (0, 0, 0))
        self.assertEqual(full_brightness_snapshot.brightness_pct, 100)
        self.assertEqual(half_brightness_snapshot.brightness_pct, 50)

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
