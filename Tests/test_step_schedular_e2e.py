"""Headless end-to-end smoke tests for the deterministic route scheduler."""

import builtins
import tempfile
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from PIL import Image

from amoled_Pysim import nav_core
from display import IMOLED_disp
from amoled_Pysim.Render_display import DisplayRenderer
from amoled_Pysim.comm_and_io import (
    MainMenuCard,
    MapOrientation,
    NavGpsStatus,
    OverlayType,
    RenderSnapshot,
    SettingKey,
    UiEventType,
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
    UiControlAction,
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


def navigation_scheduler(**kwargs):
    machine = NavigationStateMachine()
    machine.transition_to(SystemState.MAIN_MENU)
    machine.transition_to(SystemState.NAV_RECORDING)
    return StepScheduler(state_machine=machine, **kwargs)


class StepSchedulerEndToEndTests(unittest.TestCase):
    def test_removed_overlay_hotspots_and_swipe_round_trip(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        for timestamp, position in ((10, (20, 20)), (30, (340, 20))):
            scheduler.handle_ui_pointer_down(position, timestamp)
            scheduler.handle_ui_pointer_up(timestamp + 10)
            self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.NONE)
        scheduler.handle_ui_event(UiEventType.SET_MAP_PAN, {
            "pan_offset_px": (20.0, -10.0), "pan_active": True,
        })
        scheduler.handle_ui_pointer_down((180, 120), 100)
        scheduler.handle_ui_pointer_move((183, 135))
        scheduler.handle_ui_pointer_move((188, 180))
        self.assertTrue(scheduler.handle_ui_pointer_up(700))
        self.assertEqual(scheduler.page, "STATS")
        self.assertEqual(scheduler.state_machine.pan_offset_px, [20.0, -10.0])
        self.assertTrue(scheduler.state_machine.pan_active)
        scheduler.handle_ui_pointer_down((180, 220), 800)
        scheduler.handle_ui_pointer_move((185, 160))
        self.assertTrue(scheduler.handle_ui_pointer_up(1400))
        self.assertEqual(scheduler.page, "MAP")
        scheduler.handle_ui_pointer_down((340, 181), 1500)
        self.assertEqual(scheduler.ui_controls.zoom_level, 15)
        scheduler.handle_ui_pointer_down((340, 227), 1600)
        self.assertEqual(scheduler.ui_controls.zoom_level, 14)
        scheduler.handle_ui_pointer_down((32, 408), 1700)
        self.assertFalse(scheduler.state_machine.pan_active)
        scheduler.handle_ui_pointer_down((321, 408), 1800)
        self.assertTrue(scheduler.handle_ui_pointer_up(1900))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)
        scheduler.handle_ui_pointer_down((180, 220), 2000)
        self.assertTrue(scheduler.handle_ui_pointer_move((210, 220)))
        self.assertTrue(scheduler.state_machine.pan_active)
        scheduler.handle_ui_pointer_up(2100)

    def test_compact_hud_is_translucent_and_reflects_pan_state(self):
        base = Image.new("RGB", (368, 448), (200, 200, 200))
        normal = IMOLED_disp.render_amoled_hud(base, pan_active=False)
        panned = IMOLED_disp.render_amoled_hud(base, pan_active=True)
        x0, y0, x1, y1 = IMOLED_disp.ZOOM_IN_CONTROL_BOUNDS
        self.assertTrue(34 <= x1 - x0 + 1 <= 38)
        self.assertTrue(338 <= (x0 + x1) // 2 <= 342)
        out_x0, out_y0, out_x1, out_y1 = IMOLED_disp.ZOOM_OUT_CONTROL_BOUNDS
        self.assertEqual((out_x1 - out_x0, out_y1 - out_y0), (x1 - x0, y1 - y0))
        self.assertTrue(8 <= out_y0 - y1 - 1 <= 10)
        recenter = IMOLED_disp.RECENTER_CONTROL_BOUNDS
        self.assertTrue(42 <= recenter[2] - recenter[0] + 1 <= 46)
        recording = IMOLED_disp.REC_STATUS_BOUNDS
        self.assertTrue(38 <= recording[2] - recording[0] + 1 <= 44)
        self.assertEqual(recording[2] - recording[0], recording[3] - recording[1])
        self.assertEqual((recenter[1] + recenter[3]) // 2, (recording[1] + recording[3]) // 2)
        top_dot, bottom_dot = IMOLED_disp.PAGE_DOT_BOUNDS
        self.assertTrue(12 <= bottom_dot[1] - top_dot[1] <= 14)
        pixel = normal.getpixel((340, 170))
        self.assertTrue(all(13 < value < 200 for value in pixel))
        self.assertEqual(normal.getpixel((318, 181)), (200, 200, 200))
        self.assertNotEqual(normal.getpixel((32, 408)), panned.getpixel((32, 408)))
        self.assertEqual(normal.crop((0, 0, 180, 36)).tobytes(), base.crop((0, 0, 180, 36)).tobytes())
        self.assertLess(normal.getpixel((340, 201))[0], 200)
        self.assertNotEqual(normal.getpixel((340, 163)), normal.getpixel((340, 164)))

    def test_map_stats_and_boot_rendering(self):
        base = Image.new("RGB", (368, 448), (30, 40, 50))
        map_image = IMOLED_disp.render_amoled_hud(base, batt_pct=1, charging=True)
        self.assertEqual(map_image.tobytes(), IMOLED_disp.render_amoled_hud(base, batt_pct=99).tobytes())
        self.assertEqual(map_image.getpixel((180, 440)), (30, 40, 50))
        self.assertEqual(map_image.getpixel((350, 20)), (255, 112, 62))
        self.assertEqual(map_image.getpixel((350, 33)), (7, 15, 27))
        with patch.object(IMOLED_disp, "_centered_text", wraps=IMOLED_disp._centered_text) as text:
            stats = IMOLED_disp.render_amoled_hud(
                base, state="STATS", distance_km=12.4, speed_kmh=24.8,
                elevation_m=340, elev_gain_m=415,
            )
        values = [call.args[2] for call in text.call_args_list]
        self.assertTrue({"12.4", "24.8", "340", "+415"}.issubset(values))
        self.assertEqual(stats.getpixel((350, 20)), (7, 15, 27))
        self.assertEqual(stats.getpixel((350, 33)), (255, 112, 62))
        boot = IMOLED_disp.render_amoled_hud(base, state="POWER_ON", boot_progress=0.5)
        self.assertEqual(boot.size, (368, 448))
        self.assertEqual(boot.getpixel((0, 0)), (7, 15, 27))
        self.assertNotEqual(boot.getpixel((100, 328)), boot.getpixel((300, 328)))

    def test_map_controls_and_swipes_preserve_pan(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_ui_pointer_down((340, 181), 10)
        self.assertEqual(scheduler.ui_controls.zoom_level, 15)
        scheduler.handle_ui_pointer_down((340, 227), 20)
        self.assertEqual(scheduler.ui_controls.zoom_level, 14)
        scheduler.handle_ui_event(UiEventType.MAP_PAN_DELTA, {"dx_px": 30, "dy_px": 5})
        original_pan = tuple(scheduler.state_machine.pan_offset_px)
        scheduler.handle_ui_pointer_down((180, 150), 100)
        scheduler.handle_ui_pointer_move((180, 240))
        self.assertTrue(scheduler.handle_ui_pointer_up(200))
        self.assertEqual(scheduler.run_step().snapshot.page, "STATS")
        self.assertEqual(tuple(scheduler.state_machine.pan_offset_px), original_pan)
        scheduler.handle_ui_pointer_down((180, 240), 300)
        scheduler.handle_ui_pointer_move((180, 150))
        self.assertTrue(scheduler.handle_ui_pointer_up(400))
        self.assertEqual(scheduler.page, "MAP")
        scheduler.handle_ui_pointer_down((32, 408), 500)
        self.assertFalse(scheduler.state_machine.pan_active)
        self.assertEqual(scheduler.map_orientation, MapOrientation.HEAD_UP)
        scheduler.handle_ui_pointer_down((32, 408), 600)
        self.assertEqual(scheduler.map_orientation, MapOrientation.NORTH_UP)

    def test_map_can_pan_in_the_former_bottom_bar(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        self.assertEqual(scheduler.handle_ui_pointer_down((180, 420), 100), UiControlAction.MAP_DRAG)
        self.assertTrue(scheduler.handle_ui_pointer_move((200, 420)))
        self.assertTrue(scheduler.state_machine.pan_active)
        self.assertFalse(scheduler.handle_ui_pointer_up(500))

    def test_legacy_settings_hotspot_is_consumed_without_opening_settings(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        with patch.object(scheduler, "toggle_settings", wraps=scheduler.toggle_settings) as toggle:
            self.assertEqual(scheduler.handle_ui_pointer_down((72, 20), 100), UiControlAction.HANDLED)
            self.assertFalse(scheduler.handle_ui_pointer_up(200))
            self.assertTrue(scheduler.handle_display_click((72, 20)))
            self.assertEqual(scheduler.state_machine.state, SystemState.NAV_RECORDING)
            toggle.assert_not_called()
        self.assertTrue(scheduler.toggle_settings())
        self.assertTrue(scheduler.handle_display_click((72, 20)))
        self.assertEqual(scheduler.state_machine.state, SystemState.SETTINGS)

    def test_clock_is_consistent_across_screens_and_safe_for_invalid_values(self):
        base = Image.new("RGB", (368, 448), (210, 210, 210))
        bounds = IMOLED_disp.CLOCK_BOUNDS
        crop = (bounds[0], bounds[1], bounds[2] + 1, bounds[3] + 1)
        for state, page in (("MAIN_MENU", "MAP"), ("NAV_RECORDING", "MAP"),
                            ("NAV_RECORDING", "STATS"), ("SETTINGS", "MAP"), ("POWER_ON", "MAP")):
            with self.subTest(state=state, page=page):
                image = IMOLED_disp.render_amoled_hud(base, state=state, page=page, clock_hhmm="08:42")
                other = IMOLED_disp.render_amoled_hud(base, state=state, page=page, clock_hhmm="08:43")
                self.assertNotEqual(image.crop(crop).tobytes(), other.crop(crop).tobytes())
                if page == "STATS" or state == "NAV_RECORDING":
                    self.assertEqual(image.getpixel((350, 20)),
                                     (7, 15, 27) if page == "STATS" else (255, 112, 62))
        self.assertEqual(IMOLED_disp._clock_label("27:75"), "04:15")
        for invalid in (None, "", "99:xx", "12:３４"):
            self.assertEqual(IMOLED_disp._clock_label(invalid), "--:--")
        self.assertEqual(
            IMOLED_disp.render_amoled_hud(base, clock_hhmm=None).crop(crop).tobytes(),
            IMOLED_disp.render_amoled_hud(base, clock_hhmm="bad").crop(crop).tobytes(),
        )
        surface = Mock()
        surface.get_size.return_value = base.size
        pygame_module = SimpleNamespace(image=SimpleNamespace(
            tostring=Mock(return_value=base.tobytes()), fromstring=Mock()
        ))
        frame = DisplayRenderer().render(RenderSnapshot(clock_hhmm="08:42"))
        with patch.object(IMOLED_disp, "render_amoled_hud", wraps=IMOLED_disp.render_amoled_hud) as render:
            DisplayRenderer._draw_amoled_hud(pygame_module, surface, frame)
        self.assertEqual(render.call_args.kwargs["clock_hhmm"], "08:42")

    def test_clock_uses_utc_track_time_and_advances_deterministically(self):
        start = datetime(2024, 1, 1, 12, 34, 30, tzinfo=timezone(timedelta(hours=2)))
        scheduler = StepScheduler(route_points=(
            {"lat": 47.0, "lon": 8.0, "time": start},
            {"lat": 47.1, "lon": 8.1, "time": start + timedelta(minutes=3)},
        ), boot_duration_sec=1)
        self.assertEqual(scheduler.run_step().snapshot.clock_hhmm, "10:34")
        self.assertEqual(scheduler.run_step(dt_sec=31).snapshot.clock_hhmm, "10:35")
        scheduler.handle_ui_pointer_down((90, 175), 0)
        scheduler.handle_ui_pointer_up(100)
        self.assertEqual(scheduler.run_step().snapshot.clock_hhmm, "10:35")
        self.assertEqual(scheduler.run_step().snapshot.clock_hhmm, "10:37")
        fallback = StepScheduler(route_points=({"lat": 47.0, "lon": 8.0},))
        self.assertEqual(fallback.run_step(sim_time_sec=86399).snapshot.clock_hhmm, "23:59")
        self.assertEqual(fallback.run_step(sim_time_sec=86400).snapshot.clock_hhmm, "00:00")

    def test_record_control_uses_top_button_thresholds(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        pos = (321, 408)
        scheduler.handle_ui_pointer_down(pos, 100)
        self.assertTrue(scheduler.handle_ui_pointer_up(200))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)
        scheduler.handle_ui_pointer_down(pos, 300)
        self.assertTrue(scheduler.handle_ui_pointer_up(400))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.PAUSED)
        scheduler.handle_ui_pointer_down(pos, 500)
        self.assertFalse(scheduler.update_record_control(1499))
        self.assertTrue(scheduler.update_record_control(1500))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertFalse(scheduler.handle_ui_pointer_up(1600))

    def test_slow_drag_remains_a_pan_and_record_drag_cancels(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_ui_pointer_down((180, 150), 100)
        scheduler.handle_ui_pointer_move((180, 240))
        self.assertTrue(scheduler.handle_ui_pointer_up(800))
        self.assertEqual(scheduler.page, "MAP")
        self.assertTrue(scheduler.state_machine.pan_active)
        scheduler.handle_ui_pointer_down((321, 408), 900)
        scheduler.handle_ui_pointer_move((299, 408))
        self.assertFalse(scheduler.handle_ui_pointer_up(1000))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.IDLE_NAV)

    def test_zoom_buttons_are_clamped_without_overlays(self):
        scheduler = navigation_scheduler(zoom_level=ZOOM_MAX_LEVEL)
        scheduler.run_step()
        scheduler.handle_ui_pointer_down((340, 181), 10)
        self.assertEqual(scheduler.ui_controls.zoom_level, ZOOM_MAX_LEVEL)
        scheduler.handle_ui_pointer_down((340, 227), 20)
        self.assertEqual(scheduler.ui_controls.zoom_level, ZOOM_MAX_LEVEL - 1)
        scheduler.handle_ui_pointer_down((340, 181), 30)
        self.assertEqual(scheduler.ui_controls.zoom_level, ZOOM_MAX_LEVEL)
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.NONE)

    def test_snapshot_propagates_current_elevation(self):
        scheduler = navigation_scheduler(route_points=({"lat": 47.0, "lon": 8.0, "ele": 340.0},))
        result = scheduler.run_step()
        self.assertEqual(result.snapshot.elevation_m, 340.0)

    def test_recording_states_render_in_the_map_control(self):
        scheduler = navigation_scheduler()
        idle = scheduler.run_step()
        self.assertEqual(idle.snapshot.rec_state, NavSubState.IDLE_NAV.value)

        recording = scheduler.run_step(cycle_recording=True)
        self.assertEqual(recording.snapshot.rec_state, NavSubState.RECORDING.value)

        paused = scheduler.run_step(cycle_recording=True)
        self.assertEqual(paused.snapshot.rec_state, NavSubState.PAUSED.value)

        stopped = scheduler.run_step(cycle_recording=True)
        self.assertEqual(stopped.snapshot.rec_state, NavSubState.IDLE_NAV.value)

        base_map = Image.new("RGB", (IMOLED_disp.SCREEN_W, IMOLED_disp.SCREEN_H))
        images = {
            state: IMOLED_disp.render_amoled_hud(base_map, rec_state=state)
            for state in ("IDLE", "REC", "PAUSE", "RECORDING", "PAUSED")
        }
        x0, y0, x1, y1 = IMOLED_disp.REC_STATUS_BOUNDS
        cx, cy = (x0 + x1) // 2, (y0 + y1) // 2
        self.assertEqual(images["REC"].getpixel((cx, cy)), (239, 68, 68))
        red, green, blue = images["PAUSE"].getpixel((cx - 4, cy))
        self.assertTrue(red > 220 and green > 165 and blue < 20)
        self.assertNotEqual(images["PAUSE"].getpixel((cx, cy)), (234, 179, 8))
        self.assertNotEqual(images["IDLE"].getpixel((cx, cy)), (190, 200, 205))
        self.assertEqual(images["REC"].tobytes(), images["RECORDING"].tobytes())
        self.assertEqual(images["PAUSE"].tobytes(), images["PAUSED"].tobytes())

    def test_elapsed_time_snapshot_and_stats_header_follow_recording(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertAlmostEqual(scheduler.run_step(dt_sec=2.5).snapshot.recording_elapsed_sec, 2.5)
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertAlmostEqual(scheduler.run_step(dt_sec=3).snapshot.recording_elapsed_sec, 2.5)
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertAlmostEqual(scheduler.run_step(dt_sec=1.5).snapshot.recording_elapsed_sec, 4)
        self.assertTrue(scheduler.handle_button_press("TOP", 1000))
        self.assertEqual(scheduler.run_step().snapshot.recording_elapsed_sec, 0)
        self.assertEqual(IMOLED_disp._format_recording_elapsed(2535), "00:42:15")
        self.assertEqual(IMOLED_disp._format_recording_elapsed(360000), "100:00:00")
        base = Image.new("RGB", (368, 448))
        with patch.object(IMOLED_disp, "_format_recording_elapsed", wraps=IMOLED_disp._format_recording_elapsed) as formatter:
            IMOLED_disp.render_amoled_hud(base, state="STATS", recording_elapsed_sec=2535)
        formatter.assert_called_once_with(2535)
        surface = Mock()
        surface.get_size.return_value = base.size
        pygame_module = SimpleNamespace(image=SimpleNamespace(
            tostring=Mock(return_value=base.tobytes()), fromstring=Mock()
        ))
        frame = DisplayRenderer().render(RenderSnapshot(page="STATS", recording_elapsed_sec=2535))
        with patch.object(IMOLED_disp, "_format_recording_elapsed", wraps=IMOLED_disp._format_recording_elapsed) as formatter:
            DisplayRenderer._draw_amoled_hud(pygame_module, surface, frame)
        formatter.assert_called_once_with(2535)
        stats = {
            state: IMOLED_disp.draw_stats_table_screen(rec_state=state, recording_elapsed_sec=2535)
            for state in ("RECORDING", "PAUSED", "IDLE")
        }
        self.assertEqual(stats["RECORDING"].getpixel((67, 60)), (239, 68, 68))
        self.assertEqual(stats["PAUSED"].getpixel((67, 60)), (234, 179, 8))
        self.assertEqual(stats["IDLE"].getpixel((67, 60)), (125, 140, 150))
        self.assertNotEqual(
            stats["RECORDING"].crop((78, 51, 160, 72)).tobytes(),
            IMOLED_disp.draw_stats_table_screen(rec_state="RECORDING").crop((78, 51, 160, 72)).tobytes(),
        )

    def test_bottom_hold_renders_main_menu_even_when_stats_page_was_selected(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.page = "STATS"
        scheduler.update_button_state("BOTTOM", True, 0)
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 1500))
        snapshot = scheduler.run_step().snapshot
        self.assertEqual(snapshot.state, "MAIN_MENU")
        with patch.object(IMOLED_disp, "draw_main_menu_screen", wraps=IMOLED_disp.draw_main_menu_screen) as menu:
            image = IMOLED_disp.render_amoled_hud(
                Image.new("RGB", (368, 448)), state=snapshot.state, page=snapshot.page
            )
        menu.assert_called_once()
        self.assertEqual(image.getpixel((0, 0)), (7, 15, 27))
        self.assertEqual(image.getpixel((350, 20)), (7, 15, 27))

    def test_zoom_controls_update_snapshot_without_overlay(self):
        scheduler = navigation_scheduler(zoom_level=14)
        scheduler.run_step()
        scheduler.ui_controls.adjust_zoom_level(1)
        zoomed = scheduler.run_step()
        self.assertEqual(zoomed.snapshot.zoom, 15)
        self.assertEqual(zoomed.snapshot.active_overlay, OverlayType.NONE)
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
        scheduler.ui_controls.set_zoom_level(ZOOM_MAX_LEVEL)
        max_zoom = scheduler.run_step()
        self.assertEqual(max_zoom.snapshot.zoom, ZOOM_MAX_LEVEL)
        self.assertEqual(max_zoom.snapshot.active_overlay, OverlayType.NONE)

    def test_legacy_overlay_snapshots_do_not_render_popups(self):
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

        renderer = DisplayRenderer()
        baseline = draw_hud(renderer.render(RenderSnapshot())).tobytes()
        for overlay in (OverlayType.BRIGHTNESS, OverlayType.ZOOM):
            image = draw_hud(renderer.render(RenderSnapshot(active_overlay=overlay)))
            self.assertEqual(image.tobytes(), baseline)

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

    def test_loads_route_and_lands_in_main_menu_before_navigation(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            route_path = Path(temp_dir) / "route.gpx"
            route_path.write_text(_TWO_POINT_GPX, encoding="utf-8")

            scheduler = StepScheduler(route_path)
            result = scheduler.run_step()
            self.assertEqual(result.system_state, SystemState.MAIN_MENU)
            self.assertEqual(result.route_index, -1)
            self.assertEqual(scheduler.run_step().route_index, -1)
            self.assertTrue(scheduler.handle_button_press("TOP", 100))
            results = run_e2e_route(steps=2, dt_sec=1.0, scheduler=scheduler)

        self.assertEqual([result.route_index for result in results], [0, 1])
        self.assertAlmostEqual(results[0].snapshot.lat, 47.0)
        self.assertAlmostEqual(results[1].snapshot.lat, 47.0005)
        self.assertEqual(results[0].snapshot.gps_status, NavGpsStatus.GPS)

    def test_main_menu_cards_route_to_fsm_and_render_live_status(self):
        from PIL import ImageDraw

        for card in MainMenuCard:
            with self.subTest(card=card):
                scheduler = StepScheduler()
                scheduler.run_step()
                scheduler.state_machine.update_battery_logic(42, 12, True)
                bounds = IMOLED_disp.MAIN_MENU_CARD_BOUNDS[card.value]
                position = ((bounds[0] + bounds[2]) // 2, bounds[1] + 70)
                with patch.object(scheduler.state_machine, "handle_event", wraps=scheduler.state_machine.handle_event) as fsm:
                    self.assertEqual(scheduler.handle_ui_pointer_down(position, 100), UiControlAction.HANDLED)
                    self.assertTrue(scheduler.handle_ui_pointer_up(200))
                self.assertEqual(scheduler.ui_controls.main_menu_selection, card)
                self.assertEqual(fsm.call_args_list[0].args[0], "SELECT_MAIN_MENU_CARD")
                if card == MainMenuCard.SETTINGS:
                    self.assertEqual(fsm.call_count, 1)
                    self.assertTrue(scheduler.handle_display_click(position))
                    self.assertEqual(scheduler.state_machine.state, SystemState.MAIN_MENU)
                else:
                    self.assertEqual(fsm.call_args_list[1].args[0], "ACTIVATE_MAIN_MENU_CARD")
                expected = {
                    MainMenuCard.NAVIGATION: SystemState.NAV_RECORDING,
                }.get(card, SystemState.MAIN_MENU)
                self.assertEqual(scheduler.state_machine.state, expected)
                snapshot = scheduler.run_step().snapshot
                self.assertEqual((snapshot.battery_pct, snapshot.charger_connected, snapshot.power_level), (42, True, "NORMAL"))
                self.assertEqual(snapshot.main_menu_selection, card)

        real_text = ImageDraw.ImageDraw.text
        with patch.object(ImageDraw.ImageDraw, "text", autospec=True, side_effect=real_text) as text:
            image = IMOLED_disp.render_amoled_hud(
                Image.new("RGB", (368, 448)), state="MAIN_MENU",
                batt_pct=42, charging=True, power_level="LOW_POWER",
                brightness_pct=60, rec_state="PAUSED", main_menu_selection="BATTERY",
            )
        labels = [call.args[2] for call in text.call_args_list if len(call.args) > 2]
        self.assertTrue({"MAIN MENU", "NAVIGATION", "BATTERY", "BRIGHTNESS", "SETTINGS",
                         "42%  CHG", "LOW POWER", "60%", "PAUSE"}.issubset(labels))
        self.assertEqual(image.getpixel((271, 98)), (255, 112, 62))
        self.assertNotEqual(image.getpixel((96, 98)), (255, 112, 62))

    def test_menu_swipes_buttons_and_power_constrained_brightness(self):
        scheduler = StepScheduler()
        scheduler.run_step()
        scheduler.handle_ui_pointer_down((90, 160), 100)
        scheduler.handle_ui_pointer_move((160, 160))
        self.assertTrue(scheduler.handle_ui_pointer_up(200))
        self.assertEqual(scheduler.ui_controls.main_menu_selection, MainMenuCard.BATTERY)
        self.assertEqual(scheduler.state_machine.state, SystemState.MAIN_MENU)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 100))
        self.assertEqual(scheduler.ui_controls.main_menu_selection, MainMenuCard.BRIGHTNESS)
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertEqual(scheduler.state_machine.brightness_pct, 80)

        machine = scheduler.state_machine
        machine.update_battery_logic(15, 4.2, False)
        self.assertEqual(scheduler.run_step().snapshot.brightness_pct, 20)
        for action, expected in (("DECREASE", 5), ("INCREASE", 20)):
            bounds = IMOLED_disp.MAIN_MENU_BRIGHTNESS_BOUNDS[action]
            pos = ((bounds[0] + bounds[2]) // 2, (bounds[1] + bounds[3]) // 2)
            scheduler.handle_ui_pointer_down(pos, 300)
            self.assertTrue(scheduler.handle_ui_pointer_up(400))
            self.assertEqual(scheduler.run_step().snapshot.brightness_pct, expected)
        machine.update_battery_logic(5, 2.0, False)
        pos = (140, 395)
        scheduler.handle_ui_pointer_down(pos, 500)
        self.assertTrue(scheduler.handle_ui_pointer_up(600))
        snapshot = scheduler.run_step().snapshot
        self.assertEqual((snapshot.battery_pct, snapshot.power_level, snapshot.brightness_pct),
                         (5, "SAFE_MODE", 5))

    def test_menu_click_and_short_button_selection_activate_cards(self):
        scheduler = StepScheduler()
        scheduler.run_step()
        for expected in (MainMenuCard.BATTERY, MainMenuCard.BRIGHTNESS, MainMenuCard.SETTINGS):
            scheduler.update_button_state("BOTTOM", True, 100)
            self.assertTrue(scheduler.update_button_state("BOTTOM", False, 200))
            self.assertEqual(scheduler.ui_controls.main_menu_selection, expected)
        scheduler.update_button_state("TOP", True, 300)
        self.assertTrue(scheduler.update_button_state("TOP", False, 400))
        self.assertEqual(scheduler.state_machine.state, SystemState.SETTINGS)
        self.assertTrue(scheduler.toggle_settings())
        self.assertTrue(scheduler.handle_display_click((80, 160)))
        self.assertEqual(scheduler.state_machine.state, SystemState.NAV_RECORDING)

    def test_menu_event_api_updates_ui_selection_through_fsm(self):
        scheduler = StepScheduler()
        scheduler.run_step()
        self.assertTrue(scheduler.handle_ui_event(
            UiEventType.SELECT_MAIN_MENU_CARD, {"card": MainMenuCard.BATTERY}
        ))
        self.assertEqual(scheduler.run_step().snapshot.main_menu_selection, MainMenuCard.BATTERY)
        self.assertTrue(scheduler.handle_ui_event(
            UiEventType.ACTIVATE_MAIN_MENU_CARD, {"card": MainMenuCard.BATTERY}
        ))
        self.assertEqual(scheduler.state_machine.state, SystemState.MAIN_MENU)
        with self.assertRaises(ValueError):
            scheduler.handle_ui_event(UiEventType.SELECT_MAIN_MENU_CARD, {"card": "INVALID"})

    def test_orientation_control_updates_next_snapshot_and_frame(self):
        renderer = DisplayRenderer()
        scheduler = navigation_scheduler(renderer=renderer)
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

    def test_map_drag_persists_as_snapshot_offset_until_validated_recenter(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)

        self.assertTrue(
            scheduler.handle_ui_event(
                UiEventType.MAP_PAN_DELTA,
                {"dx_px": 500, "dy_px": -6},
            )
        )
        panned = scheduler.run_step()

        self.assertTrue(panned.snapshot.pan_active)
        self.assertEqual(panned.snapshot.pan_offset_px, (500.0, -6.0))
        zoom_idx = nav_core.zoom_level_to_idx(panned.snapshot.zoom)
        expected_look = nav_core.compute_look_point_from_pan(
            panned.snapshot.lat,
            panned.snapshot.lon,
            panned.snapshot.pan_offset_px,
            zoom_idx,
            panned.frame.width,
            True,
            panned.snapshot.heading_deg,
        )
        self.assertEqual(panned.frame.look_position, expected_look[:2])
        self.assertNotEqual(panned.frame.look_position, (panned.snapshot.lat, panned.snapshot.lon))
        self.assertNotEqual(panned.frame.rider_position, (184.0, 224.0))
        self.assertEqual(panned.frame.route_points[1], panned.frame.rider_position)
        self.assertEqual(panned.frame.active_tiles, panned.solution.active_tiles)

        _, _, expected_tiles = nav_core.select_top5_tiles(
            panned.frame.look_position[0],
            panned.frame.look_position[1],
            panned.snapshot.heading_deg,
            zoom_idx,
            scheduler.route_points[0]["lat"],
            scheduler.route_points[0]["lon"],
            nav_core.TILE_SIZE_M[zoom_idx],
            max_tiles=scheduler.navigation_engine.tile_cache.max_tiles,
        )
        self.assertEqual(panned.solution.active_tiles, tuple(expected_tiles))
        _, _, unpanned_tiles = nav_core.select_top5_tiles(
            panned.snapshot.lat,
            panned.snapshot.lon,
            panned.snapshot.heading_deg,
            zoom_idx,
            scheduler.route_points[0]["lat"],
            scheduler.route_points[0]["lon"],
            nav_core.TILE_SIZE_M[zoom_idx],
            max_tiles=scheduler.navigation_engine.tile_cache.max_tiles,
        )
        self.assertNotEqual(panned.solution.active_tiles, tuple(unpanned_tiles))

        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.PAUSED)
        self.assertTrue(
            scheduler.handle_ui_event(
                UiEventType.MAP_PAN_DELTA,
                {"dx_px": -40, "dy_px": 150},
            )
        )
        paused_pan = scheduler.run_step()
        self.assertEqual(paused_pan.snapshot.rec_state, NavSubState.PAUSED.value)
        self.assertTrue(paused_pan.snapshot.pan_active)
        self.assertEqual(paused_pan.frame.route_points[2], paused_pan.frame.rider_position)
        self.assertEqual(paused_pan.frame.active_tiles, paused_pan.solution.active_tiles)
        _, _, paused_expected_tiles = nav_core.select_top5_tiles(
            paused_pan.frame.look_position[0],
            paused_pan.frame.look_position[1],
            paused_pan.snapshot.heading_deg,
            zoom_idx,
            scheduler.route_points[0]["lat"],
            scheduler.route_points[0]["lon"],
            nav_core.TILE_SIZE_M[zoom_idx],
            max_tiles=scheduler.navigation_engine.tile_cache.max_tiles,
        )
        self.assertEqual(paused_pan.solution.active_tiles, tuple(paused_expected_tiles))

        self.assertTrue(scheduler.handle_ui_event(UiEventType.MAP_RECENTER))
        recentered = scheduler.run_step()
        self.assertFalse(recentered.snapshot.pan_active)
        self.assertEqual(recentered.snapshot.pan_offset_px, (0.0, 0.0))
        self.assertEqual(
            recentered.frame.look_position,
            (recentered.snapshot.lat, recentered.snapshot.lon),
        )
        self.assertEqual(recentered.frame.rider_position, (184.0, 224.0))

    def test_center_double_tap_recenters_only_within_300ms_and_below_drag_threshold(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_button_press("TOP", 100)
        scheduler.handle_ui_event(
            UiEventType.MAP_PAN_DELTA,
            {"dx_px": 120, "dy_px": -45},
        )

        center = (184, 224)
        self.assertEqual(
            scheduler.handle_ui_pointer_down(center, timestamp_ms=100),
            UiControlAction.MAP_DRAG,
        )
        scheduler.handle_ui_pointer_move((195, 224))
        self.assertFalse(scheduler.handle_ui_pointer_up(timestamp_ms=110))
        self.assertTrue(scheduler.state_machine.pan_active)
        self.assertEqual(scheduler.state_machine.pan_offset_px, [120.0, -45.0])

        scheduler.handle_ui_pointer_down(center, timestamp_ms=410)
        self.assertTrue(scheduler.handle_ui_pointer_up(timestamp_ms=420))
        self.assertFalse(scheduler.state_machine.pan_active)
        self.assertEqual(scheduler.state_machine.pan_offset_px, [0.0, 0.0])

    def test_single_tap_and_double_tap_over_300ms_do_not_recenter(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_button_press("TOP", 100)
        scheduler.handle_ui_event(
            UiEventType.MAP_PAN_DELTA,
            {"dx_px": 120, "dy_px": -45},
        )
        center = (184, 224)

        scheduler.handle_ui_pointer_down(center, timestamp_ms=100)
        self.assertFalse(scheduler.handle_ui_pointer_up(timestamp_ms=110))
        scheduler.handle_ui_pointer_down(center, timestamp_ms=411)
        self.assertFalse(scheduler.handle_ui_pointer_up(timestamp_ms=420))
        self.assertTrue(scheduler.state_machine.pan_active)
        self.assertEqual(scheduler.state_machine.pan_offset_px, [120.0, -45.0])

    def test_map_drag_starts_at_12px_and_emits_only_the_accumulated_delta(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_button_press("TOP", 100)

        self.assertEqual(
            scheduler.handle_ui_pointer_down((184, 224), timestamp_ms=100),
            UiControlAction.MAP_DRAG,
        )
        self.assertFalse(scheduler.handle_ui_pointer_move((195, 224)))
        self.assertFalse(scheduler.state_machine.pan_active)
        self.assertTrue(scheduler.handle_ui_pointer_move((196, 224)))
        self.assertTrue(scheduler.state_machine.pan_active)
        self.assertEqual(scheduler.state_machine.pan_offset_px, [12.0, 0.0])
        self.assertFalse(scheduler.handle_ui_pointer_up(timestamp_ms=120))

    def test_zoom_preserves_panned_look_point_in_controls_and_settings(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_button_press("TOP", 100)
        scheduler.handle_ui_event(
            UiEventType.MAP_PAN_DELTA,
            {"dx_px": 185, "dy_px": -72},
        )
        current = scheduler.run_step()
        old_look = current.frame.look_position
        old_zoom = scheduler.ui_controls.zoom_level
        scheduler.ui_controls.adjust_zoom_level(1)

        zoomed = nav_core.compute_look_point_from_pan(
            current.snapshot.lat,
            current.snapshot.lon,
            tuple(scheduler.state_machine.pan_offset_px),
            nav_core.zoom_level_to_idx(scheduler.ui_controls.zoom_level),
            scheduler.renderer.width,
            True,
            current.snapshot.heading_deg,
        )
        self.assertEqual(scheduler.ui_controls.zoom_level, old_zoom + 1)
        self.assertAlmostEqual(zoomed[0], old_look[0], delta=5e-6)
        self.assertAlmostEqual(zoomed[1], old_look[1], delta=5e-6)

        scheduler.toggle_settings()
        scheduler.handle_ui_event(
            UiEventType.ADJUST_SETTING,
            {"setting": SettingKey.ZOOM, "delta": 1},
        )
        self.assertEqual(scheduler.ui_controls.zoom_level, old_zoom + 2)
        settings_look = nav_core.compute_look_point_from_pan(
            current.snapshot.lat,
            current.snapshot.lon,
            tuple(scheduler.state_machine.pan_offset_px),
            nav_core.zoom_level_to_idx(scheduler.ui_controls.zoom_level),
            scheduler.renderer.width,
            True,
            current.snapshot.heading_deg,
        )
        self.assertAlmostEqual(settings_look[0], old_look[0], delta=5e-6)
        self.assertAlmostEqual(settings_look[1], old_look[1], delta=5e-6)

    def test_settings_panel_selects_adjusts_and_returns_to_recording_context(self):
        scheduler = navigation_scheduler()
        scheduler.run_step()
        scheduler.handle_button_press("TOP", 100)
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)

        self.assertTrue(scheduler.toggle_settings())
        self.assertEqual(scheduler.state_machine.state, SystemState.SETTINGS)
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.NONE)

        brightness_minus = IMOLED_disp.SETTINGS_ADJUSTMENT_BOUNDS["BRIGHTNESS"][0]
        self.assertEqual(
            scheduler.handle_ui_pointer_down(
                (
                    (brightness_minus[0] + brightness_minus[2]) // 2,
                    (brightness_minus[1] + brightness_minus[3]) // 2,
                )
            ),
            UiControlAction.HANDLED,
        )
        self.assertEqual(scheduler.state_machine.user_brightness_pct, 80)

        zoom_plus = IMOLED_disp.SETTINGS_ADJUSTMENT_BOUNDS["ZOOM"][1]
        scheduler.handle_ui_pointer_down(
            (
                (zoom_plus[0] + zoom_plus[2]) // 2,
                (zoom_plus[1] + zoom_plus[3]) // 2,
            )
        )
        self.assertEqual(scheduler.ui_controls.settings_selection, SettingKey.ZOOM)
        self.assertEqual(scheduler.ui_controls.zoom_level, 15)

        orientation_plus = IMOLED_disp.SETTINGS_ADJUSTMENT_BOUNDS["MAP_ORIENTATION"][1]
        scheduler.handle_ui_pointer_down(
            (
                (orientation_plus[0] + orientation_plus[2]) // 2,
                (orientation_plus[1] + orientation_plus[3]) // 2,
            )
        )
        self.assertEqual(scheduler.map_orientation, MapOrientation.NORTH_UP)

        settings_frame = scheduler.run_step()
        self.assertEqual(settings_frame.snapshot.state, SystemState.SETTINGS.value)
        self.assertEqual(settings_frame.snapshot.brightness_pct, 80)
        self.assertEqual(settings_frame.snapshot.zoom, 15)
        self.assertEqual(
            settings_frame.snapshot.settings_selection,
            SettingKey.MAP_ORIENTATION,
        )
        self.assertEqual(
            {tile[0] for tile in settings_frame.solution.active_tiles},
            {nav_core.zoom_level_to_idx(15)},
        )
        panel = IMOLED_disp.render_amoled_hud(
            Image.new("RGB", (IMOLED_disp.SCREEN_W, IMOLED_disp.SCREEN_H), (200, 100, 50)),
            state=SystemState.SETTINGS.value,
            settings_selection=SettingKey.MAP_ORIENTATION.value,
        )
        self.assertEqual(panel.getpixel((200, 145)), (11, 22, 36))
        self.assertEqual(panel.getpixel((200, 270)), (20, 37, 54))

        self.assertTrue(scheduler.toggle_settings())
        self.assertEqual(scheduler.state_machine.state, SystemState.NAV_RECORDING)
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)
        resumed = scheduler.run_step()
        self.assertEqual(resumed.snapshot.rec_state, NavSubState.RECORDING.value)

    def test_settings_exit_restores_main_menu_without_scheduler_autorouting(self):
        state_machine = NavigationStateMachine()
        self.assertTrue(state_machine.transition_to(SystemState.MAIN_MENU))
        scheduler = StepScheduler(state_machine=state_machine)

        self.assertEqual(scheduler.run_step().system_state, SystemState.MAIN_MENU)
        self.assertTrue(scheduler.toggle_settings())
        self.assertEqual(scheduler.state_machine.state, SystemState.SETTINGS)
        self.assertTrue(scheduler.toggle_settings())
        self.assertEqual(scheduler.state_machine.state, SystemState.MAIN_MENU)
        self.assertEqual(scheduler.run_step().snapshot.state, SystemState.MAIN_MENU.value)

    def test_headless_display_frame_contains_map_route_rider_and_hud(self):
        scheduler = navigation_scheduler()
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
