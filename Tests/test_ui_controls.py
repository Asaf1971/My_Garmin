import unittest

from amoled_Pysim.comm_and_io import (
    OverlayType,
    ZOOM_MAX_LEVEL,
    ZOOM_MIN_LEVEL,
)
from amoled_Pysim.ui_controls import (
    HudControl,
    UiControlAction,
    UiControls,
    brightness_pct_from_slider_y,
    brightness_pct_to_slider_y,
    zoom_level_from_slider_y,
    zoom_level_to_slider_y,
)
from display import IMOLED_disp


class UiControlsTests(unittest.TestCase):
    def test_hud_hit_testing_and_record_gesture(self):
        controls = UiControls()
        for bounds, expected in (
            (IMOLED_disp.ZOOM_IN_CONTROL_BOUNDS, HudControl.ZOOM_IN),
            (IMOLED_disp.ZOOM_OUT_CONTROL_BOUNDS, HudControl.ZOOM_OUT),
            (IMOLED_disp.RECENTER_CONTROL_BOUNDS, HudControl.RECENTER),
            (IMOLED_disp.REC_STATUS_BOUNDS, HudControl.RECORD),
        ):
            x0, y0, x1, y1 = bounds
            with self.subTest(control=expected):
                self.assertEqual(
                    controls.begin_hud_pointer(
                        ((x0 + x1) // 2, (y0 + y1) // 2),
                        page="MAP", navigation_active=True, timestamp_ms=0,
                    ),
                    expected,
                )
        self.assertEqual(
            controls.begin_hud_pointer((340, 227), page="STATS", navigation_active=True, timestamp_ms=0),
            HudControl.NONE,
        )
        self.assertEqual(
            controls.begin_hud_pointer((321, 408), page="MAP", navigation_active=True, timestamp_ms=100),
            HudControl.RECORD,
        )
        self.assertIsNone(controls.update_record_control(1099))
        self.assertEqual(controls.update_record_control(1100), 1000)
        self.assertIsNone(controls.finish_hud_pointer(1200, "MAP").record_duration_ms)
        controls.begin_hud_pointer((321, 408), page="MAP", navigation_active=True, timestamp_ms=1300)
        controls.update_hud_pointer((309, 408), "MAP")
        self.assertIsNone(controls.finish_hud_pointer(1400, "MAP").record_duration_ms)

    def test_page_gesture_thresholds_and_pan_restore(self):
        controls = UiControls()
        controls.begin_page_gesture((180, 100), 0, (25.0, -5.0), True)
        controls.update_hud_pointer((180, 170), "MAP")
        result = controls.finish_hud_pointer(300, "MAP")
        self.assertEqual(result.page, "STATS")
        self.assertEqual(result.restore_pan, ((25.0, -5.0), True))
        controls.begin_page_gesture((180, 170), 400, (0.0, 0.0), False)
        controls.update_hud_pointer((180, 100), "STATS")
        self.assertEqual(controls.finish_hud_pointer(700, "STATS").page, "MAP")
        controls.begin_page_gesture((180, 100), 800, (0.0, 0.0), False)
        controls.update_hud_pointer((180, 170), "MAP")
        self.assertIsNone(controls.finish_hud_pointer(1401, "MAP").page)

    def test_zoom_values_are_guarded_and_clamped(self):
        controls = UiControls(ZOOM_MIN_LEVEL - 2)
        self.assertEqual(controls.zoom_level, ZOOM_MIN_LEVEL)
        self.assertEqual(controls.adjust_zoom_level(1), ZOOM_MIN_LEVEL + 1)
        self.assertEqual(controls.set_zoom_level(ZOOM_MAX_LEVEL + 2), ZOOM_MAX_LEVEL)
        self.assertEqual(controls.active_overlay, OverlayType.NONE)
        with self.assertRaises(ValueError):
            UiControls(True)
        with self.assertRaises(ValueError):
            controls.adjust_zoom_level(2)
        with self.assertRaises(ValueError):
            controls.set_zoom_level(float("nan"))

    def test_slider_mapping_round_trips_every_zoom_level(self):
        for zoom_level in range(ZOOM_MIN_LEVEL, ZOOM_MAX_LEVEL + 1):
            slider_y = zoom_level_to_slider_y(zoom_level)
            self.assertEqual(zoom_level_from_slider_y(slider_y), zoom_level)

        self.assertEqual(
            zoom_level_to_slider_y(ZOOM_MAX_LEVEL),
            IMOLED_disp.ZOOM_SLIDER_TRACK_BOUNDS[1],
        )
        self.assertEqual(
            zoom_level_from_slider_y(IMOLED_disp.ZOOM_SLIDER_TRACK_BOUNDS[3]),
            ZOOM_MIN_LEVEL,
        )
        with self.assertRaises(ValueError):
            zoom_level_from_slider_y(True)

    def test_old_overlay_hotspots_do_not_open_or_drag(self):
        controls = UiControls()
        for bounds in (IMOLED_disp.BRIGHTNESS_OVERLAY_OPEN_BOUNDS, IMOLED_disp.ZOOM_OVERLAY_OPEN_BOUNDS):
            self.assertEqual(controls.handle_pointer_down((bounds[0], bounds[1])), UiControlAction.UNHANDLED)
            self.assertEqual(controls.active_overlay, OverlayType.NONE)
            self.assertFalse(controls.handle_pointer_move((bounds[0], bounds[1] + 30)))
        controls.advance_time(3.0)
        with self.assertRaises(ValueError):
            controls.advance_time(2.9)

    def test_brightness_slider_coordinate_compatibility(self):
        track_x, track_y0, _, track_y1 = IMOLED_disp.BRIGHTNESS_SLIDER_TRACK_BOUNDS
        self.assertEqual(brightness_pct_to_slider_y(100), track_y0)
        self.assertEqual(brightness_pct_from_slider_y(track_y1), 0)

    def test_swipe_thresholds_and_vertical_lock(self):
        controls = UiControls()
        controls.begin_hud_pointer((180, 100), page="MAP", navigation_active=True, timestamp_ms=0)
        self.assertFalse(controls.update_hud_pointer((200, 123), "MAP"))
        self.assertTrue(controls.update_hud_pointer((200, 125), "MAP"))
        self.assertTrue(controls.update_hud_pointer((250, 125), "MAP"))
        self.assertIsNone(controls.finish_hud_pointer(600, "MAP").page)

    def test_swipe_boundaries_and_map_drag_do_not_clear_candidate(self):
        controls = UiControls()
        controls.begin_hud_pointer(
            (180, 100), page="MAP", navigation_active=True, timestamp_ms=0,
            pan_offset_px=(8.0, -4.0), pan_active=True,
        )
        self.assertTrue(controls.update_hud_pointer((180, 124), "MAP"))
        self.assertTrue(controls.begin_map_drag((180, 100), "IDLE_NAV", 0))
        controls.update_hud_pointer((180, 160), "MAP")
        result = controls.finish_hud_pointer(600, "MAP")
        self.assertEqual(result.page, "STATS")
        self.assertEqual(result.restore_pan, ((8.0, -4.0), True))
        for end, duration in (((180, 159), 600), ((230, 160), 600), ((180, 160), 601)):
            with self.subTest(end=end, duration=duration):
                controls.begin_hud_pointer((180, 100), page="MAP", navigation_active=True, timestamp_ms=0)
                controls.update_hud_pointer(end, "MAP")
                self.assertIsNone(controls.finish_hud_pointer(duration, "MAP").page)


if __name__ == "__main__":
    unittest.main()
