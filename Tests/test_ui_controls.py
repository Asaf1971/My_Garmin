import unittest

from amoled_Pysim.comm_and_io import (
    OverlayType,
    ZOOM_MAX_LEVEL,
    ZOOM_MIN_LEVEL,
)
from amoled_Pysim.ui_controls import (
    UiControlAction,
    UiControls,
    brightness_pct_from_slider_y,
    brightness_pct_to_slider_y,
    zoom_level_from_slider_y,
    zoom_level_to_slider_y,
)
from display import IMOLED_disp


class UiControlsTests(unittest.TestCase):
    def test_zoom_values_are_guarded_and_clamped(self):
        controls = UiControls(ZOOM_MIN_LEVEL - 2)
        self.assertEqual(controls.zoom_level, ZOOM_MIN_LEVEL)
        self.assertEqual(controls.step_zoom(1), ZOOM_MIN_LEVEL)
        self.assertEqual(controls.set_zoom_level(ZOOM_MAX_LEVEL + 2), ZOOM_MIN_LEVEL)
        self.assertEqual(
            controls.set_zoom_from_slider(
                IMOLED_disp.ZOOM_SLIDER_TRACK_BOUNDS[1]
            ),
            ZOOM_MIN_LEVEL,
        )
        self.assertEqual(controls.active_overlay, OverlayType.NONE)

        controls.open_zoom_overlay()
        self.assertEqual(controls.step_zoom(1), ZOOM_MIN_LEVEL + 1)
        self.assertEqual(controls.set_zoom_level(ZOOM_MAX_LEVEL + 2), ZOOM_MAX_LEVEL)
        self.assertEqual(controls.active_overlay, OverlayType.ZOOM)

        with self.assertRaises(ValueError):
            UiControls(True)
        with self.assertRaises(ValueError):
            controls.step_zoom(2)
        with self.assertRaises(ValueError):
            controls.set_zoom_level(float("nan"))

    def test_zoom_changes_refresh_open_overlay_timeout(self):
        controls = UiControls()
        controls.open_zoom_overlay()
        controls.advance_time(2.5)

        controls.step_zoom(1)
        controls.advance_time(3.0)
        self.assertEqual(controls.active_overlay, OverlayType.ZOOM)
        controls.advance_time(5.49)
        self.assertEqual(controls.active_overlay, OverlayType.ZOOM)
        controls.advance_time(5.5)
        self.assertEqual(controls.active_overlay, OverlayType.NONE)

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

    def test_pointer_opens_overlay_and_drags_zoom_slider(self):
        controls = UiControls()
        open_x0, open_y0, _, _ = IMOLED_disp.ZOOM_OVERLAY_OPEN_BOUNDS
        self.assertEqual(
            controls.handle_pointer_down((open_x0, open_y0)),
            UiControlAction.HANDLED,
        )
        self.assertEqual(controls.active_overlay, OverlayType.ZOOM)

        slider_x0, slider_y0, _, slider_y1 = IMOLED_disp.ZOOM_SLIDER_BOUNDS
        self.assertEqual(
            controls.handle_pointer_down((slider_x0, slider_y0)),
            UiControlAction.SLIDER_DRAG,
        )
        self.assertEqual(controls.zoom_level, ZOOM_MAX_LEVEL)
        self.assertTrue(controls.handle_pointer_move((slider_x0, slider_y1)))
        self.assertEqual(controls.zoom_level, ZOOM_MIN_LEVEL)

        controls.handle_pointer_up()
        self.assertFalse(controls.handle_pointer_move((slider_x0, slider_y0)))

    def test_zoom_overlay_expires_after_three_seconds_of_inactivity(self):
        controls = UiControls()
        controls.open_zoom_overlay()
        controls.advance_time(2.9)
        self.assertEqual(controls.active_overlay, OverlayType.ZOOM)

        controls.advance_time(3.0)
        self.assertEqual(controls.active_overlay, OverlayType.NONE)
        with self.assertRaises(ValueError):
            controls.advance_time(2.9)

    def test_arrow_steps_only_the_active_brightness_or_zoom_overlay(self):
        controls = UiControls(zoom_level=14, brightness_pct=40)
        self.assertIsNone(controls.step_active_overlay(1))
        self.assertEqual(controls.zoom_level, 14)
        self.assertEqual(controls.brightness_pct, 40)
        self.assertEqual(controls.active_overlay, OverlayType.NONE)

        controls.open_brightness_overlay()
        self.assertEqual(controls.step_active_overlay(1), 60)
        self.assertEqual(controls.zoom_level, 14)
        self.assertEqual(controls.active_overlay, OverlayType.BRIGHTNESS)

        controls.open_zoom_overlay()
        self.assertEqual(controls.step_active_overlay(-1), 13)
        self.assertEqual(controls.brightness_pct, 60)
        self.assertEqual(controls.active_overlay, OverlayType.ZOOM)

    def test_brightness_slider_maps_full_range_and_pointer_opens_overlay(self):
        controls = UiControls(brightness_pct=40)
        track_x, track_y0, _, track_y1 = IMOLED_disp.BRIGHTNESS_SLIDER_TRACK_BOUNDS
        self.assertEqual(brightness_pct_to_slider_y(100), track_y0)
        self.assertEqual(brightness_pct_from_slider_y(track_y1), 0)

        open_x0, open_y0, _, _ = IMOLED_disp.BRIGHTNESS_OVERLAY_OPEN_BOUNDS
        self.assertEqual(
            controls.handle_pointer_down((open_x0, open_y0)),
            UiControlAction.HANDLED,
        )
        self.assertEqual(controls.active_overlay, OverlayType.BRIGHTNESS)
        self.assertEqual(
            controls.handle_pointer_down((track_x, track_y0)),
            UiControlAction.SLIDER_DRAG,
        )
        self.assertEqual(controls.brightness_pct, 100)
        self.assertTrue(controls.handle_pointer_move((track_x, track_y1)))
        self.assertEqual(controls.brightness_pct, 5)

    def test_brightness_input_refreshes_overlay_timeout(self):
        controls = UiControls(brightness_pct=40)
        controls.open_brightness_overlay()
        controls.advance_time(2.5)

        controls.step_active_overlay(1)
        self.assertEqual(controls.brightness_pct, 60)
        controls.advance_time(3.0)
        self.assertEqual(controls.active_overlay, OverlayType.BRIGHTNESS)
        controls.advance_time(5.5)
        self.assertEqual(controls.active_overlay, OverlayType.NONE)


if __name__ == "__main__":
    unittest.main()
