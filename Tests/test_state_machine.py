import unittest

from amoled_Pysim.state_machine import (
    NavSubState,
    NavigationStateMachine,
    SystemState,
)


class NavigationStateMachineTests(unittest.TestCase):
    def test_boot_tick_transitions_to_main_menu_at_duration(self):
        machine = NavigationStateMachine(boot_duration_sec=1.0)

        self.assertEqual(machine.state, SystemState.POWER_ON)
        self.assertTrue(machine.handle_event("TICK", {"dt_sec": 0.6}))
        self.assertEqual(machine.state, SystemState.POWER_ON)
        self.assertTrue(machine.handle_event("TICK", {"dt_sec": 0.5}))
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertAlmostEqual(machine.boot_elapsed_sec, 1.1)

    def test_transition_rejects_disallowed_and_duplicate_states(self):
        machine = NavigationStateMachine()

        self.assertFalse(machine.transition_to(SystemState.SETTINGS))
        self.assertEqual(machine.state, SystemState.POWER_ON)
        self.assertTrue(machine.transition_to(SystemState.MAIN_MENU))
        self.assertTrue(machine.transition_to(SystemState.SETTINGS))
        self.assertFalse(machine.transition_to(SystemState.SETTINGS))
        self.assertEqual(machine.state, SystemState.SETTINGS)

    def test_record_pause_resume_deduplicates_points_and_stop_saves_session(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)

        self.assertTrue(machine.handle_event("TOGGLE_RECORD", {"point_idx": 10}))
        self.assertEqual(machine.nav_substate, NavSubState.RECORDING)
        machine.handle_event("GPS_FIX", {"point_idx": 10})
        machine.handle_event("GPS_FIX", {"point_idx": 11})
        self.assertEqual(machine.recorded_points, [10, 11])

        machine.handle_event("TOGGLE_RECORD")
        self.assertEqual(machine.nav_substate, NavSubState.PAUSED)
        machine.handle_event("GPS_FIX", {"point_idx": 12})
        machine.handle_event("TOGGLE_RECORD", {"point_idx": 11})
        machine.handle_event("GPS_FIX", {"point_idx": 12})
        self.assertEqual(machine.recorded_points, [10, 11, 12])

        machine.handle_event("STOP_RECORD")
        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertEqual(machine.recorded_points_count, 0)
        self.assertEqual(machine.session_counter, 2)

    def test_returning_from_menu_resumes_recording_and_clears_pan(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)
        machine.toggle_record_or_pause(4)
        machine.apply_touch_pan(12, -3)

        self.assertTrue(machine.pan_active)
        self.assertTrue(machine.transition_to(SystemState.MAIN_MENU))
        self.assertFalse(machine.pan_active)
        self.assertEqual(machine.pan_offset_px, [0.0, 0.0])

        self.assertTrue(machine.transition_to(SystemState.NAV_RECORDING))
        self.assertEqual(machine.nav_substate, NavSubState.RECORDING)
        self.assertEqual(machine.recorded_points, [4])

    def test_recenter_and_brightness_events_update_display_state(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)

        self.assertTrue(machine.handle_event("PAN", {"dx_px": 5, "dy_px": 2}))
        self.assertEqual(machine.pan_offset_px, [5.0, 2.0])
        self.assertTrue(machine.handle_event("RECENTER"))
        self.assertFalse(machine.pan_active)
        self.assertEqual(machine.pan_offset_px, [0.0, 0.0])

        for expected in (70, 40, 20, 100):
            self.assertTrue(machine.handle_event("CYCLE_BRIGHTNESS"))
            self.assertEqual(machine.brightness_pct, expected)

    def test_error_pauses_recording_and_recovery_returns_to_menu(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)
        machine.toggle_record_or_pause(8)

        self.assertTrue(machine.handle_event("ERROR", {"message": "GPS fault"}))
        self.assertEqual(machine.state, SystemState.ERROR)
        self.assertEqual(machine.nav_substate, NavSubState.PAUSED)
        self.assertEqual(machine.error_message, "GPS fault")

        self.assertTrue(machine.handle_event("RECOVER"))
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.error_message, "")

    def test_firmware_update_progress_is_capped_at_one_hundred(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        self.assertTrue(machine.transition_to(SystemState.FIRMWARE_UPDATE))

        machine.update(2.0)
        self.assertEqual(machine.firmware_progress_pct, 70)
        machine.update(2.0)
        self.assertEqual(machine.firmware_progress_pct, 100)
        machine.update(2.0)
        self.assertEqual(machine.firmware_progress_pct, 100)

    def test_unknown_event_is_rejected(self):
        machine = NavigationStateMachine()

        self.assertFalse(machine.handle_event("NOT_AN_EVENT"))


if __name__ == "__main__":
    unittest.main()
