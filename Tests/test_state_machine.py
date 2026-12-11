import unittest

from amoled_Pysim.state_machine import (
    NavSubState,
    NavigationStateMachine,
    PowerLevel,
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

        for expected in (80, 60, 40, 20):
            self.assertTrue(machine.handle_event("CYCLE_BRIGHTNESS"))
            self.assertEqual(machine.brightness_pct, expected)

    def test_cycle_brightness_cycles_levels_and_recovers_from_invalid_level(self):
        machine = NavigationStateMachine()

        for expected in (80, 60, 40, 20, 5, 20):
            machine.cycle_brightness()
            self.assertEqual(machine.brightness_pct, expected)
            self.assertEqual(machine._user_brightness_pct, expected)

        self.assertTrue(machine.set_brightness_pct(55))
        self.assertEqual(machine.brightness_pct, 60)
        machine.cycle_brightness()
        self.assertEqual(machine.brightness_pct, 80)
        self.assertEqual(machine._user_brightness_pct, 80)

    def test_battery_logic_enters_low_power_and_saves_user_brightness(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.cycle_brightness()
        self.assertEqual(machine.brightness_pct, 80)

        at_threshold = machine.update_battery_logic(
            battery_pct=20.0,
            battery_voltage_v=4.8,
            charger_connected=False,
        )
        self.assertFalse(at_threshold["power_changed"])
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.NORMAL)
        self.assertFalse(machine._auto_low_power_active)

        entered = machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=False,
        )

        self.assertTrue(entered["power_changed"])
        self.assertEqual(entered["power_level"], PowerLevel.LOW_POWER)
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)
        self.assertTrue(machine._auto_low_power_active)
        self.assertEqual(machine._user_brightness_pct, 80)
        self.assertEqual(machine.brightness_pct, 20)

    def test_battery_logic_does_not_enter_low_power_while_charging(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)

        result = machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=True,
        )

        self.assertFalse(result["power_changed"])
        self.assertEqual(result["power_level"], PowerLevel.NORMAL)
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.NORMAL)
        self.assertFalse(machine._auto_low_power_active)
        self.assertEqual(machine.brightness_pct, 100)

    def test_manual_brightness_in_low_power_disables_auto_reset(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=False,
        )

        self.assertTrue(machine.set_brightness_pct(40))

        self.assertFalse(machine._auto_low_power_active)
        self.assertEqual(machine.brightness_pct, 40)
        self.assertEqual(machine._user_brightness_pct, 40)

        result = machine.update_battery_logic(
            battery_pct=34.9,
            battery_voltage_v=10.0,
            charger_connected=False,
        )
        self.assertFalse(result["power_changed"])
        self.assertEqual(result["power_level"], PowerLevel.LOW_POWER)
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)
        self.assertEqual(machine.brightness_pct, 40)
        self.assertEqual(machine._user_brightness_pct, 40)

        at_auto_exit = machine.update_battery_logic(
            battery_pct=35.0,
            battery_voltage_v=10.0,
            charger_connected=False,
        )
        self.assertFalse(at_auto_exit["power_changed"])
        self.assertEqual(at_auto_exit["power_level"], PowerLevel.LOW_POWER)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)
        self.assertEqual(machine.brightness_pct, 40)

        recovered = machine.update_battery_logic(
            battery_pct=35.0,
            battery_voltage_v=12.0,
            charger_connected=True,
        )
        self.assertTrue(recovered["power_changed"])
        self.assertEqual(machine.power_level, PowerLevel.NORMAL)
        self.assertEqual(machine.brightness_pct, 40)
        self.assertEqual(machine._user_brightness_pct, 40)

    def test_battery_logic_exits_automatic_low_power_at_exit_threshold(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.cycle_brightness()
        machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=False,
        )

        before_exit = machine.update_battery_logic(
            battery_pct=34.9,
            battery_voltage_v=11.0,
            charger_connected=True,
        )
        self.assertFalse(before_exit["power_changed"])
        self.assertEqual(before_exit["power_level"], PowerLevel.LOW_POWER)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)

        exited = machine.update_battery_logic(
            battery_pct=35.0,
            battery_voltage_v=12.0,
            charger_connected=True,
        )

        self.assertTrue(exited["power_changed"])
        self.assertEqual(exited["power_level"], PowerLevel.NORMAL)
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.NORMAL)
        self.assertFalse(machine._auto_low_power_active)
        self.assertEqual(machine.brightness_pct, 80)
        self.assertEqual(machine._user_brightness_pct, 80)

    def test_battery_logic_stays_low_below_exit_threshold_when_charger_connects(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=False,
        )

        result = machine.update_battery_logic(
            battery_pct=34.9,
            battery_voltage_v=10.0,
            charger_connected=True,
        )

        self.assertFalse(result["power_changed"])
        self.assertEqual(result["power_level"], PowerLevel.LOW_POWER)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)
        self.assertEqual(machine.brightness_pct, 20)

    def test_safe_mode_requires_low_voltage_and_no_charger(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)

        charging = machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=1.9,
            charger_connected=True,
        )
        self.assertFalse(charging["power_changed"])
        self.assertEqual(charging["power_level"], PowerLevel.NORMAL)
        self.assertEqual(machine.power_level, PowerLevel.NORMAL)

        entered = machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=1.9,
            charger_connected=False,
        )
        self.assertTrue(entered["power_changed"])
        self.assertEqual(entered["power_level"], PowerLevel.SAFE_MODE)
        self.assertEqual(machine.power_level, PowerLevel.SAFE_MODE)
        self.assertEqual(
            machine.brightness_pct,
            NavigationStateMachine.SAFE_MODE_BRIGHTNESS_PCT,
        )

    def test_safe_mode_stays_dim_below_threshold_and_exits_at_valid_voltage(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.cycle_brightness()
        machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=1.9,
            charger_connected=False,
        )

        while_low = machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=1.9,
            charger_connected=False,
        )
        self.assertFalse(while_low["power_changed"])
        self.assertEqual(while_low["power_level"], PowerLevel.SAFE_MODE)
        self.assertEqual(machine.power_level, PowerLevel.SAFE_MODE)
        self.assertEqual(
            machine.brightness_pct,
            NavigationStateMachine.SAFE_MODE_BRIGHTNESS_PCT,
        )

        exited = machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=2.5,
            charger_connected=False,
        )
        self.assertTrue(exited["power_changed"])
        self.assertEqual(exited["power_level"], PowerLevel.LOW_POWER)
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)
        self.assertEqual(machine.brightness_pct, 20)

    def test_safe_mode_exits_immediately_when_charger_connects(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=1.9,
            charger_connected=False,
        )

        result = machine.update_battery_logic(
            battery_pct=100.0,
            battery_voltage_v=1.9,
            charger_connected=True,
        )

        self.assertTrue(result["power_changed"])
        self.assertEqual(result["power_level"], PowerLevel.NORMAL)
        self.assertEqual(machine.power_level, PowerLevel.NORMAL)
        self.assertEqual(machine.brightness_pct, 100)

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

    def test_firmware_update_is_blocked_outside_normal_power(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=False,
        )

        self.assertFalse(machine.transition_to(SystemState.FIRMWARE_UPDATE))
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)

    def test_firmware_update_returns_to_menu_if_power_drops_during_update(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        self.assertTrue(machine.transition_to(SystemState.FIRMWARE_UPDATE))

        machine.update_battery_logic(
            battery_pct=19.9,
            battery_voltage_v=4.7,
            charger_connected=False,
        )
        machine.update(1.0)

        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.power_level, PowerLevel.LOW_POWER)

    def test_unknown_event_is_rejected(self):
        machine = NavigationStateMachine()

        self.assertFalse(machine.handle_event("NOT_AN_EVENT"))

    def test_bl11_tier_one_long_press_stops_active_or_paused_recording(self):
        for substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            for hold_ms in (1000, 2999):
                with self.subTest(substate=substate, hold_ms=hold_ms):
                    machine = NavigationStateMachine()
                    machine.transition_to(SystemState.MAIN_MENU)
                    machine.transition_to(SystemState.NAV_RECORDING)
                    machine.toggle_record_or_pause(10)
                    if substate == NavSubState.PAUSED:
                        machine.handle_event("TOGGLE_RECORD")
                    machine.recorded_points = [10, 11]
                    initial_session = machine.session_counter

                    self.assertTrue(machine.handle_event("BTN_TOP_LONG", {"hold_ms": hold_ms}))
                    self.assertEqual(machine.state, SystemState.NAV_RECORDING)
                    self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                    self.assertEqual(machine.session_counter, initial_session + 1)
                    self.assertEqual(machine.recorded_points, [])

    def test_bl11_stop_record_action_does_not_power_off_idle_nav(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)

        self.assertTrue(machine.handle_event("STOP_RECORD"))
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)
        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)

    def test_top_long_outside_stop_range_never_powers_off_or_wakes(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)
        machine.toggle_record_or_pause(10)
        for hold_ms in (3000, 3999, 4000, 5000):
            with self.subTest(hold_ms=hold_ms):
                machine.handle_event("BTN_TOP_LONG", {"hold_ms": hold_ms})
                self.assertEqual(machine.state, SystemState.NAV_RECORDING)
                self.assertEqual(machine.nav_substate, NavSubState.RECORDING)
        self.assertFalse(machine.handle_event("BTN_TOP_POWER_OFF", {"hold_ms": 4000}))
        machine.state = SystemState.POWER_OFF
        machine.handle_event("BTN_TOP_LONG", {"hold_ms": 4000})
        self.assertEqual(machine.state, SystemState.POWER_OFF)

    def test_bottom_power_command_requires_valid_threshold(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        for hold_ms in (None, True, 3999):
            with self.subTest(hold_ms=hold_ms):
                self.assertFalse(machine.handle_event("BTN_BOTTOM_POWER_OFF", {"hold_ms": hold_ms}))
                self.assertEqual(machine.state, SystemState.MAIN_MENU)

    def test_bl11_tier_two_stops_closes_and_powers_off_from_active_nav(self):
        class FakeGpxRecorder:
            def __init__(self):
                self.closed = False

            def close(self):
                self.closed = True

        for substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            for event_type in ("BTN_BOTTOM_POWER_OFF", "BTN_BOTTOM_LONG"):
                with self.subTest(substate=substate, event_type=event_type):
                    machine = NavigationStateMachine()
                    machine.transition_to(SystemState.MAIN_MENU)
                    machine.transition_to(SystemState.NAV_RECORDING)
                    machine.toggle_record_or_pause(10)
                    if substate == NavSubState.PAUSED:
                        machine.handle_event("TOGGLE_RECORD")
                    machine.recorded_points = [10, 11]
                    recorder = FakeGpxRecorder()
                    machine.gpx_recorder = recorder
                    initial_session = machine.session_counter

                    payload = {"hold_ms": 4000}
                    self.assertTrue(machine.handle_event(event_type, payload))
                    self.assertTrue(recorder.closed)
                    self.assertEqual(machine.session_counter, initial_session + 1)
                    self.assertEqual(machine.recorded_points, [])
                    self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                    self.assertEqual(machine.state, SystemState.POWER_OFF)

    def test_bl11_tier_two_powers_off_in_nav_for_low_and_safe_power(self):
        for power_level in (PowerLevel.LOW_POWER, PowerLevel.SAFE_MODE):
            for substate in (NavSubState.IDLE_NAV, NavSubState.RECORDING, NavSubState.PAUSED):
                with self.subTest(power_level=power_level, substate=substate):
                    machine = NavigationStateMachine()
                    machine.power_level = power_level
                    machine.transition_to(SystemState.MAIN_MENU)
                    machine.transition_to(SystemState.NAV_RECORDING)
                    if substate in (NavSubState.RECORDING, NavSubState.PAUSED):
                        machine.toggle_record_or_pause(10)
                        if substate == NavSubState.PAUSED:
                            machine.handle_event("TOGGLE_RECORD")
                        machine.recorded_points = [10]

                    self.assertTrue(machine.handle_event("BTN_BOTTOM_LONG", {"hold_ms": 4000}))
                    self.assertEqual(machine.state, SystemState.POWER_OFF)
                    if substate in (NavSubState.RECORDING, NavSubState.PAUSED):
                        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                        self.assertEqual(machine.recorded_points, [])

    def test_bl11_tier_two_is_blocked_in_power_on_and_firmware_update(self):
        for state in (SystemState.POWER_ON, SystemState.FIRMWARE_UPDATE):
            with self.subTest(state=state):
                machine = NavigationStateMachine()
                machine.state = state
                machine.nav_substate = NavSubState.PAUSED
                self.assertFalse(machine.handle_event("BTN_BOTTOM_LONG", {"hold_ms": 4000}))
                self.assertEqual(machine.state, state)
                self.assertEqual(machine.nav_substate, NavSubState.PAUSED)

    def test_bl11_tier_two_wakes_from_power_off_to_power_on(self):
        machine = NavigationStateMachine()
        machine.state = SystemState.POWER_OFF
        machine.boot_elapsed_sec = 99.0
        machine.error_message = "old error"

        self.assertTrue(machine.handle_event("BTN_BOTTOM_LONG", {"hold_ms": 4000}))
        self.assertEqual(machine.state, SystemState.POWER_ON)
        self.assertEqual(machine.boot_elapsed_sec, 0.0)
        self.assertEqual(machine.error_message, "")


if __name__ == "__main__":
    unittest.main()
