import sys
import unittest
from pathlib import Path


_PROJECT_ROOT = Path(__file__).resolve().parents[1]
_SIMULATOR_DIR = _PROJECT_ROOT / "amoled_Pysim"
if str(_SIMULATOR_DIR) not in sys.path:
    sys.path.insert(0, str(_SIMULATOR_DIR))

from state_machine import (
    NavSubState,
    NavigationStateMachine,
    PowerLevel,
    SystemState,
)
import comm_and_io as comm


class FakeGpxRecorder:
    def __init__(self):
        self.closed = False

    def close(self):
        self.closed = True


class BL11PowerOffTests(unittest.TestCase):
    def route_long(self, machine, hold_ms, button="TOP"):
        event = comm.UiEvent(
            event_type=getattr(comm.UiEventType, f"BTN_{button}_LONG"),
            timestamp_ms=20,
            payload={"timestamp_ms": 20, "hold_ms": hold_ms},
        )
        current_state = machine.state.value
        result = comm.route_ui_event(event, current_state=current_state)
        if result.routed:
            return machine.handle_event(result.command_type, result.payload)
        return False

    def make_nav(self, substate):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)
        if substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            machine.toggle_record_or_pause(10)
            if substate == NavSubState.PAUSED:
                machine.handle_event("TOGGLE_RECORD")
        return machine

    def test_tier_one_stops_recording_or_paused_without_power_off(self):
        for substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            for hold_ms in (1000, 2999):
                with self.subTest(substate=substate, hold_ms=hold_ms):
                    machine = self.make_nav(substate)
                    machine.recorded_points = [10, 11]
                    recorder = FakeGpxRecorder()
                    machine.gpx_recorder = recorder
                    initial_session = machine.session_counter
                    self.assertTrue(self.route_long(machine, hold_ms))
                    self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                    self.assertEqual(machine.session_counter, initial_session + 1)
                    self.assertEqual(machine.recorded_points, [])
                    self.assertTrue(recorder.closed)
                    self.assertEqual(machine.state, SystemState.NAV_RECORDING)

    def test_tier_one_does_not_power_off_idle_nav(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)
        for hold_ms in (1000, 2999):
            with self.subTest(hold_ms=hold_ms):
                self.route_long(machine, hold_ms)
                self.assertEqual(machine.state, SystemState.NAV_RECORDING)
                self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)

    def test_tier_two_in_idle_nav_powers_off(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.NAV_RECORDING)
        for hold_ms in (4000, 5000):
            with self.subTest(hold_ms=hold_ms):
                self.route_long(machine, hold_ms, "BOTTOM")
                self.assertEqual(machine.state, SystemState.POWER_OFF)
                machine = self.make_nav(NavSubState.IDLE_NAV)

    def test_tier_two_stops_and_saves_recording_before_power_off(self):
        for substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            with self.subTest(substate=substate):
                machine = self.make_nav(substate)
                machine.recorded_points = [10, 11]
                recorder = FakeGpxRecorder()
                machine.gpx_recorder = recorder
                initial_session = machine.session_counter
                self.route_long(machine, 4000, "BOTTOM")
                self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                self.assertEqual(machine.session_counter, initial_session + 1)
                self.assertEqual(machine.recorded_points, [])
                self.assertTrue(recorder.closed)
                self.assertEqual(machine.state, SystemState.POWER_OFF)

    def test_tier_two_ignores_low_battery_level(self):
        for power_level in (PowerLevel.LOW_POWER, PowerLevel.SAFE_MODE):
            for state in (
                SystemState.MAIN_MENU,
                SystemState.SETTINGS,
                SystemState.ERROR,
            ):
                with self.subTest(power_level=power_level, state=state):
                    machine = NavigationStateMachine()
                    machine.power_level = power_level
                    machine.state = state
                    self.route_long(machine, 4000, "BOTTOM")
                    self.assertEqual(machine.state, SystemState.POWER_OFF)

    def test_tier_two_is_blocked_in_power_on_and_firmware_update(self):
        for state in (SystemState.POWER_ON, SystemState.FIRMWARE_UPDATE):
            with self.subTest(state=state):
                machine = NavigationStateMachine()
                machine.state = state
                self.route_long(machine, 4000, "BOTTOM")
                self.assertEqual(machine.state, state)

    def test_long_press_from_power_off_wakes_to_power_on(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        self.route_long(machine, 4000, "BOTTOM")
        self.assertEqual(machine.state, SystemState.POWER_OFF)
        machine.error_message = "old error"
        machine.boot_elapsed_sec = 99.0
        self.route_long(machine, 4000, "BOTTOM")
        self.assertEqual(machine.state, SystemState.POWER_ON)
        self.assertEqual(machine.error_message, "")
        self.assertEqual(machine.boot_elapsed_sec, 0.0)

    def test_low_battery_nav_substates_save_close_and_power_off(self):
        for power_level in (PowerLevel.LOW_POWER, PowerLevel.SAFE_MODE):
            for substate in (NavSubState.IDLE_NAV, NavSubState.RECORDING, NavSubState.PAUSED):
                with self.subTest(power_level=power_level, substate=substate):
                    machine = self.make_nav(substate)
                    machine.power_level = power_level
                    machine.recorded_points = [] if substate == NavSubState.IDLE_NAV else [10, 11]
                    recorder = FakeGpxRecorder()
                    machine.gpx_recorder = recorder
                    initial_session = machine.session_counter

                    self.route_long(machine, 4000, "BOTTOM")

                    self.assertEqual(machine.state, SystemState.POWER_OFF)
                    if substate in (NavSubState.RECORDING, NavSubState.PAUSED):
                        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                        self.assertEqual(machine.session_counter, initial_session + 1)
                        self.assertEqual(machine.recorded_points, [])
                        self.assertTrue(recorder.closed)
                    else:
                        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)


if __name__ == "__main__":
    unittest.main()
