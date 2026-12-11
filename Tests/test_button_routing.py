import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from amoled_Pysim.comm_and_io import CloseOverlayReason, OverlayType
from amoled_Pysim.run_e2e_demo import _sync_power_window
from amoled_Pysim.state_machine import (
    NavSubState,
    NavigationStateMachine,
    PowerLevel,
    SystemState,
)
from amoled_Pysim.step_schedular import StepScheduler


def make_navigation_scheduler(substate=NavSubState.IDLE_NAV):
    machine = NavigationStateMachine()
    machine.transition_to(SystemState.MAIN_MENU)
    machine.transition_to(SystemState.NAV_RECORDING)
    if substate == NavSubState.RECORDING:
        machine.handle_event("BTN_TOP_SHORT")
    elif substate == NavSubState.PAUSED:
        machine.handle_event("BTN_TOP_SHORT")
        machine.handle_event("BTN_TOP_SHORT")
    return StepScheduler(state_machine=machine)


class ButtonRoutingTests(unittest.TestCase):
    def test_top_short_press_cycles_recording_and_short_press_without_overlay_does_not_open_it(self):
        scheduler = make_navigation_scheduler()

        self.assertTrue(scheduler.handle_button_press("TOP", 50))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.NONE)
        self.assertTrue(scheduler.handle_button_press("TOP", 499))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.PAUSED)
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)

        self.assertFalse(scheduler.handle_button_press("TOP", 500))
        self.assertFalse(scheduler.handle_button_press("TOP", 999))

    def test_zoom_overlay_short_presses_have_priority_in_recording_and_paused_states(self):
        for substate in (NavSubState.RECORDING, NavSubState.PAUSED):
            with self.subTest(substate=substate):
                scheduler = make_navigation_scheduler(substate)
                scheduler.ui_controls.open_zoom_overlay()
                before_points = list(scheduler.state_machine.recorded_points)

                self.assertTrue(scheduler.handle_button_press("TOP", 100))
                self.assertEqual(scheduler.ui_controls.zoom_level, 15)
                self.assertEqual(scheduler.state_machine.nav_substate, substate)
                self.assertEqual(scheduler.state_machine.recorded_points, before_points)

                self.assertTrue(scheduler.handle_button_press("BOTTOM", 100))
                self.assertEqual(scheduler.ui_controls.zoom_level, 14)
                self.assertEqual(scheduler.state_machine.nav_substate, substate)
                self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.ZOOM)

    def test_brightness_overlay_steps_with_buttons_and_refreshes_inactivity_timer(self):
        scheduler = make_navigation_scheduler()
        scheduler.ui_controls.open_brightness_overlay()
        scheduler.ui_controls.advance_time(2.5)

        self.assertTrue(scheduler.handle_button_press("BOTTOM", 100))
        self.assertEqual(scheduler.state_machine.user_brightness_pct, 80)
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.BRIGHTNESS)
        scheduler.ui_controls.advance_time(5.49)
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.BRIGHTNESS)
        scheduler.ui_controls.advance_time(5.5)
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.NONE)

    def test_top_long_stop_stage_and_gap_do_not_power_off(self):
        for hold_ms in (1000, 2999, 3000, 3999):
            with self.subTest(hold_ms=hold_ms):
                scheduler = make_navigation_scheduler(NavSubState.RECORDING)
                initial_session = scheduler.state_machine.session_counter

                self.assertTrue(scheduler.handle_button_press("TOP", hold_ms))
                self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.IDLE_NAV)
                self.assertEqual(
                    scheduler.state_machine.session_counter,
                    initial_session + 1,
                )
                self.assertEqual(
                    scheduler.state_machine.state,
                    SystemState.NAV_RECORDING,
                )

    def test_top_hold_thresholds_fire_while_held_and_release_does_not_repeat(self):
        scheduler = make_navigation_scheduler(NavSubState.RECORDING)
        machine = scheduler.state_machine
        initial_session = machine.session_counter

        self.assertFalse(scheduler.update_button_state("TOP", True, 0))
        scheduler.update_button_state("TOP", True, 999)
        self.assertEqual(machine.nav_substate, NavSubState.RECORDING)
        self.assertTrue(scheduler.update_button_state("TOP", True, 1000))
        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertEqual(machine.session_counter, initial_session + 1)

        scheduler.update_button_state("TOP", True, 3999)
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)
        self.assertFalse(scheduler.update_button_state("TOP", True, 4000))
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)
        self.assertEqual(machine.session_counter, initial_session + 1)

        self.assertFalse(scheduler.update_button_state("TOP", False, 4100))
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)
        self.assertEqual(machine.session_counter, initial_session + 1)

    def test_bottom_long_threshold_fires_while_held_and_release_does_not_toggle_back(self):
        scheduler = make_navigation_scheduler(NavSubState.RECORDING)
        machine = scheduler.state_machine
        scheduler.update_button_state("BOTTOM", True, 100)
        scheduler.update_button_state("BOTTOM", True, 1599)
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 1600))
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertEqual(machine.nav_substate, NavSubState.RECORDING)

        scheduler.update_button_state("BOTTOM", False, 1650)
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        scheduler.update_button_state("BOTTOM", True, 2000)
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 3500))
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)
        self.assertEqual(machine.nav_substate, NavSubState.RECORDING)
        scheduler.update_button_state("BOTTOM", False, 3550)
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)

    def test_bottom_hold_reaches_power_off_after_menu_stage_without_repeating(self):
        scheduler = make_navigation_scheduler(NavSubState.RECORDING)
        machine = scheduler.state_machine
        initial_session = machine.session_counter
        scheduler.update_button_state("BOTTOM", True, 0)
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 1500))
        self.assertEqual(machine.state, SystemState.MAIN_MENU)
        self.assertFalse(scheduler.update_button_state("BOTTOM", True, 3999))
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 4000))
        self.assertEqual(machine.state, SystemState.POWER_OFF)
        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertEqual(machine.session_counter, initial_session + 1)
        self.assertFalse(scheduler.update_button_state("BOTTOM", False, 4100))
        self.assertEqual(machine.state, SystemState.POWER_OFF)

    def test_bottom_hold_skipping_menu_threshold_powers_off_without_menu_transition(self):
        scheduler = make_navigation_scheduler()
        machine = scheduler.state_machine
        scheduler.update_button_state("BOTTOM", True, 0)
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 4000))
        self.assertEqual(machine.state, SystemState.POWER_OFF)
        self.assertEqual(machine.prev_state, SystemState.NAV_RECORDING)
        self.assertFalse(scheduler.update_button_state("BOTTOM", False, 4100))
        self.assertEqual(machine.state, SystemState.POWER_OFF)

    def test_wake_threshold_fires_while_held_at_four_seconds(self):
        scheduler = make_navigation_scheduler()
        machine = scheduler.state_machine
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 4000))
        self.assertEqual(machine.state, SystemState.POWER_OFF)

        scheduler.update_button_state("BOTTOM", True, 5000)
        scheduler.update_button_state("BOTTOM", True, 8999)
        self.assertEqual(machine.state, SystemState.POWER_OFF)
        self.assertTrue(scheduler.update_button_state("BOTTOM", True, 9000))
        self.assertEqual(machine.state, SystemState.POWER_ON)
        scheduler.update_button_state("BOTTOM", False, 9010)
        self.assertEqual(machine.state, SystemState.POWER_ON)

    def test_short_action_is_dispatched_on_release_only(self):
        scheduler = make_navigation_scheduler()
        machine = scheduler.state_machine
        scheduler.update_button_state("TOP", True, 100)
        scheduler.update_button_state("TOP", True, 300)
        self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertTrue(scheduler.update_button_state("TOP", False, 350))
        self.assertEqual(machine.nav_substate, NavSubState.RECORDING)

    def test_bottom_power_off_saves_recording_and_wake_uses_four_seconds(self):
        class FakeRecorder:
            closed = False

            def close(self):
                self.closed = True

        scheduler = make_navigation_scheduler(NavSubState.PAUSED)
        recorder = FakeRecorder()
        scheduler.state_machine.gpx_recorder = recorder
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 4000))
        self.assertEqual(scheduler.state_machine.state, SystemState.POWER_OFF)
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertTrue(recorder.closed)

        self.assertFalse(scheduler.handle_button_press("TOP", 3000))
        self.assertFalse(scheduler.handle_button_press("TOP", 4000))
        self.assertFalse(scheduler.handle_button_press("BOTTOM", 3999))
        self.assertEqual(scheduler.state_machine.state, SystemState.POWER_OFF)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 4000))
        self.assertEqual(scheduler.state_machine.state, SystemState.POWER_ON)

    def test_bottom_routing_short_is_reserved_and_long_toggles_menu_and_navigation(self):
        scheduler = make_navigation_scheduler()
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 100))
        self.assertEqual(scheduler.state_machine.state, SystemState.NAV_RECORDING)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 1499))
        self.assertEqual(scheduler.state_machine.state, SystemState.NAV_RECORDING)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 1500))
        self.assertEqual(scheduler.state_machine.state, SystemState.MAIN_MENU)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 2000))
        self.assertEqual(scheduler.state_machine.state, SystemState.NAV_RECORDING)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 3999))
        self.assertEqual(scheduler.state_machine.state, SystemState.MAIN_MENU)

    def test_bottom_long_returns_from_settings_to_the_previous_active_screen(self):
        machine = NavigationStateMachine()
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.SETTINGS)
        scheduler = StepScheduler(state_machine=machine)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 1500))
        self.assertEqual(machine.state, SystemState.MAIN_MENU)

        machine.transition_to(SystemState.NAV_RECORDING)
        machine.transition_to(SystemState.SETTINGS)
        self.assertTrue(scheduler.handle_button_press("BOTTOM", 1500))
        self.assertEqual(machine.state, SystemState.NAV_RECORDING)

    def test_state_change_closes_overlay_and_restores_button_routing(self):
        scheduler = make_navigation_scheduler(NavSubState.RECORDING)
        scheduler.ui_controls.open_zoom_overlay()
        self.assertTrue(scheduler.handle_button_press("TOP", 1000))
        self.assertEqual(scheduler.ui_controls.active_overlay, OverlayType.NONE)
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.IDLE_NAV)
        self.assertTrue(scheduler.handle_button_press("TOP", 100))
        self.assertEqual(scheduler.state_machine.nav_substate, NavSubState.RECORDING)

    def test_external_system_state_change_closes_overlay_on_scheduler_step(self):
        scheduler = make_navigation_scheduler()
        scheduler.ui_controls.open_zoom_overlay()
        self.assertTrue(
            scheduler.state_machine.transition_to(SystemState.SETTINGS)
        )

        result = scheduler.run_step()
        self.assertEqual(result.system_state, SystemState.SETTINGS)
        self.assertEqual(result.snapshot.active_overlay, OverlayType.NONE)

    def test_button_events_are_blocked_in_power_on_and_power_off_threshold_is_independent_of_power_level(self):
        machine = NavigationStateMachine()
        scheduler = StepScheduler(state_machine=machine)
        self.assertFalse(scheduler.handle_button_press("TOP", 4000))
        self.assertFalse(scheduler.handle_button_press("BOTTOM", 1500))
        self.assertFalse(scheduler.handle_button_press("BOTTOM", 4000))
        self.assertEqual(machine.state, SystemState.POWER_ON)

        for power_level in (PowerLevel.LOW_POWER, PowerLevel.SAFE_MODE):
            scheduler = make_navigation_scheduler()
            scheduler.state_machine.power_level = power_level
            self.assertTrue(scheduler.handle_button_press("BOTTOM", 4000))
            self.assertEqual(scheduler.state_machine.state, SystemState.POWER_OFF)

    def test_power_off_saves_active_recording_from_menu_settings_and_error(self):
        class FakeRecorder:
            closed = False

            def close(self):
                self.closed = True

        for target_state in (
            SystemState.MAIN_MENU,
            SystemState.SETTINGS,
            SystemState.ERROR,
        ):
            with self.subTest(target_state=target_state):
                scheduler = make_navigation_scheduler(NavSubState.RECORDING)
                machine = scheduler.state_machine
                if target_state == SystemState.MAIN_MENU:
                    machine.transition_to(SystemState.MAIN_MENU)
                elif target_state == SystemState.SETTINGS:
                    machine.transition_to(SystemState.SETTINGS)
                else:
                    machine.trigger_error("test")
                recorder = FakeRecorder()
                machine.gpx_recorder = recorder

                self.assertTrue(scheduler.handle_button_press("BOTTOM", 4000))
                self.assertEqual(machine.state, SystemState.POWER_OFF)
                self.assertEqual(machine.nav_substate, NavSubState.IDLE_NAV)
                self.assertTrue(recorder.closed)

    def test_demo_recreates_full_window_on_wake_and_controller_window_on_power_off(self):
        pygame_module = SimpleNamespace(
            display=SimpleNamespace(
                quit=Mock(),
                init=Mock(),
                set_mode=Mock(side_effect=["controller", "display"]),
            )
        )
        renderer = SimpleNamespace(width=368, height=448)

        screen, controller_window = _sync_power_window(
            pygame_module,
            renderer,
            SystemState.POWER_OFF,
            False,
        )
        self.assertEqual(screen, "controller")
        self.assertTrue(controller_window)
        self.assertEqual(pygame_module.display.set_mode.call_args.args[0], (320, 160))

        screen, controller_window = _sync_power_window(
            pygame_module,
            renderer,
            SystemState.POWER_ON,
            controller_window,
        )
        self.assertEqual(screen, "display")
        self.assertFalse(controller_window)
        self.assertEqual(pygame_module.display.set_mode.call_args.args[0], (368, 448))
        self.assertEqual(pygame_module.display.quit.call_count, 2)
        self.assertEqual(pygame_module.display.init.call_count, 2)

    def test_wake_from_controller_window_boots_directly_into_navigation(self):
        machine = NavigationStateMachine(boot_duration_sec=1.0)
        machine.transition_to(SystemState.MAIN_MENU)
        machine.transition_to(SystemState.POWER_OFF)
        scheduler = StepScheduler(state_machine=machine)

        self.assertTrue(scheduler.handle_button_press("BOTTOM", 4000))
        self.assertEqual(machine.state, SystemState.POWER_ON)
        result = scheduler.run_step(dt_sec=1.0)
        self.assertEqual(result.system_state, SystemState.NAV_RECORDING)

    def test_user_tap_close_resets_overlay_drag_and_timer(self):
        scheduler = make_navigation_scheduler()
        controls = scheduler.ui_controls
        controls.open_zoom_overlay()
        controls.handle_pointer_down((336, 140))
        self.assertTrue(controls.close_overlay(CloseOverlayReason.USER_TAP))
        self.assertEqual(controls.active_overlay, OverlayType.NONE)
        self.assertFalse(controls.handle_pointer_move((336, 170)))


if __name__ == "__main__":
    unittest.main()
