"""Deterministic navigation scheduler skeleton for replaying and rendering a route."""

from dataclasses import dataclass, replace
import math
from pathlib import Path
from typing import Iterable

try:
    from . import nav_core
    from .Render_display import DisplayFrame, DisplayRenderer
    from .comm_and_io import (
        MapOrientation,
        NavSolutionGuard,
        NavTickInput,
        RenderSnapshot,
        RouteStatus,
        SettingKey,
        UiEvent,
        UiEventType,
        capture_solution_snapshot,
        clock_hhmm_from_timestamp,
        load_track_points,
        point_dict_to_gps_sample,
        route_ui_event,
    )
    from .state_machine import NavigationStateMachine, NavSubState, SystemState
    from .ui_controls import HudControl, UiControlAction, UiControls
except ImportError:
    import nav_core
    from Render_display import DisplayFrame, DisplayRenderer
    from comm_and_io import (
        MapOrientation,
        NavSolutionGuard,
        NavTickInput,
        RenderSnapshot,
        RouteStatus,
        SettingKey,
        UiEvent,
        UiEventType,
        capture_solution_snapshot,
        clock_hhmm_from_timestamp,
        load_track_points,
        point_dict_to_gps_sample,
        route_ui_event,
    )
    from state_machine import NavigationStateMachine, NavSubState, SystemState
    from ui_controls import HudControl, UiControlAction, UiControls


FALLBACK_ROUTE_POINTS = (
    {"lat": 47.0000, "lon": 8.0000, "ele": 400.0, "speed_mps": 4.0, "bearing_deg": 45.0},
    {"lat": 47.0003, "lon": 8.0003, "ele": 402.0, "speed_mps": 4.2, "bearing_deg": 45.0},
    {"lat": 47.0006, "lon": 8.0006, "ele": 404.0, "speed_mps": 4.0, "bearing_deg": 45.0},
)


@dataclass(frozen=True)
class StepResult:
    sim_time_sec: float
    system_state: SystemState
    route_index: int
    solution: nav_core.NavSolution
    snapshot: RenderSnapshot
    frame: DisplayFrame


class StepScheduler:
    """A no-clock scheduler; all progress is driven explicitly by ``run_step``."""

    def __init__(
        self,
        route_path: Path | str | None = None,
        *,
        route_points: Iterable[dict] | None = None,
        navigation_engine: nav_core.NavigationEngine | None = None,
        state_machine: NavigationStateMachine | None = None,
        renderer: DisplayRenderer | None = None,
        boot_duration_sec: float = 1.0,
        zoom_level: int = 14,
    ):
        if route_points is not None:
            self.route_points = tuple(dict(point) for point in route_points)
        elif route_path is not None:
            self.route_points = tuple(load_track_points(route_path))
        else:
            self.route_points = tuple(dict(point) for point in FALLBACK_ROUTE_POINTS)
        if not self.route_points:
            raise ValueError("The route must contain at least one GPS point")

        self.navigation_engine = navigation_engine or nav_core.NavigationEngine()
        self.state_machine = state_machine or NavigationStateMachine(
            boot_duration_sec=boot_duration_sec,
        )
        self._last_ui_state = (
            self.state_machine.state,
            self.state_machine.nav_substate,
        )
        self.map_orientation = MapOrientation.HEAD_UP
        self.sim_time_sec = 0.0
        self._clock_track_index: int | None = None
        self._clock_anchor_sim_sec = 0.0
        self.ui_controls = UiControls(
            zoom_level,
            brightness_pct=self.state_machine.user_brightness_pct,
        )
        self.route_index = -1
        self.solution_guard = NavSolutionGuard()
        self._fallback_snapshot: RenderSnapshot | None = None
        self.renderer = renderer or DisplayRenderer()
        self.renderer.set_orientation_toggle_handler(self.recenter_or_toggle_orientation)
        self.renderer.set_settings_toggle_handler(self.toggle_settings)
        self.page = "MAP"
        self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)

    def set_map_orientation(self, orientation: MapOrientation | str) -> MapOrientation:
        self.map_orientation = (
            orientation if isinstance(orientation, MapOrientation) else MapOrientation(orientation)
        )
        self.navigation_engine.set_map_orientation(self.map_orientation)
        self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
        return self.map_orientation

    def toggle_map_orientation(self) -> MapOrientation:
        self.map_orientation = self.navigation_engine.toggle_map_orientation()
        self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
        return self.map_orientation

    def recenter_or_toggle_orientation(self) -> bool:
        if self.state_machine.pan_active:
            return self.handle_ui_event(UiEventType.MAP_RECENTER)
        return self.handle_ui_event(UiEventType.TOGGLE_MAP_ORIENTATION)

    def _refresh_zoom_anchor_context(self, solution: nav_core.NavSolution) -> None:
        self.ui_controls.set_zoom_anchor_context(
            latitude=solution.lat,
            longitude=solution.lon,
            pan_offset_px=tuple(self.state_machine.pan_offset_px),
            pan_active=self.state_machine.pan_active,
            map_orientation=self.map_orientation,
            active_map_angle=solution.heading_deg,
            screen_width=self.renderer.width,
            update_pan=self._set_anchored_zoom_pan,
        )

    def _set_anchored_zoom_pan(
        self,
        pan_offset_px: tuple[float, float],
        pan_active: bool,
    ) -> bool:
        return self.handle_ui_event(
            UiEventType.SET_MAP_PAN,
            {
                "pan_offset_px": pan_offset_px,
                "pan_active": pan_active,
            },
        )

    def handle_display_click(self, position: tuple[int, int]) -> bool:
        if self.state_machine.state == SystemState.MAIN_MENU:
            self.handle_ui_pointer_down(position)
            return self.handle_ui_pointer_up()
        return self.renderer.handle_click(position)

    def toggle_settings(self) -> bool:
        event_type = (
            UiEventType.CLOSE_SETTINGS
            if self.state_machine.state == SystemState.SETTINGS
            else UiEventType.OPEN_SETTINGS
        )
        return self.handle_ui_event(event_type)

    def handle_ui_event(
        self,
        event_type: UiEventType,
        payload: dict | None = None,
        *,
        timestamp_ms: int | None = None,
    ) -> bool:
        if not isinstance(event_type, UiEventType):
            raise ValueError("event_type must be a UiEventType")
        event_payload = {} if payload is None else dict(payload)
        if timestamp_ms is None:
            timestamp_ms = max(1, int(round(self.sim_time_sec * 1000)))
        if isinstance(timestamp_ms, bool) or not isinstance(timestamp_ms, int) or timestamp_ms < 0:
            raise ValueError("timestamp_ms must be a non-negative integer")
        timestamp_ms = max(1, timestamp_ms)
        if event_type in (
            UiEventType.SELECT_MAIN_MENU_CARD,
            UiEventType.ACTIVATE_MAIN_MENU_CARD,
            UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS,
        ):
            handled = self.ui_controls.handle_main_menu_event(
                event_type, event_payload, self.state_machine, timestamp_ms
            )
            self._sync_control_state()
            self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
            return handled
        if event_type in (
            UiEventType.MAP_RECENTER,
            UiEventType.OPEN_SETTINGS,
            UiEventType.CLOSE_SETTINGS,
            UiEventType.TOGGLE_MAP_ORIENTATION,
        ):
            event_payload.setdefault("timestamp_ms", timestamp_ms)

        current_state = self.state_machine.state.value
        if (
            event_type
            in (
                UiEventType.MAP_PAN_DELTA,
                UiEventType.MAP_RECENTER,
                UiEventType.SET_MAP_PAN,
            )
            and self.state_machine.state == SystemState.NAV_RECORDING
        ):
            current_state = self.state_machine.nav_substate.value
        route = route_ui_event(
            UiEvent(event_type, timestamp_ms=timestamp_ms, payload=event_payload),
            current_state=current_state,
        )
        if route.status == RouteStatus.IGNORED:
            return False
        if not route.routed or route.command_type is None:
            raise ValueError(f"Invalid UI event: {route.reason}")

        previous_state = self.state_machine.state
        previous_nav_substate = self.state_machine.nav_substate
        routed_payload = dict(route.payload or {})
        if route.command_type == "PAN":
            handled = self.state_machine.handle_event("PAN", routed_payload)
        elif route.command_type == "RECENTER":
            handled = self.state_machine.handle_event("RECENTER", routed_payload)
        elif route.command_type == "SET_MAP_PAN":
            handled = self.state_machine.handle_event("SET_MAP_PAN", routed_payload)
        elif route.command_type in ("OPEN_SETTINGS", "CLOSE_SETTINGS"):
            handled = self.state_machine.handle_event(route.command_type, routed_payload)
        elif route.command_type == "SELECT_SETTING":
            self.ui_controls.select_setting(routed_payload["setting"])
            handled = True
        elif route.command_type == "SET_ZOOM_LEVEL":
            self.ui_controls.set_zoom_level(routed_payload["zoom"])
            handled = True
        elif route.command_type == "ADJUST_SETTING":
            setting = routed_payload["setting"]
            delta = routed_payload["delta"]
            if setting == SettingKey.BRIGHTNESS:
                handled = self.state_machine.handle_event(
                    "ADJUST_BRIGHTNESS",
                    {"delta": delta},
                )
                self.ui_controls.sync_user_brightness_pct(
                    self.state_machine.user_brightness_pct
                )
            elif setting == SettingKey.ZOOM:
                self.ui_controls.adjust_zoom_level(delta)
                handled = True
            else:
                self.toggle_map_orientation()
                handled = True
        elif route.command_type == "TOGGLE_MAP_ORIENTATION":
            handled = self.toggle_map_orientation() is not None
        else:
            handled = self.state_machine.handle_event(
                route.command_type,
                routed_payload,
            )
        if not handled:
            return False
        if (
            self.state_machine.state != previous_state
            or self.state_machine.nav_substate != previous_nav_substate
        ):
            self._sync_control_state()
        self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
        return True

    def handle_button_press(self, button: str, duration_ms: int) -> bool:
        handled = self.ui_controls.handle_button_press(
            button,
            duration_ms,
            self.state_machine,
            point_idx=self.route_index if self.route_index >= 0 else None,
        )
        self._sync_control_state()
        self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
        return handled

    def update_button_state(
        self,
        button: str,
        pressed: bool,
        timestamp_ms: int,
    ) -> bool:
        handled = self.ui_controls.update_button_state(
            button,
            pressed,
            timestamp_ms,
            self.state_machine,
            point_idx=self.route_index if self.route_index >= 0 else None,
        )
        self._sync_control_state()
        self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
        return handled

    def _sync_control_state(self) -> None:
        current_state = (
            self.state_machine.state,
            self.state_machine.nav_substate,
        )
        if current_state != self._last_ui_state:
            self.ui_controls.reset_pointer_gesture()
            self._last_ui_state = current_state

    def handle_ui_pointer_down(
        self,
        position: tuple[int, int],
        timestamp_ms: int | None = None,
    ) -> UiControlAction:
        pointer_time = self._pointer_timestamp_ms(timestamp_ms)
        if self.state_machine.state == SystemState.MAIN_MENU:
            self.ui_controls.begin_main_menu_pointer(position)
            return UiControlAction.HANDLED
        navigation_active = self.state_machine.state == SystemState.NAV_RECORDING
        control = self.ui_controls.begin_hud_pointer(
            position, page=self.page, navigation_active=navigation_active, timestamp_ms=pointer_time,
            pan_offset_px=tuple(self.state_machine.pan_offset_px),
            pan_active=self.state_machine.pan_active,
        )
        if control in (HudControl.ZOOM_IN, HudControl.ZOOM_OUT):
            self.ui_controls.adjust_zoom_level(1 if control == HudControl.ZOOM_IN else -1)
            self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
            return UiControlAction.HANDLED
        if control == HudControl.RECENTER:
            self.recenter_or_toggle_orientation()
            return UiControlAction.HANDLED
        if control == HudControl.SETTINGS:
            return UiControlAction.HANDLED
        if control == HudControl.RECORD:
            return UiControlAction.HANDLED
        if navigation_active and self.page == "STATS":
            return UiControlAction.MAP_DRAG

        if self.state_machine.state == SystemState.SETTINGS:
            adjustment = self.ui_controls.setting_adjustment_at(position)
            if adjustment is not None:
                setting, delta = adjustment
                self.handle_ui_event(
                    UiEventType.SELECT_SETTING,
                    {"setting": setting},
                )
                self.handle_ui_event(
                    UiEventType.ADJUST_SETTING,
                    {"setting": setting, "delta": delta},
                )
                return UiControlAction.HANDLED
            setting = self.ui_controls.setting_at(position)
            if setting is not None:
                self.handle_ui_event(
                    UiEventType.SELECT_SETTING,
                    {"setting": setting},
                )
                return UiControlAction.HANDLED

        if self.state_machine.state == SystemState.NAV_RECORDING:
            if self.ui_controls.begin_map_drag(
                position,
                self.state_machine.nav_substate.value,
                pointer_time,
            ):
                return UiControlAction.MAP_DRAG
        return UiControlAction.UNHANDLED

    def handle_ui_pointer_move(self, position: tuple[int, int]) -> bool:
        if self.ui_controls.update_main_menu_pointer(position):
            return True
        if self.ui_controls.update_hud_pointer(position, self.page):
            return True
        delta = self.ui_controls.update_map_drag(position)
        if delta is None:
            return False
        return self.handle_ui_event(
            UiEventType.MAP_PAN_DELTA,
            {"dx_px": delta[0], "dy_px": delta[1]},
        )

    def handle_ui_pointer_up(self, timestamp_ms: int | None = None) -> bool:
        pointer_time = self._pointer_timestamp_ms(timestamp_ms)
        menu_result = self.ui_controls.finish_main_menu_pointer(self.state_machine, pointer_time)
        if menu_result is not None:
            self._sync_control_state()
            self._refresh_zoom_anchor_context(self.navigation_engine.last_solution)
            return menu_result
        gesture = self.ui_controls.finish_hud_pointer(pointer_time, self.page)
        if gesture.record_duration_ms is not None:
            return self.handle_button_press("TOP", gesture.record_duration_ms)
        if gesture.page is not None:
            if gesture.restore_pan is not None:
                pan, pan_active = gesture.restore_pan
                self.handle_ui_event(UiEventType.SET_MAP_PAN, {"pan_offset_px": pan, "pan_active": pan_active})
            self.page = gesture.page
            return True
        if gesture.pan_delta is not None:
            return self.handle_ui_event(
                UiEventType.MAP_PAN_DELTA,
                {"dx_px": gesture.pan_delta[0], "dy_px": gesture.pan_delta[1]},
            )
        if gesture.consumed:
            return False
        if self.ui_controls.handle_pointer_up(pointer_time):
            return self.handle_ui_event(
                UiEventType.MAP_RECENTER,
                timestamp_ms=pointer_time,
            )
        return False

    def update_record_control(self, timestamp_ms: int) -> bool:
        duration = self.ui_controls.update_record_control(self._pointer_timestamp_ms(timestamp_ms))
        return duration is not None and self.handle_button_press("TOP", duration)

    def _pointer_timestamp_ms(self, timestamp_ms: int | None) -> int:
        if timestamp_ms is None:
            return max(0, int(round(self.sim_time_sec * 1000)))
        if (
            isinstance(timestamp_ms, bool)
            or not isinstance(timestamp_ms, int)
            or timestamp_ms < 0
        ):
            raise ValueError("timestamp_ms must be a non-negative integer")
        return timestamp_ms

    def _advance_system_state(self, dt_sec: float) -> None:
        was_booting = self.state_machine.state == SystemState.POWER_ON
        if was_booting:
            self.state_machine.update(dt_sec)
        else:
            self.state_machine.advance_recording_time(dt_sec)

    def _next_route_sample(self, sim_time_sec: float):
        if self.route_index < len(self.route_points) - 1:
            self.route_index += 1
        point = self.route_points[self.route_index]
        return point_dict_to_gps_sample(
            point,
            source="GPX",
            seq=self.route_index + 1,
            timestamp_sec=sim_time_sec,
        )

    def run_step(
        self,
        dt_sec: float = 1.0,
        *,
        sim_time_sec: float | None = None,
        toggle_orientation: bool = False,
        cycle_recording: bool = False,
        map_orientation: MapOrientation | str | None = None,
    ) -> StepResult:
        """Advance one frame and apply requested state transitions before snapshot capture."""
        if isinstance(dt_sec, bool) or not isinstance(dt_sec, (int, float)):
            raise ValueError("dt_sec must be a finite positive number")
        dt_sec = float(dt_sec)
        if not math.isfinite(dt_sec) or dt_sec <= 0.0:
            raise ValueError("dt_sec must be a finite positive number")
        if toggle_orientation and map_orientation is not None:
            raise ValueError("Specify either toggle_orientation or map_orientation, not both")

        next_sim_time = (
            self.sim_time_sec + dt_sec
            if sim_time_sec is None
            else float(sim_time_sec)
        )
        if (
            not math.isfinite(next_sim_time)
            or next_sim_time < self.sim_time_sec
        ):
            raise ValueError("sim_time_sec must be finite and non-decreasing")
        self.sim_time_sec = next_sim_time
        self.ui_controls.advance_time(self.sim_time_sec)

        if toggle_orientation:
            self.toggle_map_orientation()
        elif map_orientation is not None:
            self.set_map_orientation(map_orientation)

        self._advance_system_state(dt_sec)
        self._sync_control_state()
        self.ui_controls.sync_user_brightness_pct(
            self.state_machine.user_brightness_pct
        )
        if self.route_index >= 0 or self.state_machine.state == SystemState.NAV_RECORDING:
            sample = self._next_route_sample(self.sim_time_sec)
        else:
            sample = point_dict_to_gps_sample(
                self.route_points[0], source="GPX", seq=1, timestamp_sec=self.sim_time_sec
            )
        clock_index = max(0, self.route_index)
        if clock_index != self._clock_track_index:
            self._clock_track_index = clock_index
            self._clock_anchor_sim_sec = self.sim_time_sec
        clock_hhmm = clock_hhmm_from_timestamp(
            self.route_points[clock_index].get("time"),
            elapsed_sec=self.sim_time_sec - self._clock_anchor_sim_sec,
        )
        if clock_hhmm is None:
            clock_hhmm = clock_hhmm_from_timestamp(sample.timestamp_sec)
        if cycle_recording:
            self.state_machine.handle_event(
                "CYCLE_RECORDING",
                {"point_idx": self.route_index},
            )
            self._sync_control_state()
        tick = NavTickInput(
            dt_sec=dt_sec,
            sim_time_sec=self.sim_time_sec,
            gps_samples=(sample,),
            map_orientation=self.map_orientation,
            zoom_level=self.ui_controls.zoom_level,
            pan_offset_px=tuple(self.state_machine.pan_offset_px),
            pan_active=self.state_machine.pan_active,
            viewport_width=self.renderer.width,
        )
        solution = self.navigation_engine.step(tick)
        self._refresh_zoom_anchor_context(solution)
        if self.state_machine.nav_substate == NavSubState.RECORDING:
            self.state_machine.on_new_track_sample(self.route_index)

        snapshot = capture_solution_snapshot(
            solution,
            guard=self.solution_guard,
            fallback_snapshot=self._fallback_snapshot,
            state=self.state_machine.state.value,
            batt_pct=self.state_machine.battery_pct,
            charger_connected=self.state_machine.charger_connected,
            power_level=self.state_machine.power_level.value,
            main_menu_selection=self.ui_controls.main_menu_selection,
            clock_hhmm=clock_hhmm,
            map_orientation=self.map_orientation,
            rec_state=self.state_machine.nav_substate.value,
            recording_elapsed_sec=self.state_machine.recording_elapsed_sec,
            brightness_pct=self.state_machine.brightness_pct,
            zoom=self.ui_controls.zoom_level,
            active_overlay=self.ui_controls.active_overlay,
            pan_active=self.state_machine.pan_active,
            pan_offset_px=tuple(self.state_machine.pan_offset_px),
            settings_selection=self.ui_controls.settings_selection,
        )
        snapshot = replace(
            snapshot,
            state=self.state_machine.state.value,
            rec_state=self.state_machine.nav_substate.value,
            recording_elapsed_sec=self.state_machine.recording_elapsed_sec,
            page=self.page,
            batt_pct=round(self.state_machine.battery_pct),
            charger_connected=self.state_machine.charger_connected,
            power_level=self.state_machine.power_level.value,
            brightness_pct=self.state_machine.brightness_pct,
            main_menu_selection=self.ui_controls.main_menu_selection,
            clock_hhmm=clock_hhmm,
            boot_progress=max(0.0, min(1.0, self.state_machine.boot_elapsed_sec / self.state_machine.boot_duration_sec))
            if self.state_machine.boot_duration_sec > 0 else 1.0,
        )
        self._fallback_snapshot = snapshot
        frame = self.renderer.render(
            snapshot,
            route_points=self.route_points,
            active_tiles=solution.active_tiles,
        )
        return StepResult(
            sim_time_sec=self.sim_time_sec,
            system_state=self.state_machine.state,
            route_index=self.route_index,
            solution=solution,
            snapshot=snapshot,
            frame=frame,
        )


def run_e2e_route(
    route_path: Path | str | None = None,
    *,
    steps: int,
    dt_sec: float = 1.0,
    scheduler: StepScheduler | None = None,
) -> list[StepResult]:
    """Run a bounded deterministic route replay and return every rendered frame."""
    if isinstance(steps, bool) or not isinstance(steps, int) or steps < 0:
        raise ValueError("steps must be a non-negative integer")
    runner = scheduler or StepScheduler(route_path)
    return [runner.run_step(dt_sec) for _ in range(steps)]
