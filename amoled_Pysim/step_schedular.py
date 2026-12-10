"""Deterministic navigation scheduler skeleton for replaying and rendering a route."""

from dataclasses import dataclass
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
        CloseOverlayReason,
        OverlayType,
        RenderSnapshot,
        capture_solution_snapshot,
        load_track_points,
        point_dict_to_gps_sample,
    )
    from .state_machine import NavigationStateMachine, NavSubState, SystemState
    from .ui_controls import UiControlAction, UiControls
except ImportError:
    import nav_core
    from Render_display import DisplayFrame, DisplayRenderer
    from comm_and_io import (
        MapOrientation,
        NavSolutionGuard,
        NavTickInput,
        CloseOverlayReason,
        OverlayType,
        RenderSnapshot,
        capture_solution_snapshot,
        load_track_points,
        point_dict_to_gps_sample,
    )
    from state_machine import NavigationStateMachine, NavSubState, SystemState
    from ui_controls import UiControlAction, UiControls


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
        self.ui_controls = UiControls(
            zoom_level,
            brightness_pct=self.state_machine.user_brightness_pct,
        )
        self.route_index = -1
        self.solution_guard = NavSolutionGuard()
        self._fallback_snapshot: RenderSnapshot | None = None
        self.renderer = renderer or DisplayRenderer()
        self.renderer.set_orientation_toggle_handler(self.toggle_map_orientation)

    def set_map_orientation(self, orientation: MapOrientation | str) -> MapOrientation:
        self.map_orientation = (
            orientation if isinstance(orientation, MapOrientation) else MapOrientation(orientation)
        )
        self.navigation_engine.set_map_orientation(self.map_orientation)
        return self.map_orientation

    def toggle_map_orientation(self) -> MapOrientation:
        self.map_orientation = self.navigation_engine.toggle_map_orientation()
        return self.map_orientation

    def handle_display_click(self, position: tuple[int, int]) -> bool:
        return self.renderer.handle_click(position)

    def step_active_overlay(self, delta: int) -> int | None:
        brightness_overlay_open = self.ui_controls.active_overlay == OverlayType.BRIGHTNESS
        previous_brightness = self.ui_controls.brightness_pct
        result = self.ui_controls.step_active_overlay(delta)
        self._commit_ui_brightness(
            previous_brightness,
            force=brightness_overlay_open,
        )
        return result

    def handle_button_press(self, button: str, duration_ms: int) -> bool:
        handled = self.ui_controls.handle_button_press(
            button,
            duration_ms,
            self.state_machine,
            point_idx=self.route_index if self.route_index >= 0 else None,
        )
        self._last_ui_state = (
            self.state_machine.state,
            self.state_machine.nav_substate,
        )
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
        self._close_overlay_on_control_state_change()
        return handled

    def _close_overlay_on_control_state_change(self) -> None:
        current_state = (
            self.state_machine.state,
            self.state_machine.nav_substate,
        )
        if current_state != self._last_ui_state:
            self.ui_controls.close_overlay(CloseOverlayReason.STATE_CHANGE)
            self._last_ui_state = current_state

    def handle_ui_pointer_down(
        self,
        position: tuple[int, int],
    ) -> UiControlAction:
        previous_brightness = self.ui_controls.brightness_pct
        action = self.ui_controls.handle_pointer_down(position)
        self._commit_ui_brightness(
            previous_brightness,
            force=action == UiControlAction.SLIDER_DRAG
            and self.ui_controls.active_overlay == OverlayType.BRIGHTNESS,
        )
        return action

    def handle_ui_pointer_move(self, position: tuple[int, int]) -> bool:
        previous_brightness = self.ui_controls.brightness_pct
        handled = self.ui_controls.handle_pointer_move(position)
        self._commit_ui_brightness(
            previous_brightness,
            force=handled
            and self.ui_controls.active_overlay == OverlayType.BRIGHTNESS,
        )
        return handled

    def _commit_ui_brightness(
        self,
        previous_brightness: int,
        *,
        force: bool = False,
    ) -> None:
        brightness_pct = self.ui_controls.brightness_pct
        if brightness_pct == previous_brightness and not force:
            return
        if not self.state_machine.handle_event(
            "SET_BRIGHTNESS_PCT",
            {"pct": brightness_pct},
        ):
            raise ValueError(f"Unable to apply brightness setting: {brightness_pct}")
        self.ui_controls.sync_user_brightness_pct(
            self.state_machine.user_brightness_pct
        )

    def _advance_system_state(self, dt_sec: float) -> None:
        if self.state_machine.state == SystemState.POWER_ON:
            self.state_machine.update(dt_sec)
        if self.state_machine.state == SystemState.MAIN_MENU:
            self.state_machine.transition_to(
                SystemState.NAV_RECORDING,
                "E2E route scheduler startup",
            )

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
        self._close_overlay_on_control_state_change()
        self.ui_controls.sync_user_brightness_pct(
            self.state_machine.user_brightness_pct
        )
        sample = self._next_route_sample(self.sim_time_sec)
        if cycle_recording:
            self.state_machine.handle_event(
                "CYCLE_RECORDING",
                {"point_idx": self.route_index},
            )
            self._close_overlay_on_control_state_change()
        tick = NavTickInput(
            dt_sec=dt_sec,
            sim_time_sec=self.sim_time_sec,
            gps_samples=(sample,),
            map_orientation=self.map_orientation,
            zoom_level=self.ui_controls.zoom_level,
            pan_offset_px=tuple(self.state_machine.pan_offset_px),
        )
        solution = self.navigation_engine.step(tick)
        if self.state_machine.nav_substate == NavSubState.RECORDING:
            self.state_machine.on_new_track_sample(self.route_index)

        snapshot = capture_solution_snapshot(
            solution,
            guard=self.solution_guard,
            fallback_snapshot=self._fallback_snapshot,
            state=self.state_machine.state.value,
            batt_pct=100,
            map_orientation=self.map_orientation,
            rec_state=self.state_machine.nav_substate.value,
            brightness_pct=self.state_machine.brightness_pct,
            zoom=self.ui_controls.zoom_level,
            active_overlay=self.ui_controls.active_overlay,
            pan_active=self.state_machine.pan_active,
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
