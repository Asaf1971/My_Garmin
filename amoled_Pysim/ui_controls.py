"""Validated zoom and overlay controls for the deterministic UI scheduler."""

import math
from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING, Callable

try:
    from . import nav_core
    from .comm_and_io import (
        BRIGHTNESS_LEVELS_PCT,
        BRIGHTNESS_MAX_PCT,
        BRIGHTNESS_MIN_PCT,
        BOTTOM_LONG_PRESS_MIN_MS,
        BOTTOM_SHORT_MAX_MS,
        BOTTOM_SHORT_MIN_MS,
        DEFAULT_OVERLAY_TIMEOUT_MS,
        MAP_ACTIVE_STATES,
        MapOrientation,
        POWER_ON_HOLD_MIN_MS,
        POWER_OFF_HOLD_MIN_MS,
        TOP_SHORT_MAX_MS,
        TOP_SHORT_MIN_MS,
        TOP_STOP_LONG_MIN_MS,
        CloseOverlayReason,
        OverlayType,
        SettingKey,
        UiEvent,
        UiEventType,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
        guard_ui_event,
        route_ui_event,
    )
except ImportError:
    import nav_core
    from comm_and_io import (
        BRIGHTNESS_LEVELS_PCT,
        BRIGHTNESS_MAX_PCT,
        BRIGHTNESS_MIN_PCT,
        BOTTOM_LONG_PRESS_MIN_MS,
        BOTTOM_SHORT_MAX_MS,
        BOTTOM_SHORT_MIN_MS,
        DEFAULT_OVERLAY_TIMEOUT_MS,
        MAP_ACTIVE_STATES,
        MapOrientation,
        POWER_ON_HOLD_MIN_MS,
        POWER_OFF_HOLD_MIN_MS,
        TOP_SHORT_MAX_MS,
        TOP_SHORT_MIN_MS,
        TOP_STOP_LONG_MIN_MS,
        CloseOverlayReason,
        OverlayType,
        SettingKey,
        UiEvent,
        UiEventType,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
        guard_ui_event,
        route_ui_event,
    )

from display import IMOLED_disp

if TYPE_CHECKING:
    try:
        from .state_machine import NavigationStateMachine
    except ImportError:
        from state_machine import NavigationStateMachine


class UiControlAction(str, Enum):
    UNHANDLED = "UNHANDLED"
    HANDLED = "HANDLED"
    SLIDER_DRAG = "SLIDER_DRAG"
    MAP_DRAG = "MAP_DRAG"


@dataclass
class _ButtonHoldState:
    started_at_ms: int
    stage_one_triggered: bool = False
    stage_two_triggered: bool = False
    long_action_triggered: bool = False


@dataclass
class _PointerGesture:
    start_position: tuple[int, int]
    last_pan_position: tuple[int, int]
    started_at_ms: int
    center_tap_candidate: bool
    second_tap_candidate: bool
    max_displacement_px: float = 0.0
    pan_started: bool = False


@dataclass(frozen=True)
class _ZoomAnchorContext:
    latitude: float
    longitude: float
    pan_offset_px: tuple[float, float]
    pan_active: bool
    heading_up: bool
    active_map_angle: float
    screen_width: int
    update_pan: Callable[[tuple[float, float], bool], bool]


MAP_RECENTER_TAP_BOUNDS = (134, 174, 234, 274)
MAP_PAN_GESTURE_BOUNDS = (45, 40, 323, 390)
POINTER_DRAG_THRESHOLD_PX = 12.0
DOUBLE_TAP_TIMEOUT_MS = 300


def zoom_level_to_slider_y(zoom_level: int) -> int:
    if isinstance(zoom_level, bool) or not isinstance(zoom_level, int):
        raise ValueError("zoom_level must be an integer")
    _, track_y0, _, track_y1 = IMOLED_disp.ZOOM_SLIDER_TRACK_BOUNDS
    level = max(ZOOM_MIN_LEVEL, min(ZOOM_MAX_LEVEL, zoom_level))
    return round(
        track_y1
        - (level - ZOOM_MIN_LEVEL)
        * (track_y1 - track_y0)
        / (ZOOM_MAX_LEVEL - ZOOM_MIN_LEVEL)
    )


def zoom_level_from_slider_y(y: int) -> int:
    if isinstance(y, bool) or not isinstance(y, int):
        raise ValueError("slider y-coordinate must be an integer")
    _, track_y0, _, track_y1 = IMOLED_disp.ZOOM_SLIDER_TRACK_BOUNDS
    clamped_y = max(track_y0, min(track_y1, y))
    return ZOOM_MIN_LEVEL + round(
        (track_y1 - clamped_y)
        * (ZOOM_MAX_LEVEL - ZOOM_MIN_LEVEL)
        / (track_y1 - track_y0)
    )


def brightness_pct_to_slider_y(brightness_pct: int) -> int:
    if isinstance(brightness_pct, bool) or not isinstance(brightness_pct, int):
        raise ValueError("brightness_pct must be an integer")
    _, track_y0, _, track_y1 = IMOLED_disp.BRIGHTNESS_SLIDER_TRACK_BOUNDS
    pct = max(BRIGHTNESS_MIN_PCT, min(BRIGHTNESS_MAX_PCT, brightness_pct))
    return round(
        track_y1
        - (pct - BRIGHTNESS_MIN_PCT)
        * (track_y1 - track_y0)
        / (BRIGHTNESS_MAX_PCT - BRIGHTNESS_MIN_PCT)
    )


def brightness_pct_from_slider_y(y: int) -> int:
    if isinstance(y, bool) or not isinstance(y, int):
        raise ValueError("slider y-coordinate must be an integer")
    _, track_y0, _, track_y1 = IMOLED_disp.BRIGHTNESS_SLIDER_TRACK_BOUNDS
    clamped_y = max(track_y0, min(track_y1, y))
    return BRIGHTNESS_MIN_PCT + round(
        (track_y1 - clamped_y)
        * (BRIGHTNESS_MAX_PCT - BRIGHTNESS_MIN_PCT)
        / (track_y1 - track_y0)
    )


class UiControls:
    """Own validated brightness/zoom controls and transient overlay state."""

    def __init__(self, zoom_level: int = 14, brightness_pct: int = 100) -> None:
        self._sim_time_sec = 0.0
        self.zoom_level = self._normalize_zoom_level(zoom_level)
        self.brightness_pct = self._normalize_brightness_pct(brightness_pct)
        self.active_overlay = OverlayType.NONE
        self._overlay_expires_at_sec: float | None = None
        self._slider_dragging = False
        self._pointer_gesture: _PointerGesture | None = None
        self._last_center_tap_at_ms: int | None = None
        self._zoom_anchor_context: _ZoomAnchorContext | None = None
        self._button_holds: dict[str, _ButtonHoldState] = {}
        self.settings_selection = SettingKey.BRIGHTNESS

    def _guard_event(
        self,
        event_type: UiEventType,
        payload: dict,
        *,
        current_state: str = "IDLE_NAV",
    ) -> UiEvent:
        event = UiEvent(
            event_type=event_type,
            timestamp_ms=max(0, int(round(self._sim_time_sec * 1000))),
            payload=payload,
        )
        guarded = guard_ui_event(event, current_state=current_state)
        if not guarded.accepted or guarded.event is None:
            raise ValueError(f"Invalid UI control event: {guarded.reason}")
        return guarded.event

    def _normalize_zoom_level(self, zoom_level: object) -> int:
        event = self._guard_event(
            UiEventType.SET_ZOOM_LEVEL,
            {"zoom": zoom_level},
        )
        return int(event.payload["zoom"])

    def _normalize_brightness_pct(self, brightness_pct: object) -> int:
        event = self._guard_event(
            UiEventType.SET_BRIGHTNESS_PCT,
            {"pct": brightness_pct},
        )
        return int(event.payload["pct"])

    def _validated_open_overlay_event(self, overlay: OverlayType) -> UiEvent:
        return self._guard_event(
            UiEventType.OPEN_OVERLAY,
            {
                "overlay": overlay,
                "timeout_ms": DEFAULT_OVERLAY_TIMEOUT_MS,
            },
        )

    def _set_overlay_expiration(self, event: UiEvent) -> None:
        self._overlay_expires_at_sec = (
            self._sim_time_sec + event.payload["timeout_ms"] / 1000.0
        )

    def _open_overlay(self, overlay: OverlayType) -> None:
        event = self._validated_open_overlay_event(overlay)
        self.active_overlay = event.payload["overlay"]
        self._set_overlay_expiration(event)

    def _refresh_overlay_timeout(self) -> None:
        event = self._validated_open_overlay_event(self.active_overlay)
        self._set_overlay_expiration(event)

    def open_zoom_overlay(self) -> None:
        self._open_overlay(OverlayType.ZOOM)

    def open_brightness_overlay(self) -> None:
        self._open_overlay(OverlayType.BRIGHTNESS)

    def close_overlay(self, reason: CloseOverlayReason) -> bool:
        if not isinstance(reason, CloseOverlayReason):
            raise ValueError("reason must be a CloseOverlayReason")
        if self.active_overlay == OverlayType.NONE:
            return False
        self._guard_event(
            UiEventType.CLOSE_OVERLAY,
            {"reason": reason},
        )
        self.active_overlay = OverlayType.NONE
        self._overlay_expires_at_sec = None
        self._slider_dragging = False
        self._pointer_gesture = None
        self._last_center_tap_at_ms = None
        return True

    def reset_pointer_gesture(self) -> None:
        self._pointer_gesture = None
        self._last_center_tap_at_ms = None
        self._slider_dragging = False

    def sync_user_brightness_pct(self, brightness_pct: int) -> None:
        self.brightness_pct = self._normalize_brightness_pct(brightness_pct)

    def set_zoom_anchor_context(
        self,
        *,
        latitude: float,
        longitude: float,
        pan_offset_px: tuple[float, float],
        pan_active: bool,
        map_orientation: MapOrientation,
        active_map_angle: float,
        screen_width: int,
        update_pan: Callable[[tuple[float, float], bool], bool],
    ) -> None:
        if not isinstance(map_orientation, MapOrientation):
            raise ValueError("map_orientation must be a MapOrientation")
        if not isinstance(pan_offset_px, (tuple, list)) or len(pan_offset_px) != 2:
            raise ValueError("pan_offset_px must contain two values")
        if isinstance(screen_width, bool) or not isinstance(screen_width, int) or screen_width <= 0:
            raise ValueError("screen_width must be a positive integer")
        if not callable(update_pan):
            raise ValueError("update_pan must be callable")
        values = (latitude, longitude, *pan_offset_px, active_map_angle)
        if any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(float(value))
            for value in values
        ):
            raise ValueError("zoom anchor coordinates must be finite numbers")
        if not isinstance(pan_active, bool):
            raise ValueError("pan_active must be a bool")
        self._zoom_anchor_context = _ZoomAnchorContext(
            latitude=float(latitude),
            longitude=float(longitude),
            pan_offset_px=(float(pan_offset_px[0]), float(pan_offset_px[1])),
            pan_active=pan_active,
            heading_up=map_orientation == MapOrientation.HEAD_UP,
            active_map_angle=float(active_map_angle),
            screen_width=screen_width,
            update_pan=update_pan,
        )

    def set_zoom_level(self, zoom_level: int) -> int:
        level = self._normalize_zoom_level(zoom_level)
        if self.active_overlay != OverlayType.ZOOM:
            return self.zoom_level

        self._apply_zoom_level(level)
        self._refresh_overlay_timeout()
        return self.zoom_level

    def adjust_zoom_level(self, delta: int) -> int:
        if isinstance(delta, bool) or not isinstance(delta, int) or delta not in (-1, 1):
            raise ValueError("delta must be -1 or 1")
        self._apply_zoom_level(self.zoom_level + delta)
        return self.zoom_level

    def _apply_zoom_level(self, zoom_level: int) -> None:
        new_level = self._normalize_zoom_level(zoom_level)
        if new_level == self.zoom_level:
            return
        context = self._zoom_anchor_context
        if context is not None and context.pan_active:
            old_zoom_idx = nav_core.zoom_level_to_idx(self.zoom_level)
            new_zoom_idx = nav_core.zoom_level_to_idx(new_level)
            look_lat, look_lon, _ = nav_core.compute_look_point_from_pan(
                context.latitude,
                context.longitude,
                context.pan_offset_px,
                old_zoom_idx,
                context.screen_width,
                context.heading_up,
                context.active_map_angle,
            )
            pan_offset_px, pan_active = nav_core.compute_anchored_zoom_pan(
                context.latitude,
                context.longitude,
                look_lat,
                look_lon,
                new_zoom_idx,
                context.screen_width,
                context.heading_up,
                context.active_map_angle,
            )
            if not context.update_pan(
                (float(pan_offset_px[0]), float(pan_offset_px[1])),
                pan_active,
            ):
                raise ValueError("Unable to preserve the panned look point during zoom")
        self.zoom_level = new_level

    def select_setting(self, setting: SettingKey) -> SettingKey:
        if not isinstance(setting, SettingKey):
            raise ValueError("setting must be a SettingKey")
        self.settings_selection = setting
        return setting

    def setting_adjustment_at(
        self,
        position: tuple[int, int],
    ) -> tuple[SettingKey, int] | None:
        for setting in SettingKey:
            decrement, increment = IMOLED_disp.SETTINGS_ADJUSTMENT_BOUNDS[setting.value]
            if self._contains(decrement, position):
                return setting, -1
            if self._contains(increment, position):
                return setting, 1
        return None

    def setting_at(self, position: tuple[int, int]) -> SettingKey | None:
        for setting in SettingKey:
            if self._contains(IMOLED_disp.SETTINGS_ROW_BOUNDS[setting.value], position):
                return setting
        return None

    def begin_map_drag(
        self,
        position: tuple[int, int],
        current_state: str,
        timestamp_ms: int | None = None,
    ) -> bool:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
        if (
            self.active_overlay != OverlayType.NONE
            or current_state not in MAP_ACTIVE_STATES
            or not self._contains(MAP_PAN_GESTURE_BOUNDS, position)
        ):
            return False
        is_center_tap = self._contains(MAP_RECENTER_TAP_BOUNDS, position)
        previous_tap = self._last_center_tap_at_ms
        second_tap_candidate = (
            is_center_tap
            and previous_tap is not None
            and 0 <= event_time - previous_tap <= DOUBLE_TAP_TIMEOUT_MS
        )
        if is_center_tap and previous_tap is not None and not second_tap_candidate:
            self._last_center_tap_at_ms = None
        self._pointer_gesture = _PointerGesture(
            start_position=position,
            last_pan_position=position,
            started_at_ms=event_time,
            center_tap_candidate=is_center_tap,
            second_tap_candidate=second_tap_candidate,
        )
        return True

    def update_map_drag(
        self,
        position: tuple[int, int],
    ) -> tuple[int, int] | None:
        gesture = self._pointer_gesture
        if gesture is None:
            return None
        displacement_x = position[0] - gesture.start_position[0]
        displacement_y = position[1] - gesture.start_position[1]
        gesture.max_displacement_px = max(
            gesture.max_displacement_px,
            math.hypot(displacement_x, displacement_y),
        )
        if not gesture.pan_started:
            if gesture.max_displacement_px < POINTER_DRAG_THRESHOLD_PX:
                return None
            gesture.pan_started = True
            gesture.center_tap_candidate = False
            self._last_center_tap_at_ms = None
            previous = gesture.start_position
        else:
            previous = gesture.last_pan_position
        gesture.last_pan_position = position
        delta = (position[0] - previous[0], position[1] - previous[1])
        return delta if delta != (0, 0) else None

    def step_zoom(self, delta: int) -> int:
        if isinstance(delta, bool) or not isinstance(delta, int) or delta not in (-1, 1):
            raise ValueError("delta must be -1 or 1")
        event_type = (
            UiEventType.OVERLAY_STEP_UP
            if delta > 0
            else UiEventType.OVERLAY_STEP_DOWN
        )
        event = self._guard_event(
            event_type,
            {"target": OverlayType.ZOOM, "step": 1},
        )
        if self.active_overlay != OverlayType.ZOOM:
            return self.zoom_level
        step = int(event.payload["step"]) * delta
        return self.set_zoom_level(self.zoom_level + step)

    def set_zoom_from_slider(self, y: int) -> int:
        return self.set_zoom_level(zoom_level_from_slider_y(y))

    def set_brightness_pct(self, brightness_pct: int) -> int:
        pct = self._normalize_brightness_pct(brightness_pct)
        if self.active_overlay != OverlayType.BRIGHTNESS:
            return self.brightness_pct

        self.brightness_pct = pct
        self._refresh_overlay_timeout()
        return self.brightness_pct

    def step_brightness(self, delta: int) -> int:
        if isinstance(delta, bool) or not isinstance(delta, int) or delta not in (-1, 1):
            raise ValueError("delta must be -1 or 1")
        event_type = (
            UiEventType.OVERLAY_STEP_UP
            if delta > 0
            else UiEventType.OVERLAY_STEP_DOWN
        )
        event = self._guard_event(
            event_type,
            {"target": OverlayType.BRIGHTNESS, "step": 1},
        )
        if self.active_overlay != OverlayType.BRIGHTNESS:
            return self.brightness_pct

        level_index = BRIGHTNESS_LEVELS_PCT.index(self.brightness_pct)
        next_index = max(
            0,
            min(len(BRIGHTNESS_LEVELS_PCT) - 1, level_index + delta * event.payload["step"]),
        )
        return self.set_brightness_pct(BRIGHTNESS_LEVELS_PCT[next_index])

    def set_brightness_from_slider(self, y: int) -> int:
        return self.set_brightness_pct(brightness_pct_from_slider_y(y))

    def step_active_overlay(self, delta: int) -> int | None:
        if isinstance(delta, bool) or not isinstance(delta, int) or delta not in (-1, 1):
            raise ValueError("delta must be -1 or 1")
        if self.active_overlay == OverlayType.BRIGHTNESS:
            return self.step_brightness(delta)
        if self.active_overlay == OverlayType.ZOOM:
            return self.step_zoom(delta)
        return None

    def handle_button_press(
        self,
        button: str,
        duration_ms: int,
        state_machine: "NavigationStateMachine",
        *,
        point_idx: int | None = None,
        timestamp_ms: int | None = None,
    ) -> bool:
        """Validate and route a simulated top/bottom button press."""
        if button not in ("TOP", "BOTTOM"):
            raise ValueError("button must be 'TOP' or 'BOTTOM'")
        if isinstance(duration_ms, bool) or not isinstance(duration_ms, int) or duration_ms < 0:
            raise ValueError("duration_ms must be a non-negative integer")

        event_type: UiEventType | None = None
        event_hold_ms = duration_ms
        if button == "TOP":
            if (
                state_machine.state.value == "POWER_OFF"
                and duration_ms >= POWER_ON_HOLD_MIN_MS
            ):
                event_type = UiEventType.BTN_TOP_LONG
                event_hold_ms = POWER_ON_HOLD_MIN_MS
            elif state_machine.state.value == "POWER_OFF":
                return False
            elif TOP_SHORT_MIN_MS <= duration_ms <= TOP_SHORT_MAX_MS:
                event_type = UiEventType.BTN_TOP_SHORT
            elif duration_ms >= TOP_STOP_LONG_MIN_MS:
                event_type = UiEventType.BTN_TOP_LONG
                event_hold_ms = (
                    POWER_OFF_HOLD_MIN_MS
                    if duration_ms >= POWER_OFF_HOLD_MIN_MS
                    else TOP_STOP_LONG_MIN_MS
                )
        elif duration_ms >= BOTTOM_LONG_PRESS_MIN_MS:
            event_type = UiEventType.BTN_BOTTOM_LONG
        elif BOTTOM_SHORT_MIN_MS <= duration_ms <= BOTTOM_SHORT_MAX_MS:
            event_type = UiEventType.BTN_BOTTOM_SHORT

        if event_type is None:
            return False

        if timestamp_ms is None:
            timestamp_ms = max(1, int(round(self._sim_time_sec * 1000)))
        elif (
            isinstance(timestamp_ms, bool)
            or not isinstance(timestamp_ms, int)
            or timestamp_ms < 0
        ):
            raise ValueError("timestamp_ms must be a non-negative integer")
        else:
            timestamp_ms = max(1, timestamp_ms)
        if event_type in (UiEventType.BTN_TOP_SHORT, UiEventType.BTN_BOTTOM_SHORT):
            payload = {
                "timestamp_ms": timestamp_ms,
                "active_overlay": self.active_overlay,
            }
        else:
            payload = {
                "timestamp_ms": timestamp_ms,
                "hold_ms": event_hold_ms,
            }
        event = UiEvent(event_type, timestamp_ms=timestamp_ms, payload=payload)
        route = route_ui_event(event, current_state=state_machine.state.value)
        if not route.routed or route.command_type is None:
            return False

        if event_type in (UiEventType.BTN_TOP_SHORT, UiEventType.BTN_BOTTOM_SHORT):
            if self.active_overlay in (OverlayType.BRIGHTNESS, OverlayType.ZOOM):
                delta = 1 if event_type == UiEventType.BTN_TOP_SHORT else -1
                self.step_active_overlay(delta)
                if self.active_overlay == OverlayType.BRIGHTNESS:
                    if not state_machine.handle_event(
                        "SET_BRIGHTNESS_PCT",
                        {"pct": self.brightness_pct},
                    ):
                        raise ValueError(
                            f"Unable to apply brightness setting: {self.brightness_pct}"
                        )
                    self.sync_user_brightness_pct(state_machine.user_brightness_pct)
                return True

        previous_state = state_machine.state
        previous_nav_substate = state_machine.nav_substate
        command_payload = dict(route.payload or {})
        if point_idx is not None:
            command_payload["point_idx"] = point_idx
        handled = state_machine.handle_event(route.command_type, command_payload)
        if (
            state_machine.state != previous_state
            or state_machine.nav_substate != previous_nav_substate
        ):
            self.close_overlay(CloseOverlayReason.STATE_CHANGE)
        return handled

    def update_button_state(
        self,
        button: str,
        pressed: bool,
        timestamp_ms: int,
        state_machine: "NavigationStateMachine",
        *,
        point_idx: int | None = None,
    ) -> bool:
        """Track a held button and dispatch each long-press stage as it is crossed."""
        if button not in ("TOP", "BOTTOM"):
            raise ValueError("button must be 'TOP' or 'BOTTOM'")
        if not isinstance(pressed, bool):
            raise ValueError("pressed must be a bool")
        if (
            isinstance(timestamp_ms, bool)
            or not isinstance(timestamp_ms, int)
            or timestamp_ms < 0
        ):
            raise ValueError("timestamp_ms must be a non-negative integer")

        hold = self._button_holds.get(button)
        if pressed:
            if hold is None:
                self._button_holds[button] = _ButtonHoldState(timestamp_ms)
                return False
            elapsed_ms = self._button_hold_elapsed(hold, timestamp_ms)
            return self._dispatch_button_hold_thresholds(
                button,
                hold,
                elapsed_ms,
                timestamp_ms,
                state_machine,
                point_idx,
            )

        if hold is None:
            return False
        elapsed_ms = self._button_hold_elapsed(hold, timestamp_ms)
        handled = self._dispatch_button_hold_thresholds(
            button,
            hold,
            elapsed_ms,
            timestamp_ms,
            state_machine,
            point_idx,
        )
        if not hold.long_action_triggered:
            handled = (
                self.handle_button_press(
                    button,
                    elapsed_ms,
                    state_machine,
                    point_idx=point_idx,
                    timestamp_ms=timestamp_ms,
                )
                or handled
            )
        del self._button_holds[button]
        return handled

    @staticmethod
    def _button_hold_elapsed(
        hold: _ButtonHoldState,
        timestamp_ms: int,
    ) -> int:
        elapsed_ms = timestamp_ms - hold.started_at_ms
        if elapsed_ms < 0:
            raise ValueError("timestamp_ms must be non-decreasing during a button hold")
        return elapsed_ms

    def _dispatch_button_hold_thresholds(
        self,
        button: str,
        hold: _ButtonHoldState,
        elapsed_ms: int,
        timestamp_ms: int,
        state_machine: "NavigationStateMachine",
        point_idx: int | None,
    ) -> bool:
        handled = False
        if button == "TOP":
            if state_machine.state.value == "POWER_OFF":
                if elapsed_ms >= POWER_ON_HOLD_MIN_MS and not hold.stage_two_triggered:
                    handled = self.handle_button_press(
                        button,
                        POWER_ON_HOLD_MIN_MS,
                        state_machine,
                        point_idx=point_idx,
                        timestamp_ms=timestamp_ms,
                    )
                    hold.stage_two_triggered = True
                    hold.long_action_triggered = True
                return handled

            if elapsed_ms >= TOP_STOP_LONG_MIN_MS and not hold.stage_one_triggered:
                handled = self.handle_button_press(
                    button,
                    TOP_STOP_LONG_MIN_MS,
                    state_machine,
                    point_idx=point_idx,
                    timestamp_ms=timestamp_ms,
                ) or handled
                hold.stage_one_triggered = True
                hold.long_action_triggered = True
            if elapsed_ms >= POWER_OFF_HOLD_MIN_MS and not hold.stage_two_triggered:
                handled = self.handle_button_press(
                    button,
                    POWER_OFF_HOLD_MIN_MS,
                    state_machine,
                    point_idx=point_idx,
                    timestamp_ms=timestamp_ms,
                ) or handled
                hold.stage_two_triggered = True
                hold.long_action_triggered = True
        elif elapsed_ms >= BOTTOM_LONG_PRESS_MIN_MS and not hold.stage_two_triggered:
            handled = self.handle_button_press(
                button,
                BOTTOM_LONG_PRESS_MIN_MS,
                state_machine,
                point_idx=point_idx,
                timestamp_ms=timestamp_ms,
            )
            hold.stage_two_triggered = True
            hold.long_action_triggered = True
        return handled

    def handle_pointer_down(self, position: tuple[int, int]) -> UiControlAction:
        self._slider_dragging = False
        self._pointer_gesture = None
        if (
            self.active_overlay != OverlayType.NONE
            or not self._contains(MAP_RECENTER_TAP_BOUNDS, position)
        ):
            self._last_center_tap_at_ms = None
        if self._contains(IMOLED_disp.BRIGHTNESS_OVERLAY_OPEN_BOUNDS, position):
            if self.active_overlay == OverlayType.BRIGHTNESS:
                self.close_overlay(CloseOverlayReason.USER_TAP)
                return UiControlAction.HANDLED
            self.open_brightness_overlay()
            return UiControlAction.HANDLED
        if self._contains(IMOLED_disp.ZOOM_OVERLAY_OPEN_BOUNDS, position):
            if self.active_overlay == OverlayType.ZOOM:
                self.close_overlay(CloseOverlayReason.USER_TAP)
                return UiControlAction.HANDLED
            self.open_zoom_overlay()
            return UiControlAction.HANDLED
        if (
            self.active_overlay == OverlayType.BRIGHTNESS
            and self._contains(IMOLED_disp.BRIGHTNESS_SLIDER_BOUNDS, position)
        ):
            self.set_brightness_from_slider(position[1])
            self._slider_dragging = True
            return UiControlAction.SLIDER_DRAG
        if (
            self.active_overlay == OverlayType.ZOOM
            and self._contains(IMOLED_disp.ZOOM_SLIDER_BOUNDS, position)
        ):
            self.set_zoom_from_slider(position[1])
            self._slider_dragging = True
            return UiControlAction.SLIDER_DRAG
        if self.active_overlay != OverlayType.NONE:
            self.close_overlay(CloseOverlayReason.USER_TAP)
            return UiControlAction.UNHANDLED
        return UiControlAction.UNHANDLED

    def handle_pointer_move(self, position: tuple[int, int]) -> bool:
        if not self._slider_dragging:
            return False
        if self.active_overlay == OverlayType.BRIGHTNESS:
            self.set_brightness_from_slider(position[1])
            return True
        if self.active_overlay == OverlayType.ZOOM:
            self.set_zoom_from_slider(position[1])
            return True
        return False

    def handle_pointer_up(self, timestamp_ms: int | None = None) -> bool:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
        self._slider_dragging = False
        gesture = self._pointer_gesture
        self._pointer_gesture = None
        if gesture is None:
            return False
        if event_time < gesture.started_at_ms:
            raise ValueError("timestamp_ms must be non-decreasing during a pointer gesture")
        if (
            not gesture.center_tap_candidate
            or gesture.pan_started
            or gesture.max_displacement_px >= POINTER_DRAG_THRESHOLD_PX
        ):
            self._last_center_tap_at_ms = None
            return False
        if gesture.second_tap_candidate:
            self._last_center_tap_at_ms = None
            return True
        self._last_center_tap_at_ms = event_time
        return False

    def _pointer_timestamp_ms(self, timestamp_ms: int | None) -> int:
        if timestamp_ms is None:
            return max(0, int(round(self._sim_time_sec * 1000)))
        if (
            isinstance(timestamp_ms, bool)
            or not isinstance(timestamp_ms, int)
            or timestamp_ms < 0
        ):
            raise ValueError("timestamp_ms must be a non-negative integer")
        return timestamp_ms

    def advance_time(self, sim_time_sec: float) -> None:
        if (
            isinstance(sim_time_sec, bool)
            or not isinstance(sim_time_sec, (int, float))
            or not math.isfinite(float(sim_time_sec))
            or float(sim_time_sec) < self._sim_time_sec
        ):
            raise ValueError("sim_time_sec must be finite and non-decreasing")
        self._sim_time_sec = float(sim_time_sec)
        if (
            self.active_overlay != OverlayType.NONE
            and self._overlay_expires_at_sec is not None
            and self._sim_time_sec >= self._overlay_expires_at_sec
        ):
            self.close_overlay(CloseOverlayReason.TIMEOUT)

    @staticmethod
    def _contains(
        bounds: tuple[int, int, int, int],
        point: tuple[int, int],
    ) -> bool:
        x0, y0, x1, y1 = bounds
        px, py = point
        return x0 <= px <= x1 and y0 <= py <= y1
