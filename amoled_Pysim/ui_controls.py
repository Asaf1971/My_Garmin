"""Validated map and gesture controls for the deterministic UI scheduler."""

import math
from dataclasses import dataclass
from enum import Enum
from typing import TYPE_CHECKING, Callable

try:
    from . import nav_core
    from .comm_and_io import (
        BRIGHTNESS_MAX_PCT,
        BRIGHTNESS_MIN_PCT,
        BRIGHTNESS_LEVELS_PCT,
        BOTTOM_LONG_PRESS_MIN_MS,
        BOTTOM_SHORT_MAX_MS,
        BOTTOM_SHORT_MIN_MS,
        MAP_ACTIVE_STATES,
        MainMenuCard,
        MapOrientation,
        POWER_ON_HOLD_MIN_MS,
        POWER_OFF_HOLD_MIN_MS,
        TOP_SHORT_MAX_MS,
        TOP_SHORT_MIN_MS,
        TOP_STOP_LONG_MIN_MS,
        OverlayType,
        RouteStatus,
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
        BRIGHTNESS_MAX_PCT,
        BRIGHTNESS_MIN_PCT,
        BRIGHTNESS_LEVELS_PCT,
        BOTTOM_LONG_PRESS_MIN_MS,
        BOTTOM_SHORT_MAX_MS,
        BOTTOM_SHORT_MIN_MS,
        MAP_ACTIVE_STATES,
        MainMenuCard,
        MapOrientation,
        POWER_ON_HOLD_MIN_MS,
        POWER_OFF_HOLD_MIN_MS,
        TOP_SHORT_MAX_MS,
        TOP_SHORT_MIN_MS,
        TOP_STOP_LONG_MIN_MS,
        OverlayType,
        RouteStatus,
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


class HudControl(str, Enum):
    NONE = "NONE"
    ZOOM_IN = "ZOOM_IN"
    ZOOM_OUT = "ZOOM_OUT"
    RECENTER = "RECENTER"
    RECORD = "RECORD"
    SETTINGS = "SETTINGS"


@dataclass(frozen=True)
class HudGestureResult:
    consumed: bool = False
    record_duration_ms: int | None = None
    page: str | None = None
    restore_pan: tuple[tuple[float, float], bool] | None = None
    pan_delta: tuple[int, int] | None = None


@dataclass
class _PageGesture:
    start: tuple[int, int]
    end: tuple[int, int]
    started_at_ms: int
    pan_offset_px: tuple[float, float]
    pan_active: bool
    max_dx: int = 0
    max_dy: int = 0
    vertical_candidate: bool = False


@dataclass
class _RecordGesture:
    start: tuple[int, int]
    started_at_ms: int
    cancelled: bool = False
    triggered: bool = False


@dataclass
class _MenuGesture:
    start: tuple[int, int]
    end: tuple[int, int]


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
MAP_PAN_GESTURE_BOUNDS = (
    IMOLED_disp.MAP_VIEWPORT_BOUNDS[0],
    IMOLED_disp.MAP_VIEWPORT_BOUNDS[1],
    IMOLED_disp.MAP_VIEWPORT_BOUNDS[2] - 1,
    IMOLED_disp.MAP_VIEWPORT_BOUNDS[3] - 1,
)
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
    """Own validated map controls and pointer gestures."""

    def __init__(self, zoom_level: int = 14, brightness_pct: int = 100) -> None:
        self._sim_time_sec = 0.0
        self.zoom_level = self._normalize_zoom_level(zoom_level)
        self.brightness_pct = self._normalize_brightness_pct(brightness_pct)
        self.active_overlay = OverlayType.NONE
        self._pointer_gesture: _PointerGesture | None = None
        self._last_center_tap_at_ms: int | None = None
        self._zoom_anchor_context: _ZoomAnchorContext | None = None
        self._button_holds: dict[str, _ButtonHoldState] = {}
        self._page_gesture: _PageGesture | None = None
        self._record_gesture: _RecordGesture | None = None
        self._menu_gesture: _MenuGesture | None = None
        self.main_menu_selection = MainMenuCard.NAVIGATION
        self._menu_brightness_direction = -1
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

    def reset_pointer_gesture(self) -> None:
        self._pointer_gesture = None
        self._last_center_tap_at_ms = None
        self._menu_gesture = None

    def handle_main_menu_event(
        self,
        event_type: UiEventType,
        payload: dict,
        state_machine: "NavigationStateMachine",
        timestamp_ms: int,
    ) -> bool:
        event = UiEvent(event_type, timestamp_ms=max(1, timestamp_ms), payload=payload)
        route = route_ui_event(event, current_state=state_machine.state.value)
        if route.status == RouteStatus.IGNORED:
            return False
        if not route.routed or route.command_type is None:
            raise ValueError(f"Invalid main menu event: {route.reason}")
        handled = state_machine.handle_event(route.command_type, dict(route.payload or {}))
        if handled and event_type == UiEventType.SELECT_MAIN_MENU_CARD:
            self.main_menu_selection = payload["card"]
        if handled:
            self.sync_user_brightness_pct(state_machine.user_brightness_pct)
        return handled

    def begin_main_menu_pointer(self, position: tuple[int, int]) -> None:
        self._menu_gesture = _MenuGesture(position, position)

    def update_main_menu_pointer(self, position: tuple[int, int]) -> bool:
        if self._menu_gesture is None:
            return False
        self._menu_gesture.end = position
        return True

    def finish_main_menu_pointer(
        self, state_machine: "NavigationStateMachine", timestamp_ms: int,
    ) -> bool | None:
        gesture = self._menu_gesture
        self._menu_gesture = None
        if gesture is None:
            return None
        dx = gesture.end[0] - gesture.start[0]
        dy = gesture.end[1] - gesture.start[1]
        cards = tuple(MainMenuCard)
        if max(abs(dx), abs(dy)) >= 40:
            index = cards.index(self.main_menu_selection)
            row, col = divmod(index, 2)
            if abs(dx) > abs(dy):
                col = max(0, min(1, col + (1 if dx > 0 else -1)))
            else:
                row = max(0, min(1, row + (1 if dy > 0 else -1)))
            return self.handle_main_menu_event(
                UiEventType.SELECT_MAIN_MENU_CARD, {"card": cards[row * 2 + col]},
                state_machine, timestamp_ms,
            )
        if math.hypot(dx, dy) >= POINTER_DRAG_THRESHOLD_PX:
            return True
        for card in cards:
            if self._contains(IMOLED_disp.MAIN_MENU_CARD_BOUNDS[card.value], gesture.start):
                if not self.handle_main_menu_event(
                    UiEventType.SELECT_MAIN_MENU_CARD, {"card": card}, state_machine, timestamp_ms
                ):
                    return False
                if card == MainMenuCard.SETTINGS:
                    return True
                if card == MainMenuCard.BRIGHTNESS:
                    for action, bounds in IMOLED_disp.MAIN_MENU_BRIGHTNESS_BOUNDS.items():
                        if self._contains(bounds, gesture.start):
                            return self.handle_main_menu_event(
                                UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS,
                                {"delta": -1 if action == "DECREASE" else 1},
                                state_machine, timestamp_ms,
                            )
                return self.handle_main_menu_event(
                    UiEventType.ACTIVATE_MAIN_MENU_CARD, {"card": card}, state_machine, timestamp_ms
                )
        return True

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
        self._apply_zoom_level(zoom_level)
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

    def begin_hud_pointer(
        self,
        position: tuple[int, int],
        *,
        page: str,
        navigation_active: bool,
        timestamp_ms: int,
        pan_offset_px: tuple[float, float] = (0.0, 0.0),
        pan_active: bool = False,
    ) -> HudControl:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
        self._page_gesture = None
        self._record_gesture = None
        if not navigation_active:
            return HudControl.NONE
        if page == "MAP":
            for bounds, control in (
                (IMOLED_disp.ZOOM_IN_CONTROL_BOUNDS, HudControl.ZOOM_IN),
                (IMOLED_disp.ZOOM_OUT_CONTROL_BOUNDS, HudControl.ZOOM_OUT),
            ):
                if self._contains(bounds, position):
                    return control
            if self._contains(IMOLED_disp.REC_STATUS_BOUNDS, position):
                self._record_gesture = _RecordGesture(position, event_time)
                return HudControl.RECORD
            if self._contains(IMOLED_disp.RECENTER_CONTROL_BOUNDS, position):
                return HudControl.RECENTER
            if self._contains(IMOLED_disp.SETTINGS_CONTROL_BOUNDS, position):
                return HudControl.SETTINGS
        self.begin_page_gesture(position, event_time, pan_offset_px, pan_active)
        return HudControl.NONE

    def begin_page_gesture(
        self,
        position: tuple[int, int],
        timestamp_ms: int,
        pan_offset_px: tuple[float, float],
        pan_active: bool,
    ) -> None:
        self._page_gesture = _PageGesture(
            position, position, self._pointer_timestamp_ms(timestamp_ms), pan_offset_px, pan_active
        )

    def update_hud_pointer(self, position: tuple[int, int], page: str) -> bool:
        if self._record_gesture is not None:
            if math.dist(self._record_gesture.start, position) >= POINTER_DRAG_THRESHOLD_PX:
                self._record_gesture.cancelled = True
            return True
        if self._page_gesture is not None:
            gesture = self._page_gesture
            gesture.end = position
            dx = abs(position[0] - gesture.start[0])
            dy = abs(position[1] - gesture.start[1])
            gesture.max_dx = max(gesture.max_dx, dx)
            gesture.max_dy = max(gesture.max_dy, dy)
            if dy >= 24 and dy > dx * 1.2:
                gesture.vertical_candidate = True
            return page == "STATS" or gesture.vertical_candidate
        return False

    def update_record_control(self, timestamp_ms: int) -> int | None:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
        gesture = self._record_gesture
        if gesture is None:
            return None
        elapsed = event_time - gesture.started_at_ms
        if elapsed < 0:
            raise ValueError("timestamp_ms must be non-decreasing during a pointer gesture")
        if not gesture.cancelled and not gesture.triggered and elapsed >= TOP_STOP_LONG_MIN_MS:
            gesture.triggered = True
            return TOP_STOP_LONG_MIN_MS
        return None

    def finish_hud_pointer(self, timestamp_ms: int, page: str) -> HudGestureResult:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
        record = self._record_gesture
        if record is not None:
            duration = self.update_record_control(event_time)
            self._record_gesture = None
            if duration is None and not record.cancelled and not record.triggered:
                duration = event_time - record.started_at_ms
            return HudGestureResult(consumed=True, record_duration_ms=duration)
        gesture = self._page_gesture
        self._page_gesture = None
        if gesture is None:
            return HudGestureResult()
        elapsed = event_time - gesture.started_at_ms
        if elapsed < 0:
            raise ValueError("timestamp_ms must be non-decreasing during a pointer gesture")
        dx = gesture.end[0] - gesture.start[0]
        dy = gesture.end[1] - gesture.start[1]
        if elapsed <= 600 and abs(dy) >= 60 and abs(dy) > abs(dx) * 1.2:
            if page == "MAP" and dy >= 60:
                self.reset_pointer_gesture()
                return HudGestureResult(True, page="STATS", restore_pan=(gesture.pan_offset_px, gesture.pan_active))
            if page == "STATS" and dy <= -60:
                self.reset_pointer_gesture()
                return HudGestureResult(True, page="MAP")
        if page == "MAP" and gesture.vertical_candidate and self._pointer_gesture is not None:
            previous = self._pointer_gesture.last_pan_position
            delta = (gesture.end[0] - previous[0], gesture.end[1] - previous[1])
            self.reset_pointer_gesture()
            return HudGestureResult(consumed=True, pan_delta=delta if delta != (0, 0) else None)
        return HudGestureResult()

    def begin_map_drag(
        self,
        position: tuple[int, int],
        current_state: str,
        timestamp_ms: int | None = None,
    ) -> bool:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
        if current_state not in MAP_ACTIVE_STATES or not self._contains(MAP_PAN_GESTURE_BOUNDS, position):
            return False
        is_center_tap = self._contains(MAP_RECENTER_TAP_BOUNDS, position)
        if not is_center_tap:
            self._last_center_tap_at_ms = None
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

        if state_machine.state.value == "MAIN_MENU":
            event_time = self._pointer_timestamp_ms(timestamp_ms)
            if button == "BOTTOM" and BOTTOM_SHORT_MIN_MS <= duration_ms <= BOTTOM_SHORT_MAX_MS:
                cards = tuple(MainMenuCard)
                card = cards[(cards.index(self.main_menu_selection) + 1) % len(cards)]
                return self.handle_main_menu_event(
                    UiEventType.SELECT_MAIN_MENU_CARD, {"card": card}, state_machine, event_time
                )
            if button == "TOP" and TOP_SHORT_MIN_MS <= duration_ms <= TOP_SHORT_MAX_MS:
                handled = self.handle_main_menu_event(
                    UiEventType.ACTIVATE_MAIN_MENU_CARD, {"card": self.main_menu_selection},
                    state_machine, event_time,
                )
                if handled and self.main_menu_selection == MainMenuCard.BRIGHTNESS:
                    if state_machine.brightness_pct <= BRIGHTNESS_LEVELS_PCT[0]:
                        self._menu_brightness_direction = 1
                    elif state_machine.brightness_pct >= BRIGHTNESS_LEVELS_PCT[-1]:
                        self._menu_brightness_direction = -1
                    return self.handle_main_menu_event(
                        UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS,
                        {"delta": self._menu_brightness_direction}, state_machine, event_time,
                    )
                return handled

        event_type: UiEventType | None = None
        if button == "TOP":
            if state_machine.state.value in ("POWER_ON", "POWER_OFF"):
                return False
            if TOP_SHORT_MIN_MS <= duration_ms <= TOP_SHORT_MAX_MS:
                event_type = UiEventType.BTN_TOP_SHORT
            elif duration_ms >= TOP_STOP_LONG_MIN_MS:
                event_type = UiEventType.BTN_TOP_LONG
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
                "hold_ms": TOP_STOP_LONG_MIN_MS if button == "TOP" else duration_ms,
            }
        event = UiEvent(event_type, timestamp_ms=timestamp_ms, payload=payload)
        route = route_ui_event(event, current_state=state_machine.state.value)
        if not route.routed or route.command_type is None:
            return False

        command_payload = dict(route.payload or {})
        if point_idx is not None:
            command_payload["point_idx"] = point_idx
        handled = state_machine.handle_event(route.command_type, command_payload)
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
        else:
            power_threshold = (
                POWER_ON_HOLD_MIN_MS
                if state_machine.state.value == "POWER_OFF"
                else POWER_OFF_HOLD_MIN_MS
            )
            if elapsed_ms >= power_threshold and not hold.stage_two_triggered:
                handled = self.handle_button_press(
                    button,
                    elapsed_ms,
                    state_machine,
                    point_idx=point_idx,
                    timestamp_ms=timestamp_ms,
                )
                hold.stage_two_triggered = True
                hold.long_action_triggered = True
            elif (
                elapsed_ms >= BOTTOM_LONG_PRESS_MIN_MS
                and not hold.stage_one_triggered
                and not hold.stage_two_triggered
                and state_machine.state.value != "POWER_OFF"
            ):
                handled = self.handle_button_press(
                    button,
                    BOTTOM_LONG_PRESS_MIN_MS,
                    state_machine,
                    point_idx=point_idx,
                    timestamp_ms=timestamp_ms,
                )
                hold.stage_one_triggered = True
                hold.long_action_triggered = True
        return handled

    def handle_pointer_down(self, position: tuple[int, int]) -> UiControlAction:
        self._pointer_gesture = None
        if not self._contains(MAP_RECENTER_TAP_BOUNDS, position):
            self._last_center_tap_at_ms = None
        return UiControlAction.UNHANDLED

    def handle_pointer_move(self, position: tuple[int, int]) -> bool:
        return False

    def handle_pointer_up(self, timestamp_ms: int | None = None) -> bool:
        event_time = self._pointer_timestamp_ms(timestamp_ms)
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

    @staticmethod
    def _contains(
        bounds: tuple[int, int, int, int],
        point: tuple[int, int],
    ) -> bool:
        x0, y0, x1, y1 = bounds
        px, py = point
        return x0 <= px <= x1 and y0 <= py <= y1
