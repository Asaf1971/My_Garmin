"""Validated zoom and overlay controls for the deterministic UI scheduler."""

import math
from enum import Enum

try:
    from .comm_and_io import (
        BRIGHTNESS_LEVELS_PCT,
        BRIGHTNESS_MAX_PCT,
        BRIGHTNESS_MIN_PCT,
        DEFAULT_OVERLAY_TIMEOUT_MS,
        CloseOverlayReason,
        OverlayType,
        UiEvent,
        UiEventType,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
        guard_ui_event,
    )
except ImportError:
    from comm_and_io import (
        BRIGHTNESS_LEVELS_PCT,
        BRIGHTNESS_MAX_PCT,
        BRIGHTNESS_MIN_PCT,
        DEFAULT_OVERLAY_TIMEOUT_MS,
        CloseOverlayReason,
        OverlayType,
        UiEvent,
        UiEventType,
        ZOOM_MAX_LEVEL,
        ZOOM_MIN_LEVEL,
        guard_ui_event,
    )

from display import IMOLED_disp


class UiControlAction(str, Enum):
    UNHANDLED = "UNHANDLED"
    HANDLED = "HANDLED"
    SLIDER_DRAG = "SLIDER_DRAG"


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

    def _guard_event(
        self,
        event_type: UiEventType,
        payload: dict,
    ) -> UiEvent:
        event = UiEvent(
            event_type=event_type,
            timestamp_ms=max(0, int(round(self._sim_time_sec * 1000))),
            payload=payload,
        )
        guarded = guard_ui_event(event)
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

    def sync_user_brightness_pct(self, brightness_pct: int) -> None:
        self.brightness_pct = self._normalize_brightness_pct(brightness_pct)

    def set_zoom_level(self, zoom_level: int) -> int:
        level = self._normalize_zoom_level(zoom_level)
        if self.active_overlay != OverlayType.ZOOM:
            return self.zoom_level

        self.zoom_level = level
        self._refresh_overlay_timeout()
        return self.zoom_level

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

    def handle_pointer_down(self, position: tuple[int, int]) -> UiControlAction:
        self._slider_dragging = False
        if self._contains(IMOLED_disp.BRIGHTNESS_OVERLAY_OPEN_BOUNDS, position):
            self.open_brightness_overlay()
            return UiControlAction.HANDLED
        if self._contains(IMOLED_disp.ZOOM_OVERLAY_OPEN_BOUNDS, position):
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

    def handle_pointer_up(self) -> None:
        self._slider_dragging = False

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
            self._guard_event(
                UiEventType.CLOSE_OVERLAY,
                {"reason": CloseOverlayReason.TIMEOUT},
            )
            self.active_overlay = OverlayType.NONE
            self._overlay_expires_at_sec = None

    @staticmethod
    def _contains(
        bounds: tuple[int, int, int, int],
        point: tuple[int, int],
    ) -> bool:
        x0, y0, x1, y1 = bounds
        px, py = point
        return x0 <= px <= x1 and y0 <= py <= y1
