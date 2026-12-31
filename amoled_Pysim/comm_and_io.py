from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path
import json
import math
import os
import tempfile
import time
from typing import Any, Literal
import xml.sax.saxutils as saxutils

from geopy.distance import geodesic
import gpxpy

# --- UI -> Core Input Events & Payload Schemas (MSG-IN-01..17 / BL-06) ---
# הגדרות אלו נוגעות להודעות קלט מהתצוגה אל הליבה (UI -> Core) בלבד (כולל TOGGLE_MAP_ORIENTATION / REQ-UI-18).


class OverlayType(str, Enum):
    NONE = "NONE"
    BRIGHTNESS = "BRIGHTNESS"
    ZOOM = "ZOOM"


class CloseOverlayReason(str, Enum):
    TIMEOUT = "TIMEOUT"
    USER_TAP = "USER_TAP"
    STATE_CHANGE = "STATE_CHANGE"


class SettingKey(str, Enum):
    BRIGHTNESS = "BRIGHTNESS"
    ZOOM = "ZOOM"
    MAP_ORIENTATION = "MAP_ORIENTATION"


class MainMenuCard(str, Enum):
    NAVIGATION = "NAVIGATION"
    BATTERY = "BATTERY"
    BRIGHTNESS = "BRIGHTNESS"
    SETTINGS = "SETTINGS"


class UiEventType(str, Enum):
    BTN_TOP_SHORT = "BTN_TOP_SHORT"                     # MSG-IN-01
    BTN_TOP_LONG = "BTN_TOP_LONG"                       # MSG-IN-02
    BTN_BOTTOM_SHORT = "BTN_BOTTOM_SHORT"               # MSG-IN-03 (Reserved in NORMAL)
    BTN_BOTTOM_LONG = "BTN_BOTTOM_LONG"                 # MSG-IN-04
    OPEN_OVERLAY = "OPEN_OVERLAY"                       # MSG-IN-05
    CLOSE_OVERLAY = "CLOSE_OVERLAY"                     # MSG-IN-06
    OVERLAY_STEP_UP = "OVERLAY_STEP_UP"                 # MSG-IN-07
    OVERLAY_STEP_DOWN = "OVERLAY_STEP_DOWN"             # MSG-IN-08
    SET_BRIGHTNESS_PCT = "SET_BRIGHTNESS_PCT"           # MSG-IN-09
    SET_ZOOM_LEVEL = "SET_ZOOM_LEVEL"                   # MSG-IN-10
    MAP_PAN_DELTA = "MAP_PAN_DELTA"                     # MSG-IN-11
    MAP_RECENTER = "MAP_RECENTER"                       # MSG-IN-12
    OPEN_SETTINGS = "OPEN_SETTINGS"                     # MSG-IN-13
    TOGGLE_MAP_ORIENTATION = "TOGGLE_MAP_ORIENTATION"  # MSG-IN-14 (REQ-UI-18)
    CLOSE_SETTINGS = "CLOSE_SETTINGS"                   # MSG-IN-15
    SELECT_SETTING = "SELECT_SETTING"                   # MSG-IN-16
    ADJUST_SETTING = "ADJUST_SETTING"                   # MSG-IN-17
    SET_MAP_PAN = "SET_MAP_PAN"                         # MSG-IN-18
    SELECT_MAIN_MENU_CARD = "SELECT_MAIN_MENU_CARD"
    ACTIVATE_MAIN_MENU_CARD = "ACTIVATE_MAIN_MENU_CARD"
    ADJUST_MAIN_MENU_BRIGHTNESS = "ADJUST_MAIN_MENU_BRIGHTNESS"


@dataclass
class UiEvent:
    event_type: UiEventType
    timestamp_ms: int = 0
    payload: dict[str, Any] = field(default_factory=dict)


UI_EVENT_PAYLOAD_SCHEMAS: dict[UiEventType, dict[str, type]] = {
    UiEventType.BTN_TOP_SHORT: {
        "timestamp_ms": int,
        "active_overlay": OverlayType,
    },
    UiEventType.BTN_TOP_LONG: {
        "timestamp_ms": int,
        "hold_ms": int,
    },
    UiEventType.BTN_BOTTOM_SHORT: {
        "timestamp_ms": int,
        "active_overlay": OverlayType,
    },
    UiEventType.BTN_BOTTOM_LONG: {
        "timestamp_ms": int,
        "hold_ms": int,
    },
    UiEventType.OPEN_OVERLAY: {
        "overlay": OverlayType,
        "timeout_ms": int,
    },
    UiEventType.CLOSE_OVERLAY: {
        "reason": CloseOverlayReason,
    },
    UiEventType.OVERLAY_STEP_UP: {
        "target": OverlayType,
        "step": int,
    },
    UiEventType.OVERLAY_STEP_DOWN: {
        "target": OverlayType,
        "step": int,
    },
    UiEventType.SET_BRIGHTNESS_PCT: {
        "pct": int,
    },
    UiEventType.SET_ZOOM_LEVEL: {
        "zoom": int,
    },
    UiEventType.MAP_PAN_DELTA: {
        "dx_px": int,
        "dy_px": int,
    },
    UiEventType.MAP_RECENTER: {
        "timestamp_ms": int,
    },
    UiEventType.OPEN_SETTINGS: {
        "timestamp_ms": int,
    },
    UiEventType.CLOSE_SETTINGS: {
        "timestamp_ms": int,
    },
    UiEventType.SELECT_SETTING: {
        "setting": SettingKey,
    },
    UiEventType.ADJUST_SETTING: {
        "setting": SettingKey,
        "delta": int,
    },
    UiEventType.SET_MAP_PAN: {
        "pan_offset_px": tuple,
        "pan_active": bool,
    },
    UiEventType.TOGGLE_MAP_ORIENTATION: {
        "timestamp_ms": int,
    },
    UiEventType.SELECT_MAIN_MENU_CARD: {"card": MainMenuCard},
    UiEventType.ACTIVATE_MAIN_MENU_CARD: {"card": MainMenuCard},
    UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS: {"delta": int},
}

# --- Input Guard, Routing & I/O Boundary (BL-08) ---
# שכבת ולידציה (Guard), קוואנטיזציה לבהירות/זום ודחיית קלט לא תקין/חסום-מצב ללא קריסה.

BRIGHTNESS_MIN_PCT: int = 0
BRIGHTNESS_MAX_PCT: int = 100
BRIGHTNESS_LEVELS_PCT: tuple[int, ...] = (5, 20, 40, 60, 80, 100)
LOW_POWER_BRIGHTNESS_PCT: int = 20
SAFE_MODE_BRIGHTNESS_PCT: int = 5

ZOOM_MIN_LEVEL: int = 11
ZOOM_MAX_LEVEL: int = 16


def zoom_level_from_test_index(index: int) -> int:
    """Map the hardware-test z(0..5) command to zoom levels 11..16."""
    if isinstance(index, bool) or not isinstance(index, int):
        raise ValueError("zoom test index must be an integer")
    if not 0 <= index <= ZOOM_MAX_LEVEL - ZOOM_MIN_LEVEL:
        raise ValueError("zoom test index must be in 0..5")
    return ZOOM_MIN_LEVEL + index


LONG_PRESS_MIN_MS: int = 1000
BOTTOM_LONG_PRESS_MIN_MS: int = 1500
POWER_OFF_HOLD_MIN_MS: int = 4000
POWER_ON_HOLD_MIN_MS: int = POWER_OFF_HOLD_MIN_MS
TOP_SHORT_MIN_MS: int = 50
TOP_SHORT_MAX_MS: int = 499
TOP_STOP_LONG_MIN_MS: int = 1000
TOP_STOP_LONG_MAX_MS: int = 2999
BOTTOM_SHORT_MIN_MS: int = 50
BOTTOM_SHORT_MAX_MS: int = BOTTOM_LONG_PRESS_MIN_MS - 1
DEFAULT_OVERLAY_TIMEOUT_MS: int = 3000
DEFAULT_OVERLAY_STEP: int = 1


class GuardStatus(str, Enum):
    OK = "OK"
    IGNORED_IN_STATE = "IGNORED_IN_STATE"
    INVALID_PAYLOAD = "INVALID_PAYLOAD"


@dataclass(frozen=True)
class GuardResult:
    status: GuardStatus
    event: UiEvent | None = None
    reason: str = ""

    @property
    def accepted(self) -> bool:
        return self.status == GuardStatus.OK and self.event is not None


LONG_PRESS_EVENT_TYPES: set[UiEventType] = {
    ev for ev in UiEventType if "LONG" in ev.name
}

MAP_ACTIVE_STATES: set[str] = {
    "IDLE_NAV",
    "RECORDING",
    "PAUSED",
    "NAV_RECORDING",
    "NAV_PAUSED",
}
SETTINGS_OPEN_STATES: set[str] = {"MAIN_MENU", "NAV_RECORDING"}


def quantize_brightness_pct(raw_val: object) -> tuple[bool, int]:
    """ממיר ערך רציף או דיסקרטי למדרגה הקרובה מתוך BRIGHTNESS_LEVELS_PCT (ללא לוגיקה)."""
    if isinstance(raw_val, bool) or not isinstance(raw_val, (int, float)):
        return False, BRIGHTNESS_LEVELS_PCT[0]
    if not math.isfinite(float(raw_val)):
        return False, BRIGHTNESS_LEVELS_PCT[0]
    clamped = max(BRIGHTNESS_MIN_PCT, min(BRIGHTNESS_MAX_PCT, float(raw_val)))
    nearest = min(BRIGHTNESS_LEVELS_PCT, key=lambda lvl: (abs(lvl - clamped), lvl))
    return True, int(nearest)


def _clamp_int(val: object, low: int, high: int) -> tuple[bool, int]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False, low
    if not math.isfinite(float(val)):
        return False, low
    clamped = max(low, min(high, int(round(val))))
    return True, clamped


def guard_ui_event(event: UiEvent, current_state: str = "IDLE_NAV") -> GuardResult:
    """מאמת אירוע קלט מול חוזה ההודעה, מנרמל ערכים ומסנן קלט חסום-מצב ללא קריסה."""
    if not isinstance(event, UiEvent) or not isinstance(event.event_type, UiEventType):
        return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid UiEvent instance or type")
    if isinstance(event.timestamp_ms, bool) or not isinstance(event.timestamp_ms, int):
        return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid timestamp_ms")
    if event.timestamp_ms < 0:
        return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid timestamp_ms: must be >= 0")

    payload = dict(event.payload) if isinstance(event.payload, dict) else {}

    required_keys = UI_EVENT_PAYLOAD_SCHEMAS.get(event.event_type, ())
    for key in required_keys:
        if key not in payload or payload[key] is None:
            return GuardResult(GuardStatus.INVALID_PAYLOAD, reason=f"Missing required field: {key}")
        value = payload[key]
        expected_type = UI_EVENT_PAYLOAD_SCHEMAS[event.event_type][key]
        if key == "timestamp_ms":
            if isinstance(value, bool) or not isinstance(value, int):
                return GuardResult(
                    GuardStatus.INVALID_PAYLOAD,
                    reason="Invalid type for field: timestamp_ms",
                )
            if value <= 0:
                return GuardResult(
                    GuardStatus.INVALID_PAYLOAD,
                    reason="Invalid timestamp_ms: must be > 0",
                )
        if expected_type is int and key in ("pct", "brightness_pct", "zoom", "hold_ms"):
            valid_type = (
                not isinstance(value, bool)
                and isinstance(value, (int, float))
                and math.isfinite(float(value))
            )
        elif expected_type is int:
            valid_type = isinstance(value, int) and not isinstance(value, bool)
        else:
            valid_type = isinstance(value, expected_type)
        if not valid_type:
            return GuardResult(
                GuardStatus.INVALID_PAYLOAD,
                reason=f"Invalid type for field: {key}",
            )

    if event.event_type == UiEventType.OPEN_OVERLAY and payload.get("timeout_ms") is None:
        payload["timeout_ms"] = DEFAULT_OVERLAY_TIMEOUT_MS
    if event.event_type in (UiEventType.OVERLAY_STEP_UP, UiEventType.OVERLAY_STEP_DOWN) and payload.get("step") is None:
        payload["step"] = DEFAULT_OVERLAY_STEP
    if event.event_type in (UiEventType.ADJUST_SETTING, UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS) and payload.get("delta") not in (-1, 1):
        return GuardResult(
            GuardStatus.INVALID_PAYLOAD,
            reason="Invalid setting adjustment delta",
        )

    if event.event_type in LONG_PRESS_EVENT_TYPES:
        hold_ms = payload.get("hold_ms")
        if isinstance(hold_ms, bool) or not isinstance(hold_ms, int):
            return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid hold_ms for long press")
        minimum_hold_ms = (
            BOTTOM_LONG_PRESS_MIN_MS
            if event.event_type == UiEventType.BTN_BOTTOM_LONG
            else LONG_PRESS_MIN_MS
        )
        if hold_ms < minimum_hold_ms:
            return GuardResult(
                GuardStatus.IGNORED_IN_STATE,
                reason=f"Hold duration {hold_ms}ms < {minimum_hold_ms}ms",
            )

    for b_key in ("brightness_pct", "pct"):
        if b_key in payload:
            ok, b_level = quantize_brightness_pct(payload[b_key])
            if not ok:
                return GuardResult(GuardStatus.INVALID_PAYLOAD, reason=f"Invalid {b_key}")
            payload[b_key] = b_level

    if "zoom" in payload:
        ok, z = _clamp_int(payload["zoom"], ZOOM_MIN_LEVEL, ZOOM_MAX_LEVEL)
        if not ok:
            return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid zoom")
        payload["zoom"] = z

    if event.event_type == UiEventType.SET_MAP_PAN:
        pan = payload["pan_offset_px"]
        if (
            len(pan) != 2
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                for value in pan
            )
        ):
            return GuardResult(
                GuardStatus.INVALID_PAYLOAD,
                reason="Invalid pan_offset_px",
            )
        payload["pan_offset_px"] = (float(pan[0]), float(pan[1]))

    if event.event_type == UiEventType.SET_MAP_PAN:
        if current_state not in MAP_ACTIVE_STATES and current_state != "SETTINGS":
            return GuardResult(
                GuardStatus.IGNORED_IN_STATE,
                reason="Pan offset updates require navigation or settings",
            )
    elif event.event_type in (
        UiEventType.MAP_PAN_DELTA,
        UiEventType.MAP_RECENTER,
    ):
        if current_state not in MAP_ACTIVE_STATES:
            return GuardResult(
                GuardStatus.IGNORED_IN_STATE,
                reason=f"Map control ignored in state {current_state}",
            )
    if event.event_type == UiEventType.OPEN_SETTINGS and current_state not in SETTINGS_OPEN_STATES:
        return GuardResult(
            GuardStatus.IGNORED_IN_STATE,
            reason=f"Settings cannot be opened in state {current_state}",
        )
    if event.event_type in (
        UiEventType.CLOSE_SETTINGS,
        UiEventType.SELECT_SETTING,
        UiEventType.ADJUST_SETTING,
    ) and current_state != "SETTINGS":
        return GuardResult(
            GuardStatus.IGNORED_IN_STATE,
            reason=f"Settings control ignored in state {current_state}",
        )
    if event.event_type in (
        UiEventType.SELECT_MAIN_MENU_CARD,
        UiEventType.ACTIVATE_MAIN_MENU_CARD,
        UiEventType.ADJUST_MAIN_MENU_BRIGHTNESS,
    ) and current_state != "MAIN_MENU":
        return GuardResult(
            GuardStatus.IGNORED_IN_STATE,
            reason=f"Main menu control ignored in state {current_state}",
        )

    normalized_event = UiEvent(
        event_type=event.event_type,
        payload=payload,
        timestamp_ms=event.timestamp_ms,
    )
    return GuardResult(GuardStatus.OK, event=normalized_event)


# --- UI Event Router & Core Command Translation (BL-08 / TASK-11) ---
# ניתוב אירועי UI דרך ה-Guard ותרגומם לפקודות ליבה מוכנות לתור.


class RouteStatus(str, Enum):
    ROUTED = "ROUTED"
    IGNORED = "IGNORED"
    REJECTED = "REJECTED"


@dataclass(frozen=True)
class RouteResult:
    status: RouteStatus
    command_type: str | None = None
    payload: dict | None = None
    reason: str = ""

    @property
    def routed(self) -> bool:
        return self.status == RouteStatus.ROUTED and self.command_type is not None


UI_TO_CORE_COMMAND_MAP: dict[str, str] = {
    "TOGGLE_MAP_ORIENTATION": "TOGGLE_MAP_ORIENTATION",
    "TOGGLE_RECORD": "TOGGLE_RECORD",
    "STOP_RECORD": "STOP_RECORD",
    "RECENTER": "RECENTER",
    "PAN": "PAN",
    "CYCLE_BRIGHTNESS": "CYCLE_BRIGHTNESS",
    "SET_BRIGHTNESS": "SET_BRIGHTNESS",
    "OPEN_OVERLAY": "OPEN_OVERLAY",
    "CLOSE_OVERLAY": "CLOSE_OVERLAY",
    "OVERLAY_STEP_UP": "OVERLAY_STEP_UP",
    "OVERLAY_STEP_DOWN": "OVERLAY_STEP_DOWN",
    "TRANSITION": "TRANSITION",
    "RECOVER": "RECOVER",
    "ERROR": "ERROR",
    "MAP_PAN_DELTA": "PAN",
    "MAP_RECENTER": "RECENTER",
    "OPEN_SETTINGS": "OPEN_SETTINGS",
    "CLOSE_SETTINGS": "CLOSE_SETTINGS",
    "SELECT_SETTING": "SELECT_SETTING",
    "ADJUST_SETTING": "ADJUST_SETTING",
    "SET_MAP_PAN": "SET_MAP_PAN",
}


def route_ui_event(event: UiEvent, current_state: str = "IDLE_NAV") -> RouteResult:
    """מאמת אירוע דרך guard_ui_event ומתרגם אותו לפקודת ליבה מוכנה להזרקה לתור."""
    guarded = guard_ui_event(event, current_state=current_state)
    if guarded.status == GuardStatus.IGNORED_IN_STATE:
        return RouteResult(RouteStatus.IGNORED, reason=guarded.reason)
    if guarded.status != GuardStatus.OK or guarded.event is None:
        return RouteResult(RouteStatus.REJECTED, reason=guarded.reason)

    ev_name = guarded.event.event_type.name
    if ev_name == "BTN_TOP_LONG":
        hold_ms = guarded.event.payload["hold_ms"]
        if hold_ms <= TOP_STOP_LONG_MAX_MS:
            cmd_type = "STOP_RECORD"
        else:
            cmd_type = "BTN_TOP_LONG"
    elif (
        ev_name == "BTN_BOTTOM_LONG"
        and guarded.event.payload["hold_ms"] >= POWER_OFF_HOLD_MIN_MS
    ):
        cmd_type = "BTN_BOTTOM_POWER_OFF"
    else:
        cmd_type = UI_TO_CORE_COMMAND_MAP.get(ev_name, ev_name)
    return RouteResult(
        status=RouteStatus.ROUTED,
        command_type=cmd_type,
        payload=dict(guarded.event.payload),
    )


# --- GPS / Navigation Contracts & Output Snapshot (MSG-GPS-01..02, MSG-NAV-01..02, MSG-OUT-01) ---


class NavGpsStatus(str, Enum):
    """MSG-NAV-01: מצב פתרון הניווט/GPS המוחלט (GPS / IMU <= 300s / NAV_FAIL > 300s)."""

    GPS = "GPS"
    IMU = "IMU"
    NAV_FAIL = "NAV_FAIL"


class MapOrientation(str, Enum):
    HEAD_UP = "HEAD_UP"
    NORTH_UP = "NORTH_UP"


def validate_nav_gps_status(raw_status: object) -> tuple[bool, NavGpsStatus, str]:
    """מאמת סטטוס ניווט/GPS בגבול ההודעות ודוחה ערכים לא חוקיים ללא קריסה."""
    if isinstance(raw_status, NavGpsStatus):
        return True, raw_status, ""
    if isinstance(raw_status, str):
        normalized = raw_status.strip().upper()
        for member in NavGpsStatus:
            if member.value == normalized:
                return True, member, ""
    return False, NavGpsStatus.NAV_FAIL, f"Invalid NavGpsStatus value: {raw_status!r}"


@dataclass(frozen=True)
class GpsSample:
    """MSG-GPS-01: דגימת GPS מאוחדת (מקור UDP או קובץ GPX) המוזרמת דרך comm_and_io."""

    source: Literal["UDP", "GPX"]
    seq: int
    timestamp_sec: float
    lat: float
    lon: float
    alt_m: float = 0.0
    speed_mps: float = 0.0
    bearing_deg: float = 0.0
    valid: bool = True
    fix_quality: int | None = None
    satellites: int | None = None
    hdop: float | None = None
    geoid_sep_m: float | None = None
    utc_epoch_sec: float | None = None
    altitude_available: bool = True
    bearing_valid: bool = True
    speed_available: bool = True


@dataclass(frozen=True)
class SampleValidationResult:
    accepted: bool
    sample: GpsSample | None = None
    reason: str = ""


def validate_gps_sample(sample: object) -> SampleValidationResult:
    """מאמת דגימת GpsSample; דגימה פגומה נדחית מבלי לאפס את מונה אובדן ה-GPS."""
    if not isinstance(sample, GpsSample):
        return SampleValidationResult(False, reason="Expected GpsSample instance")
    if sample.source not in ("UDP", "GPX"):
        return SampleValidationResult(False, reason=f"Invalid GPS source: {sample.source!r}")
    if not isinstance(sample.seq, int) or isinstance(sample.seq, bool) or sample.seq < 0:
        return SampleValidationResult(False, reason=f"Invalid seq: {sample.seq!r}")
    if not sample.valid:
        return SampleValidationResult(False, reason="GPS sample marked valid=False")

    nums = (
        sample.timestamp_sec,
        sample.lat,
        sample.lon,
        sample.alt_m,
        sample.speed_mps,
        sample.bearing_deg,
    )
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in nums):
        return SampleValidationResult(False, reason="Non-finite or invalid numeric field in GpsSample")

    if float(sample.timestamp_sec) < 0.0:
        return SampleValidationResult(False, reason=f"Negative timestamp_sec: {sample.timestamp_sec}")
    if not (-90.0 <= float(sample.lat) <= 90.0):
        return SampleValidationResult(False, reason=f"Latitude out of range: {sample.lat}")
    if not (-180.0 <= float(sample.lon) <= 180.0):
        return SampleValidationResult(False, reason=f"Longitude out of range: {sample.lon}")
    if float(sample.speed_mps) < 0.0:
        return SampleValidationResult(False, reason=f"Negative speed_mps: {sample.speed_mps}")

    for name, value, maximum in (
        ("fix_quality", sample.fix_quality, 9),
        ("satellites", sample.satellites, 99),
    ):
        if value is not None and (isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= maximum):
            return SampleValidationResult(False, reason=f"Invalid {name}: {value!r}")
    for name, value in (("hdop", sample.hdop), ("geoid_sep_m", sample.geoid_sep_m),
                        ("utc_epoch_sec", sample.utc_epoch_sec)):
        if value is not None and (
            isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or (name != "geoid_sep_m" and value < 0)
        ):
            return SampleValidationResult(False, reason=f"Invalid {name}: {value!r}")
    if not isinstance(sample.altitude_available, bool):
        return SampleValidationResult(False, reason="Invalid altitude_available")
    if not isinstance(sample.bearing_valid, bool):
        return SampleValidationResult(False, reason="Invalid bearing_valid")
    if not isinstance(sample.speed_available, bool):
        return SampleValidationResult(False, reason="Invalid speed_available")

    normalized = GpsSample(
        source=sample.source,
        seq=int(sample.seq),
        timestamp_sec=float(sample.timestamp_sec),
        lat=float(sample.lat),
        lon=float(sample.lon),
        alt_m=float(sample.alt_m),
        speed_mps=float(sample.speed_mps),
        bearing_deg=float(sample.bearing_deg) % 360.0,
        valid=True,
        fix_quality=sample.fix_quality,
        satellites=sample.satellites,
        hdop=sample.hdop,
        geoid_sep_m=sample.geoid_sep_m,
        utc_epoch_sec=sample.utc_epoch_sec,
        altitude_available=sample.altitude_available,
        bearing_valid=sample.bearing_valid,
        speed_available=sample.speed_available,
    )
    return SampleValidationResult(True, sample=normalized)


@dataclass(frozen=True)
class NavTickInput:
    """MSG-GPS-02: קלט תזמון ודגימות לטיק בודד המועבר מהמתזמן אל nav_core.step()."""

    dt_sec: float
    sim_time_sec: float
    gps_samples: tuple[GpsSample, ...] = ()
    map_orientation: MapOrientation = MapOrientation.HEAD_UP
    zoom_level: int = 14
    pan_offset_px: tuple[float, float] = (0.0, 0.0)
    pan_active: bool = False
    viewport_width: int = 368
    gps_fix_lost: bool = False


@dataclass(frozen=True)
class TickInputValidationResult:
    valid: bool
    tick_input: NavTickInput | None = None
    rejected_samples: int = 0
    reason: str = ""


def validate_nav_tick_input(tick_input: object) -> TickInputValidationResult:
    """מאמת NavTickInput; דוחה dt_sec <= 0 או ערכים לא סופיים ומסנן דגימות GPS לא תקינות."""
    if not isinstance(tick_input, NavTickInput):
        return TickInputValidationResult(False, reason="Expected NavTickInput instance")

    dt_val = tick_input.dt_sec
    sim_t = tick_input.sim_time_sec
    if isinstance(dt_val, bool) or not isinstance(dt_val, (int, float)) or not math.isfinite(float(dt_val)):
        return TickInputValidationResult(False, reason="Invalid dt_sec type or non-finite")
    if float(dt_val) <= 0.0:
        return TickInputValidationResult(False, reason=f"Non-positive dt_sec ({dt_val}); hold last solution")

    if isinstance(sim_t, bool) or not isinstance(sim_t, (int, float)) or not math.isfinite(float(sim_t)) or float(sim_t) < 0.0:
        return TickInputValidationResult(False, reason=f"Invalid sim_time_sec: {sim_t!r}")

    orient = tick_input.map_orientation
    if isinstance(orient, str) and not isinstance(orient, MapOrientation):
        try:
            orient = MapOrientation(orient)
        except ValueError:
            return TickInputValidationResult(False, reason=f"Invalid map_orientation: {orient!r}")
    if not isinstance(orient, MapOrientation):
        return TickInputValidationResult(False, reason=f"Invalid map_orientation type: {orient!r}")

    zoom_ok, zoom_clamped = _clamp_int(tick_input.zoom_level, ZOOM_MIN_LEVEL, ZOOM_MAX_LEVEL)
    if not zoom_ok:
        return TickInputValidationResult(False, reason=f"Invalid zoom_level: {tick_input.zoom_level!r}")

    pan = tick_input.pan_offset_px
    if (
        not isinstance(pan, (tuple, list))
        or len(pan) != 2
        or any(isinstance(c, bool) or not isinstance(c, (int, float)) or not math.isfinite(float(c)) for c in pan)
    ):
        return TickInputValidationResult(False, reason=f"Invalid pan_offset_px: {pan!r}")
    if not isinstance(tick_input.pan_active, bool):
        return TickInputValidationResult(False, reason="Invalid pan_active")
    if not isinstance(tick_input.gps_fix_lost, bool):
        return TickInputValidationResult(False, reason="Invalid gps_fix_lost")
    viewport_width = tick_input.viewport_width
    if (
        isinstance(viewport_width, bool)
        or not isinstance(viewport_width, int)
        or viewport_width <= 0
    ):
        return TickInputValidationResult(False, reason="Invalid viewport_width")

    accepted_samples: list[GpsSample] = []
    rejected = 0
    for raw_sample in (tick_input.gps_samples or ()):
        chk = validate_gps_sample(raw_sample)
        if chk.accepted and chk.sample is not None:
            accepted_samples.append(chk.sample)
        else:
            rejected += 1

    normalized = NavTickInput(
        dt_sec=float(dt_val),
        sim_time_sec=float(sim_t),
        gps_samples=tuple(accepted_samples),
        map_orientation=orient,
        zoom_level=zoom_clamped,
        pan_offset_px=(float(pan[0]), float(pan[1])),
        pan_active=tick_input.pan_active,
        viewport_width=viewport_width,
        gps_fix_lost=tick_input.gps_fix_lost,
    )
    return TickInputValidationResult(True, tick_input=normalized, rejected_samples=rejected)


@dataclass(frozen=True)
class NavSolution:
    """MSG-NAV-02: פתרון ניווט ומצב GPS קשיח המוחזר מ-nav_core אל comm_and_io."""

    lat: float
    lon: float
    speed_kmh: float
    heading_deg: float
    distance_km: float = 0.0
    elev_gain_m: float = 0.0
    gps_status: NavGpsStatus = NavGpsStatus.GPS
    gps_lost_sec: float = 0.0
    pos_uncertainty_m: float = 0.0
    active_tiles: tuple[tuple[int, int, int], ...] = ()
    elevation_m: float | None = None


def validate_nav_solution(solution: object) -> tuple[bool, NavSolution | None, str]:
    """מאמת ש-NavSolution אינו מכיל NaN/Inf ובעל ערכים פיזיקליים וסטטוס תקינים."""
    if not isinstance(solution, NavSolution):
        return False, None, "Expected NavSolution instance"

    status_ok, status_enum, status_err = validate_nav_gps_status(solution.gps_status)
    if not status_ok:
        return False, None, status_err

    floats = (
        solution.lat,
        solution.lon,
        solution.speed_kmh,
        solution.heading_deg,
        solution.distance_km,
        solution.elev_gain_m,
        solution.gps_lost_sec,
        solution.pos_uncertainty_m,
    )
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in floats):
        return False, None, "Non-finite value detected in NavSolution"
    if solution.elevation_m is not None and (
        isinstance(solution.elevation_m, bool)
        or not isinstance(solution.elevation_m, (int, float))
        or not math.isfinite(float(solution.elevation_m))
    ):
        return False, None, "Invalid elevation in NavSolution"

    if not (-90.0 <= float(solution.lat) <= 90.0) or not (-180.0 <= float(solution.lon) <= 180.0):
        return False, None, "Coordinates out of bounds in NavSolution"
    if float(solution.gps_lost_sec) < 0.0 or float(solution.pos_uncertainty_m) < 0.0:
        return False, None, "Negative duration or uncertainty in NavSolution"

    tiles_list: list[tuple[int, int, int]] = []
    for item in (solution.active_tiles or ()):
        if (
            isinstance(item, (tuple, list))
            and len(item) == 3
            and all(isinstance(x, int) and not isinstance(x, bool) for x in item)
        ):
            tiles_list.append((int(item[0]), int(item[1]), int(item[2])))

    sanitized = NavSolution(
        lat=float(solution.lat),
        lon=float(solution.lon),
        speed_kmh=float(solution.speed_kmh),
        heading_deg=float(solution.heading_deg) % 360.0,
        distance_km=float(solution.distance_km),
        elev_gain_m=float(solution.elev_gain_m),
        gps_status=status_enum,
        gps_lost_sec=float(solution.gps_lost_sec),
        pos_uncertainty_m=float(solution.pos_uncertainty_m),
        active_tiles=tuple(tiles_list),
        elevation_m=None if solution.elevation_m is None else float(solution.elevation_m),
    )
    return True, sanitized, ""


class NavSolutionGuard:
    """שומר פתרון ניווט תקף אחרון למניעת השחתת תצוגה/GPX במקרה של פלט פגום מ-nav_core."""

    def __init__(self, initial_solution: NavSolution | None = None):
        self._last_valid: NavSolution | None = None
        self.fault_count: int = 0
        self.last_error: str = ""
        if initial_solution is not None:
            ok, clean, _ = validate_nav_solution(initial_solution)
            if ok and clean is not None:
                self._last_valid = clean

    @property
    def last_valid(self) -> NavSolution | None:
        return self._last_valid

    def accept_or_fallback(self, candidate: object) -> NavSolution | None:
        ok, clean, reason = validate_nav_solution(candidate)
        if ok and clean is not None:
            self._last_valid = clean
            self.last_error = ""
            return clean
        self.fault_count += 1
        self.last_error = reason
        return self._last_valid


@dataclass(frozen=True)
class RenderSnapshot:
    """MSG-OUT-01: תמונת מצב קשיחה מ-Core ל-UI (מורכבת ב-comm_and_io)."""

    state: str = "IDLE_NAV"
    batt_pct: int = 100
    charger_connected: bool = False
    gps_status: NavGpsStatus = NavGpsStatus.GPS
    gps_lost_sec: float = 0.0
    pos_uncertainty_m: float = 0.0
    lat: float = 0.0
    lon: float = 0.0
    heading_deg: float = 0.0
    map_orientation: str = MapOrientation.HEAD_UP.value  # "HEAD_UP" | "NORTH_UP"
    rec_state: str = "IDLE"  # "IDLE"/"IDLE_NAV" | "REC"/"RECORDING" | "PAUSE"/"PAUSED"
    distance_km: float = 0.0
    speed_kmh: float = 0.0
    elev_gain_m: float = 0.0
    brightness_pct: int = 80
    zoom: int = 14
    active_overlay: OverlayType = OverlayType.NONE
    pan_active: bool = False
    pan_offset_px: tuple[float, float] = (0.0, 0.0)
    settings_selection: SettingKey = SettingKey.BRIGHTNESS
    page: str = "MAP"
    elevation_m: float | None = None
    boot_progress: float = 0.0
    recording_elapsed_sec: float = 0.0
    power_level: str = "NORMAL"
    main_menu_selection: MainMenuCard = MainMenuCard.NAVIGATION
    clock_hhmm: str | None = None

    @property
    def battery_pct(self) -> int:
        return self.batt_pct


def clock_hhmm_from_timestamp(timestamp: object, *, elapsed_sec: float = 0.0) -> str | None:
    """Format a UTC timestamp or deterministic simulation time as HH:MM."""
    if isinstance(timestamp, datetime):
        try:
            utc = (timestamp.astimezone(timezone.utc) if timestamp.utcoffset() is not None
                   else timestamp.replace(tzinfo=timezone.utc))
            seconds = (utc - datetime(1970, 1, 1, tzinfo=timezone.utc)).total_seconds()
        except (OverflowError, ValueError):
            return None
    elif isinstance(timestamp, (int, float)) and not isinstance(timestamp, bool):
        try:
            seconds = float(timestamp)
        except OverflowError:
            return None
    else:
        return None
    if (not math.isfinite(seconds) or isinstance(elapsed_sec, bool)
            or not isinstance(elapsed_sec, (int, float))):
        return None
    try:
        if not math.isfinite(elapsed_sec):
            return None
    except OverflowError:
        return None
    day_seconds = (seconds % 86400 + elapsed_sec % 86400) % 86400
    total_minutes = int(day_seconds // 60)
    return f"{total_minutes // 60:02d}:{total_minutes % 60:02d}"


def _validated_pan_offset(pan_offset_px: object) -> tuple[float, float]:
    if (
        not isinstance(pan_offset_px, (tuple, list))
        or len(pan_offset_px) != 2
        or any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(float(value))
            for value in pan_offset_px
        )
    ):
        raise ValueError(f"Invalid pan_offset_px: {pan_offset_px!r}")
    return float(pan_offset_px[0]), float(pan_offset_px[1])


def _validated_setting_key(setting: object) -> SettingKey:
    if isinstance(setting, SettingKey):
        return setting
    if isinstance(setting, str):
        try:
            return SettingKey(setting)
        except ValueError:
            pass
    raise ValueError(f"Invalid settings selection: {setting!r}")


def _validated_main_menu_card(card: MainMenuCard | str) -> MainMenuCard:
    try:
        return MainMenuCard(card)
    except ValueError as exc:
        raise ValueError(f"Invalid main_menu_selection: {card!r}") from exc


def build_render_snapshot(
    solution: NavSolution | None,
    *,
    state: str = "IDLE_NAV",
    batt_pct: int | float = 100,
    charger_connected: bool = False,
    map_orientation: MapOrientation | str = MapOrientation.HEAD_UP,
    rec_state: str = "IDLE",
    brightness_pct: int = 80,
    zoom: int = 14,
    active_overlay: OverlayType = OverlayType.NONE,
    pan_active: bool = False,
    pan_offset_px: tuple[float, float] = (0.0, 0.0),
    settings_selection: SettingKey = SettingKey.BRIGHTNESS,
    fallback_snapshot: RenderSnapshot | None = None,
    recording_elapsed_sec: float = 0.0,
    power_level: str = "NORMAL",
    main_menu_selection: MainMenuCard | str = MainMenuCard.NAVIGATION,
    clock_hhmm: str | None = None,
) -> RenderSnapshot:
    """מרכיב RenderSnapshot קשיח מ-NavSolution ומצב המערכת, עם fallback בטוח בעת שגיאת פלט."""
    if (isinstance(recording_elapsed_sec, bool)
            or not isinstance(recording_elapsed_sec, (int, float))
            or not math.isfinite(recording_elapsed_sec)
            or recording_elapsed_sec < 0):
        raise ValueError("recording_elapsed_sec must be finite and non-negative")
    if power_level not in ("NORMAL", "LOW_POWER", "SAFE_MODE"):
        raise ValueError(f"Invalid power_level: {power_level!r}")
    if clock_hhmm is not None and not isinstance(clock_hhmm, str):
        raise ValueError("clock_hhmm must be a string or None")
    clean_main_menu_selection = _validated_main_menu_card(main_menu_selection)
    if solution is None:
        if fallback_snapshot is not None:
            return fallback_snapshot
        clean_pan_offset = _validated_pan_offset(pan_offset_px)
        return RenderSnapshot(
            state=str(state),
            batt_pct=max(0, min(100, int(round(float(batt_pct))))),
            charger_connected=bool(charger_connected),
            gps_status=NavGpsStatus.NAV_FAIL,
            map_orientation=map_orientation.value if isinstance(map_orientation, MapOrientation) else str(map_orientation),
            rec_state=str(rec_state),
            recording_elapsed_sec=float(recording_elapsed_sec),
            power_level=power_level,
            main_menu_selection=clean_main_menu_selection,
            clock_hhmm=clock_hhmm,
            brightness_pct=max(0, min(100, int(brightness_pct))),
            zoom=max(ZOOM_MIN_LEVEL, min(ZOOM_MAX_LEVEL, int(zoom))),
            active_overlay=active_overlay if isinstance(active_overlay, OverlayType) else OverlayType.NONE,
            pan_active=bool(pan_active),
            pan_offset_px=clean_pan_offset,
            settings_selection=_validated_setting_key(settings_selection),
        )

    ok, clean, _ = validate_nav_solution(solution)
    if not ok or clean is None:
        if fallback_snapshot is not None:
            return fallback_snapshot
        raise ValueError("Invalid NavSolution passed to build_render_snapshot with no fallback_snapshot")

    orient_str = (
        map_orientation.value
        if isinstance(map_orientation, MapOrientation)
        else str(map_orientation)
    )
    batt_int = max(0, min(100, int(round(float(batt_pct))))) if math.isfinite(float(batt_pct)) else 0
    clean_pan_offset = _validated_pan_offset(pan_offset_px)

    return RenderSnapshot(
        state=str(state),
        batt_pct=batt_int,
        charger_connected=bool(charger_connected),
        gps_status=clean.gps_status,
        gps_lost_sec=clean.gps_lost_sec,
        pos_uncertainty_m=clean.pos_uncertainty_m,
        lat=clean.lat,
        lon=clean.lon,
        heading_deg=clean.heading_deg,
        map_orientation=orient_str,
        rec_state=str(rec_state),
        recording_elapsed_sec=float(recording_elapsed_sec),
        power_level=power_level,
        main_menu_selection=clean_main_menu_selection,
        clock_hhmm=clock_hhmm,
        distance_km=clean.distance_km,
        speed_kmh=clean.speed_kmh,
        elev_gain_m=clean.elev_gain_m,
        elevation_m=clean.elevation_m,
        brightness_pct=max(0, min(100, int(brightness_pct))),
        zoom=max(ZOOM_MIN_LEVEL, min(ZOOM_MAX_LEVEL, int(zoom))),
        active_overlay=active_overlay if isinstance(active_overlay, OverlayType) else OverlayType.NONE,
        pan_active=bool(pan_active),
        pan_offset_px=clean_pan_offset,
        settings_selection=_validated_setting_key(settings_selection),
    )


def capture_solution_snapshot(
    candidate_solution: NavSolution | object | None,
    guard: NavSolutionGuard | None = None,
    fallback_snapshot: RenderSnapshot | None = None,
    **snapshot_kwargs: Any,
) -> RenderSnapshot:
    """Safely capture a nav solution through the guard and build a render snapshot."""
    solution_guard = guard if isinstance(guard, NavSolutionGuard) else NavSolutionGuard()
    accepted_solution = solution_guard.accept_or_fallback(candidate_solution)

    try:
        return build_render_snapshot(
            accepted_solution,
            fallback_snapshot=fallback_snapshot,
            **snapshot_kwargs,
        )
    except (TypeError, ValueError):
        if fallback_snapshot is not None:
            return fallback_snapshot
        return build_render_snapshot(None, fallback_snapshot=None, **snapshot_kwargs)


@dataclass
class SimMessage:
    msg_type: str
    payload: dict = field(default_factory=dict)
    sim_time_s: float = 0.0


class DeterministicCommandQueue:
    """תור הודעות/אירועים דטרמיניסטי לעיבוד בטיק הסימולציה."""

    def __init__(self, max_queue_len: int = 256):
        self.max_queue_len = max_queue_len
        self._queue: deque[SimMessage] = deque()
        self.dropped_count = 0

    def push(
        self,
        msg: SimMessage | str,
        payload: dict | None = None,
        timestamp_sec: float = 0.0,
        sim_time_s: float | None = None,
    ) -> bool:
        if isinstance(msg, str):
            msg = SimMessage(
                msg_type=msg,
                payload={} if payload is None else payload,
                sim_time_s=timestamp_sec if sim_time_s is None else sim_time_s,
            )
        if len(self._queue) >= self.max_queue_len:
            self.dropped_count += 1
            return False
        self._queue.append(msg)
        return True

    def pop_all(self) -> list[SimMessage]:
        items = list(self._queue)
        self._queue.clear()
        return items

    def __len__(self) -> int:
        return len(self._queue)


def read_last_known_position(path: Path | str) -> tuple[float, float, float | None]:
    """Read and validate a saved position before passing it to navigation."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("Saved position must be a JSON object")
    lat = float(data["lat"])
    lon = float(data["lon"])
    if not math.isfinite(lat) or not math.isfinite(lon) or not (-90 <= lat <= 90 and -180 <= lon <= 180):
        raise ValueError("Saved position contains invalid coordinates")
    alt_m = data.get("alt_m")
    if alt_m is not None:
        alt_m = float(alt_m)
        if not math.isfinite(alt_m):
            raise ValueError("Saved position contains invalid altitude")
    return lat, lon, alt_m


def point_dict_to_gps_sample(
    pt: dict[str, Any],
    *,
    source: Literal["UDP", "GPX"],
    seq: int,
    timestamp_sec: float,
    valid: bool = True,
) -> GpsSample:
    """ממיר מילון נקודת GPS (מ-UDP או GPX) ל-GpsSample (MSG-GPS-01)."""
    alt_raw = pt.get("ele", pt.get("alt_m"))
    speed_raw = pt.get("speed_mps")
    bearing_raw = pt.get("bearing_deg", pt.get("heading_deg"))

    return GpsSample(
        source=source,
        seq=int(seq),
        timestamp_sec=float(timestamp_sec),
        lat=float(pt.get("lat", math.nan)),
        lon=float(pt.get("lon", math.nan)),
        alt_m=float(alt_raw) if alt_raw is not None else 0.0,
        speed_mps=float(speed_raw) if speed_raw is not None else 0.0,
        bearing_deg=float(bearing_raw) if bearing_raw is not None else 0.0,
        valid=bool(valid),
        fix_quality=pt.get("fix_quality"),
        satellites=pt.get("satellites"),
        hdop=pt.get("hdop"),
        geoid_sep_m=pt.get("geoid_sep_m"),
        utc_epoch_sec=pt.get("utc_epoch_sec"),
        altitude_available=alt_raw is not None and bool(pt.get("has_altitude", True)),
        bearing_valid=pt.get("bearing_valid", bearing_raw is not None and pt.get("has_rmc", True)),
        speed_available=pt.get("speed_available", speed_raw is not None and pt.get("has_rmc", True)),
    )


class UdpGpsBridge:
    """גשר קליטת GPS מ-LiveGpsUdpReceiver אל תור הפקודות הדטרמיניסטי (שומר תאימות לאחור)."""

    def __init__(self, udp_receiver, command_queue: DeterministicCommandQueue | None = None):
        self.udp_receiver = udp_receiver
        self.command_queue = command_queue
        self._last_seq = 0
        self.packets_forwarded = 0
        self.rejected_samples = 0
        self.last_sample: GpsSample | None = None
        self.gps_fix_lost = False

    def start(self):
        if self.udp_receiver is not None and hasattr(self.udp_receiver, "start"):
            self.udp_receiver.start()

    def stop(self):
        if self.udp_receiver is not None and hasattr(self.udp_receiver, "stop"):
            self.udp_receiver.stop()

    def poll_samples(self, sim_time_s: float = 0.0) -> list[GpsSample]:
        """מחזיר רשימת דגימות GpsSample חדשות ותקינות שהתקבלו בטיק הנוכחי."""
        if self.udp_receiver is None:
            return []
        snap = self.udp_receiver.get_snapshot() or {}
        self.gps_fix_lost = snap.get("status") is not None and not snap.get("valid", True)
        pt = snap.get("point")
        seq = snap.get("seq", 0)
        if pt is None or seq == self._last_seq:
            return []

        self._last_seq = seq
        candidate = point_dict_to_gps_sample(
            pt,
            source="UDP",
            seq=int(seq) if isinstance(seq, int) and not isinstance(seq, bool) else self.packets_forwarded + 1,
            timestamp_sec=float(sim_time_s),
            valid=bool(snap.get("valid", True)),
        )
        chk = validate_gps_sample(candidate)
        if not chk.accepted or chk.sample is None:
            self.rejected_samples += 1
            return []

        self.packets_forwarded += 1
        self.last_sample = chk.sample
        return [chk.sample]

    def poll(self, sim_time_s: float = 0.0) -> dict | None:
        if self.udp_receiver is None:
            return None
        snap = self.udp_receiver.get_snapshot()
        pt = snap.get("point")
        seq = snap.get("seq", 0)
        if pt is not None and seq != self._last_seq:
            samples = self.poll_samples(sim_time_s=sim_time_s)
            if samples and self.command_queue is not None:
                sample = samples[0]
                self.command_queue.push(
                    SimMessage(
                        msg_type="GPS_FIX",
                        payload={
                            "point": pt,
                            "seq": seq,
                            "age_sec": snap.get("age_sec", 0.0),
                            "gps_sample": sample,
                        },
                        sim_time_s=sim_time_s,
                    )
                )
        return snap


class GpxStreamBridge:
    """מזרים נקודות מקובץ GPX דרך comm_and_io לפי קידום הזמן (sim_time_sec) של המתזמן."""

    def __init__(self, points: list[dict[str, Any]], tick_seconds: float = 0.5, loop: bool = True):
        self.points = list(points)
        self.tick_seconds = max(1e-3, float(tick_seconds))
        self.loop = bool(loop)
        self.active = False
        self._accum_sec = 0.0
        self._index = 0
        self._seq = 0
        self._started = False
        self.rejected_samples = 0

    def start(self, reset: bool = False):
        self.active = True
        if reset:
            self.reset()

    def stop(self):
        self.active = False

    def reset(self):
        self._accum_sec = 0.0
        self._index = 0
        self._seq = 0
        self._started = False

    @property
    def current_index(self) -> int:
        return self._index

    def _emit_current(self, sim_time_sec: float) -> GpsSample | None:
        if not self.points:
            return None
        pt = self.points[self._index]
        self._seq += 1
        candidate = point_dict_to_gps_sample(
            pt,
            source="GPX",
            seq=self._seq,
            timestamp_sec=float(sim_time_sec),
            valid=True,
        )
        chk = validate_gps_sample(candidate)
        if not chk.accepted or chk.sample is None:
            self.rejected_samples += 1
            return None
        return chk.sample

    def poll_samples(self, dt_sec: float, sim_time_sec: float = 0.0) -> list[GpsSample]:
        """מקדם זרם GPX לפי dt_sec המוזרם מהמתזמן; לא מקדם כלל אם dt_sec <= 0."""
        if not self.active or not self.points:
            return []
        if isinstance(dt_sec, bool) or not isinstance(dt_sec, (int, float)) or not math.isfinite(float(dt_sec)) or float(dt_sec) <= 0.0:
            return []

        emitted: list[GpsSample] = []
        if not self._started:
            self._started = True
            first_sample = self._emit_current(sim_time_sec)
            if first_sample is not None:
                emitted.append(first_sample)

        self._accum_sec += float(dt_sec)
        while self._accum_sec >= self.tick_seconds:
            self._accum_sec -= self.tick_seconds
            if self._index < len(self.points) - 1:
                self._index += 1
            elif self.loop:
                self._index = 0
            else:
                self.active = False
                break

            nxt = self._emit_current(sim_time_sec)
            if nxt is not None:
                emitted.append(nxt)

        return emitted


class GpsStreamMux:
    """מאחד הזרמת GPS מ-UDP ו/או מ-GPX אל NavTickInput עבור nav_core.step()."""

    def __init__(
        self,
        udp_bridge: UdpGpsBridge | None = None,
        gpx_bridge: GpxStreamBridge | None = None,
    ):
        self.udp_bridge = udp_bridge
        self.gpx_bridge = gpx_bridge
        self.use_live_gps: bool = False

    def set_live_gps(self, enabled: bool):
        self.use_live_gps = bool(enabled)

    def collect_samples(self, dt_sec: float, sim_time_sec: float = 0.0) -> tuple[GpsSample, ...]:
        samples: list[GpsSample] = []
        if self.use_live_gps:
            if self.udp_bridge is not None:
                samples.extend(self.udp_bridge.poll_samples(sim_time_s=sim_time_sec))
        else:
            if self.gpx_bridge is not None:
                samples.extend(self.gpx_bridge.poll_samples(dt_sec=dt_sec, sim_time_sec=sim_time_sec))
        return tuple(samples)

    def build_tick_input(
        self,
        *,
        dt_sec: float,
        sim_time_sec: float,
        map_orientation: MapOrientation | str = MapOrientation.HEAD_UP,
        zoom_level: int = 14,
        pan_offset_px: tuple[float, float] = (0.0, 0.0),
    ) -> NavTickInput:
        orient = (
            map_orientation
            if isinstance(map_orientation, MapOrientation)
            else MapOrientation(str(map_orientation))
        )
        samples = self.collect_samples(dt_sec=dt_sec, sim_time_sec=sim_time_sec)
        return NavTickInput(
            dt_sec=float(dt_sec),
            sim_time_sec=float(sim_time_sec),
            gps_samples=samples,
            map_orientation=orient,
            zoom_level=int(zoom_level),
            pan_offset_px=(float(pan_offset_px[0]), float(pan_offset_px[1])),
            gps_fix_lost=bool(self.use_live_gps and self.udp_bridge and self.udp_bridge.gps_fix_lost),
        )


def create_live_gps_stream_mux(
    host: str = "0.0.0.0",
    port: int = 11123,
) -> tuple[GpsStreamMux, UdpGpsBridge]:
    """Start the Wi-Fi NMEA receiver and return its GPS-sample stream."""
    try:
        from .gps_udp_receiver import LiveGpsUdpReceiver
    except ImportError:
        from gps_udp_receiver import LiveGpsUdpReceiver

    bridge = UdpGpsBridge(LiveGpsUdpReceiver(host=host, port=port))
    bridge.start()
    mux = GpsStreamMux(udp_bridge=bridge)
    mux.set_live_gps(True)
    return mux, bridge


class GpxRecorder:
    """מקליט מסלול לקובץ GPX 1.1 תקני."""

    def __init__(self, out_dir: Path, creator: str = "AMOLED-1.8-NavSim"):
        self.out_dir = Path(out_dir)
        self.creator = creator
        self.file_path: Path | None = None
        self._fp = None
        self._temp_path: Path | None = None
        self._last_time: datetime | None = None
        self.active = False
        self.paused = False
        self.points_written = 0

    def start_new(self) -> Path | None:
        self.close()
        self.out_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        self.file_path = self.out_dir / f"ride_{stamp}.gpx"
        handle = tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=self.out_dir, prefix=".ride_", suffix=".tmp",
            delete=False,
        )
        self._fp = handle
        self._temp_path = Path(handle.name)
        self._last_time = None

        created_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        safe_creator = saxutils.quoteattr(self.creator)

        self._fp.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        self._fp.write(
            f'<gpx version="1.1" creator={safe_creator} '
            'xmlns="http://www.topografix.com/GPX/1/1" '
            'xmlns:gpxtpx="http://www.garmin.com/xmlschemas/TrackPointExtension/v1" '
            'xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" '
            'xsi:schemaLocation="http://www.topografix.com/GPX/1/1 '
            'http://www.topografix.com/GPX/1/1/gpx.xsd">\n'
        )
        self._fp.write("  <metadata>\n")
        self._fp.write(f"    <time>{created_iso}</time>\n")
        self._fp.write("  </metadata>\n")
        self._fp.write("  <trk>\n")
        self._fp.write(f"    <name>Ride {stamp}</name>\n")
        self._fp.write("    <type>cycling</type>\n")
        self._fp.write("    <trkseg>\n")
        self._fp.flush()

        self.active = True
        self.paused = False
        self.points_written = 0
        print(f"[GPX] Started recording to: {self.file_path}")
        return self.file_path

    def set_paused(self, is_paused: bool):
        if not self.active:
            return
        self.paused = is_paused
        if self._fp is not None:
            self._fp.flush()
        print(f"[GPX] {'Paused' if is_paused else 'Resumed'} recording")

    def record_point(self, pt: dict):
        if not self.active or self.paused or self._fp is None:
            return

        lat = float(pt["lat"])
        lon = float(pt["lon"])
        ele = pt.get("ele")
        raw_time = pt.get("time")

        if not math.isfinite(lat) or not -90 <= lat <= 90 or not math.isfinite(lon) or not -180 <= lon <= 180:
            raise ValueError("Invalid GPX coordinates")
        if ele is not None and not math.isfinite(float(ele)):
            raise ValueError("Invalid GPX elevation")
        if isinstance(raw_time, str):
            raw_time = datetime.fromisoformat(raw_time.replace("Z", "+00:00"))
        elif isinstance(raw_time, (int, float)) and not isinstance(raw_time, bool):
            try:
                raw_time = datetime.fromtimestamp(raw_time, timezone.utc)
            except (ValueError, OverflowError, OSError) as exc:
                raise ValueError("Invalid GPX timestamp") from exc
        if isinstance(raw_time, datetime):
            if raw_time.tzinfo is None or raw_time.utcoffset() is None:
                raise ValueError("GPX timestamp must include a timezone")
            dt_utc = raw_time.astimezone(timezone.utc)
        else:
            raise ValueError("GPX point requires a UTC timestamp")
        if self._last_time is not None and dt_utc <= self._last_time:
            raise ValueError("GPX timestamps must be strictly increasing")

        extensions = []
        for key, tag in (("temperature", "atemp"), ("heart_rate", "hr"), ("cadence", "cad")):
            value = pt.get(key)
            if value is None:
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"Invalid GPX {key}")
            if key != "temperature" and (int(value) != value or not 0 <= value <= 255):
                raise ValueError(f"Invalid GPX {key}")
            extensions.append(f"<gpxtpx:{tag}>{value}</gpxtpx:{tag}>")

        iso_time = dt_utc.isoformat(timespec="microseconds").replace("+00:00", "Z")
        self._fp.write(f'        <trkpt lat="{lat:.7f}" lon="{lon:.7f}">\n')
        if ele is not None:
            self._fp.write(f"          <ele>{float(ele):.1f}</ele>\n")
        self._fp.write(f"          <time>{iso_time}</time>\n")
        if extensions:
            self._fp.write("          <extensions><gpxtpx:TrackPointExtension>")
            self._fp.write("".join(extensions))
            self._fp.write("</gpxtpx:TrackPointExtension></extensions>\n")
        self._fp.write("        </trkpt>\n")
        self.points_written += 1
        self._last_time = dt_utc

        if self.points_written % 5 == 0:
            self._fp.flush()

    def close(self) -> Path | None:
        saved_path = self.file_path
        if self._fp is None and self._temp_path is not None:
            raise RuntimeError(f"GPX finalization failed; temporary file retained: {self._temp_path}")
        if self._fp is not None:
            try:
                self._fp.write("      </trkseg>\n")
                self._fp.write("    </trk>\n")
                self._fp.write("</gpx>\n")
                self._fp.flush()
                os.fsync(self._fp.fileno())
            finally:
                try:
                    self._fp.close()
                finally:
                    self._fp = None
                    self.active = False
                    self.paused = False
            if self._temp_path is None or saved_path is None:
                raise RuntimeError("GPX recorder has no finalization path")
            os.replace(self._temp_path, saved_path)
            self._temp_path = None
            print(f"[GPX] Saved {self.points_written} points to: {saved_path}")
        self.active = False
        self.paused = False
        return saved_path


def calc_bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    d_lambda = math.radians(lon2 - lon1)

    y = math.sin(d_lambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(d_lambda)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


class GpxTrackLoader:
    """טוען נקודות GPX ומחשב מהירות וכיוון לכל נקודה."""

    def __init__(self, gpx_path: Path | str):
        self.gpx_path = Path(gpx_path)
        self.points: list[dict] = []

    def load(self) -> list[dict]:
        with self.gpx_path.open("r", encoding="utf-8") as file:
            gpx = gpxpy.parse(file)

        raw_points = [
            point
            for track in gpx.tracks
            for segment in track.segments
            for point in segment.points
        ]
        if not raw_points:
            raise ValueError(f"לא נמצאו נקודות מסלול בקובץ: {self.gpx_path}")

        points = []
        for index, point in enumerate(raw_points):
            speed_mps = 0.0
            bearing_deg = 0.0

            if index > 0:
                previous = raw_points[index - 1]
                distance_m = geodesic(
                    (previous.latitude, previous.longitude),
                    (point.latitude, point.longitude),
                ).meters
                bearing_deg = calc_bearing_deg(
                    previous.latitude,
                    previous.longitude,
                    point.latitude,
                    point.longitude,
                )
                if previous.time and point.time:
                    elapsed_sec = (point.time - previous.time).total_seconds()
                    if elapsed_sec > 0:
                        speed_mps = distance_m / elapsed_sec
            elif len(raw_points) > 1:
                next_point = raw_points[1]
                bearing_deg = calc_bearing_deg(
                    point.latitude,
                    point.longitude,
                    next_point.latitude,
                    next_point.longitude,
                )

            points.append({
                "lat": point.latitude,
                "lon": point.longitude,
                "ele": point.elevation if point.elevation is not None else 0.0,
                "has_altitude": point.elevation is not None,
                "time": point.time,
                "speed_mps": speed_mps,
                "bearing_deg": bearing_deg,
            })

        self.points = points
        return points

    __call__ = load


def load_track_points(gpx_path: Path | str) -> list[dict]:
    return GpxTrackLoader(gpx_path).load()


def voltage_to_battery_pct(
    voltage_v: float,
    v_min: float = 2.0,
    v_twenty_pct: float = 4.8,
    v_max: float = 24.0,
) -> float:
    """
    ממיר מתח סוללה (V) לאחוז סוללה (0..100%) ללא לוגיקת מצבים.
    נקודת ה-20% מוגדרת ב-v_twenty_pct (ברירת מחדל 4.8V) והמקסימום ב-v_max (24.0V).
    """
    v = float(voltage_v)
    if v <= v_min:
        return 0.0
    if v >= v_max:
        return 100.0
    if v <= v_twenty_pct:
        span = max(1e-9, v_twenty_pct - v_min)
        pct = ((v - v_min) / span) * 20.0
    else:
        span = max(1e-9, v_max - v_twenty_pct)
        pct = 20.0 + ((v - v_twenty_pct) / span) * 80.0
    return max(0.0, min(100.0, pct))


def read_charger_connected(charger_state: bool | None = None, source_fn=None) -> bool:
    """
    קריאת מצב מטען חיצוני (bool) ללא לוגיקת מצבים או מודל סוללה.
    """
    if callable(source_fn):
        return bool(source_fn())
    return bool(charger_state)


class TileStoreAdapter:
    """מתאם טעינת אריחים עם תמיכה בהזרקת תקלות/עיכובי SD ללא תלות ב-pygame."""

    def __init__(
        self,
        tile_loader_fn=None,
        inject_missing_tiles: set[tuple[int, int, int]] | None = None,
        sd_delay_ms: float = 0.0,
    ):
        self._tile_loader_fn = tile_loader_fn
        self.missing_tiles = set(inject_missing_tiles or set())
        self.sd_delay_ms = max(0.0, sd_delay_ms)

    def load_tile(self, key: tuple[int, int, int]):
        if self.sd_delay_ms > 0.0:
            time.sleep(self.sd_delay_ms / 1000.0)
        if key in self.missing_tiles:
            return None
        if self._tile_loader_fn is not None:
            return self._tile_loader_fn(key)
        return {"tile_key": key, "status": "placeholder"}


# --- I/O Sampling & Boundary Adapter (BL-08 / TASK-11) ---
# הפרדת דגימות קלט/חיישנים והזרקה לתור הפקודות מחוץ ללולאת התצוגה.


@dataclass
class IoSampleInput:
    """דגימת קלט גולמית לטיק בודד ללא תלות בספריית UI או לוגיקת מצבים."""

    raw_events: list[tuple[UiEventType, dict[str, Any], int]] = field(default_factory=list)
    voltage_v: float | None = None
    charger_state: bool | None = None


@dataclass(frozen=True)
class IoTickSummary:
    routed_count: int = 0
    ignored_count: int = 0
    rejected_count: int = 0
    battery_pct: float | None = None
    charger_connected: bool | None = None


class IoBoundaryAdapter:
    """מתאם מרכזי ב-comm_and_io לדגימת I/O, ניתוב אירועים והזרקה ל-DeterministicCommandQueue."""

    def __init__(
        self,
        command_queue: DeterministicCommandQueue,
        charger_source_fn=None,
    ):
        self.command_queue = command_queue
        self.charger_source_fn = charger_source_fn
        self.total_routed = 0
        self.total_ignored = 0
        self.total_rejected = 0

    def sample_and_route(
        self,
        sample: IoSampleInput,
        current_state: str = "IDLE_NAV",
        sim_time_s: float = 0.0,
    ) -> IoTickSummary:
        routed = 0
        ignored = 0
        rejected = 0

        for ev_type, payload, ts_ms in sample.raw_events:
            ui_ev = UiEvent(
                event_type=ev_type,
                timestamp_ms=int(ts_ms),
                payload=dict(payload) if isinstance(payload, dict) else {},
            )
            res = route_ui_event(ui_ev, current_state=current_state)
            if res.status == RouteStatus.ROUTED and res.command_type is not None:
                self.command_queue.push(
                    SimMessage(
                        msg_type=res.command_type,
                        payload=res.payload or {},
                        sim_time_s=sim_time_s,
                    )
                )
                routed += 1
            elif res.status == RouteStatus.IGNORED:
                ignored += 1
            else:
                rejected += 1

        batt_pct = (
            voltage_to_battery_pct(sample.voltage_v)
            if sample.voltage_v is not None
            else None
        )
        charger_conn = (
            read_charger_connected(
                charger_state=sample.charger_state,
                source_fn=self.charger_source_fn,
            )
            if (sample.charger_state is not None or callable(self.charger_source_fn))
            else None
        )

        self.total_routed += routed
        self.total_ignored += ignored
        self.total_rejected += rejected

        return IoTickSummary(
            routed_count=routed,
            ignored_count=ignored,
            rejected_count=rejected,
            battery_pct=batt_pct,
            charger_connected=charger_conn,
        )