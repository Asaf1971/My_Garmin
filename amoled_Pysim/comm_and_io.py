from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
import math
import time
import xml.sax.saxutils as saxutils

import gpxpy
from geopy.distance import geodesic

from enum import Enum
from typing import Any

# --- UI -> Core Input Events & Payload Schemas (MSG-IN-01..14 / BL-06) ---
# הגדרות אלו נוגעות להודעות קלט מהתצוגה אל הליבה (UI -> Core) בלבד (כולל TOGGLE_MAP_ORIENTATION / REQ-UI-18).

class OverlayType(str, Enum):
    NONE = "NONE"
    BRIGHTNESS = "BRIGHTNESS"
    ZOOM = "ZOOM"


class CloseOverlayReason(str, Enum):
    TIMEOUT = "TIMEOUT"
    USER_TAP = "USER_TAP"
    STATE_CHANGE = "STATE_CHANGE"


class UiEventType(str, Enum):
    BTN_TOP_SHORT = "BTN_TOP_SHORT"               # MSG-IN-01
    BTN_TOP_LONG = "BTN_TOP_LONG"                 # MSG-IN-02
    BTN_BOTTOM_SHORT = "BTN_BOTTOM_SHORT"         # MSG-IN-03 (Reserved in NORMAL)
    BTN_BOTTOM_LONG = "BTN_BOTTOM_LONG"           # MSG-IN-04
    OPEN_OVERLAY = "OPEN_OVERLAY"                 # MSG-IN-05
    CLOSE_OVERLAY = "CLOSE_OVERLAY"               # MSG-IN-06
    OVERLAY_STEP_UP = "OVERLAY_STEP_UP"           # MSG-IN-07
    OVERLAY_STEP_DOWN = "OVERLAY_STEP_DOWN"       # MSG-IN-08
    SET_BRIGHTNESS_PCT = "SET_BRIGHTNESS_PCT"     # MSG-IN-09
    SET_ZOOM_LEVEL = "SET_ZOOM_LEVEL"             # MSG-IN-10
    MAP_PAN_DELTA = "MAP_PAN_DELTA"               # MSG-IN-11
    MAP_RECENTER = "MAP_RECENTER"                 # MSG-IN-12
    OPEN_SETTINGS = "OPEN_SETTINGS"               # MSG-IN-13
    TOGGLE_MAP_ORIENTATION = "TOGGLE_MAP_ORIENTATION"  # MSG-IN-14 (REQ-UI-18)
    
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
    UiEventType.TOGGLE_MAP_ORIENTATION: {
        "timestamp_ms": int,
    },
}

# --- Input Guard, Routing & I/O Boundary (BL-08) ---
# שכבת ולידציה (Guard), נירמול פרמטרים ודחיית קלט לא תקין/חסום-מצב ללא קריסה.

BRIGHTNESS_MIN_PCT: int = 0
BRIGHTNESS_MAX_PCT: int = 100
ZOOM_MIN_LEVEL: int = 11
ZOOM_MAX_LEVEL: int = 16
LONG_PRESS_MIN_MS: int = 1000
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

# --- Input Guard, Routing & I/O Boundary (BL-08) Start ---
# שכבת ולידציה (Guard), קוואנטיזציה לבהירות/זום ודחיית קלט לא תקין/חסום-מצב ללא קריסה.

BRIGHTNESS_MIN_PCT: int = 0
BRIGHTNESS_MAX_PCT: int = 100
BRIGHTNESS_LEVELS_PCT: tuple[int, ...] = (5, 20, 40, 60, 80, 100)
LOW_POWER_BRIGHTNESS_PCT: int = 20
SAFE_MODE_BRIGHTNESS_PCT: int = 5

# # TODO (BL-08 / ALIGN): לוודא מול zoom_idx / OSM z=11..16 ב-sim_modular ו-nav_core
ZOOM_MIN_LEVEL: int = 11
ZOOM_MAX_LEVEL: int = 16

LONG_PRESS_MIN_MS: int = 1000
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

# # TODO (BL-08 / ALIGN): לוודא שמות מצבי המפה/מסך מול SystemState / NavSubState ב-state_machine
MAP_ACTIVE_STATES: set[str] = {"IDLE_NAV", "NAV_RECORDING", "NAV_PAUSED"}


def quantize_brightness_pct(raw_val: object) -> tuple[bool, int]:
    """ממיר ערך רציף או דיסקרטי למדרגה הקרובה מתוך BRIGHTNESS_LEVELS_PCT (ללא לוגיקה)."""
    if isinstance(raw_val, bool) or not isinstance(raw_val, (int, float)):
        return False, BRIGHTNESS_LEVELS_PCT[0]
    clamped = max(BRIGHTNESS_MIN_PCT, min(BRIGHTNESS_MAX_PCT, float(raw_val)))
    nearest = min(BRIGHTNESS_LEVELS_PCT, key=lambda lvl: (abs(lvl - clamped), lvl))
    return True, int(nearest)


def _clamp_int(val: object, low: int, high: int) -> tuple[bool, int]:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return False, low
    clamped = max(low, min(high, int(round(val))))
    return True, clamped


def guard_ui_event(event: UiEvent, current_state: str = "IDLE_NAV") -> GuardResult:
    """מאמת אירוע קלט מול חוזה ההודעה, מנרמל ערכים ומסנן קלט חסום-מצב ללא קריסה."""
    if not isinstance(event, UiEvent) or not isinstance(event.event_type, UiEventType):
        return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid UiEvent instance or type")

    payload = dict(event.payload) if isinstance(event.payload, dict) else {}

    # # TODO (BL-08 / ALIGN): לוודא תאימות שמות שדות ב-UI_EVENT_PAYLOAD_SCHEMAS מול MSG-IN-01..14
    required_keys = UI_EVENT_PAYLOAD_SCHEMAS.get(event.event_type, ())
    for key in required_keys:
        if key not in payload or payload[key] is None:
            return GuardResult(GuardStatus.INVALID_PAYLOAD, reason=f"Missing required field: {key}")
        value = payload[key]
        expected_type = UI_EVENT_PAYLOAD_SCHEMAS[event.event_type][key]
        if expected_type is int and key in ("pct", "brightness_pct", "zoom", "hold_ms"):
            valid_type = (
                not isinstance(value, bool)
                and isinstance(value, (int, float))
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

    # ברירות מחדל מ-Message_Contracts
    if event.event_type == UiEventType.OPEN_OVERLAY and payload.get("timeout_ms") is None:
        payload["timeout_ms"] = DEFAULT_OVERLAY_TIMEOUT_MS
    if event.event_type in (UiEventType.OVERLAY_STEP_UP, UiEventType.OVERLAY_STEP_DOWN) and payload.get("step") is None:
        payload["step"] = DEFAULT_OVERLAY_STEP

    # אכיפת סף לחיצה ארוכה (>= 1000ms)
    if event.event_type in LONG_PRESS_EVENT_TYPES:
        hold_ms = payload.get("hold_ms")
        if isinstance(hold_ms, bool) or not isinstance(hold_ms, (int, float)):
            return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid hold_ms for long press")
        if hold_ms < LONG_PRESS_MIN_MS:
            return GuardResult(GuardStatus.IGNORED_IN_STATE, reason=f"Hold duration {hold_ms}ms < {LONG_PRESS_MIN_MS}ms")

    # קוואנטיזציה של בהירות רציפה/דיסקרטית למדרגות [5, 20, 40, 60, 80, 100]
    for b_key in ("brightness_pct", "pct"):
        if b_key in payload:
            ok, b_level = quantize_brightness_pct(payload[b_key])
            if not ok:
                return GuardResult(GuardStatus.INVALID_PAYLOAD, reason=f"Invalid {b_key}")
            payload[b_key] = b_level

    # Clamp לזום לפי טווח היעד (11..16)
    if "zoom" in payload:
        ok, z = _clamp_int(payload["zoom"], ZOOM_MIN_LEVEL, ZOOM_MAX_LEVEL)
        if not ok:
            return GuardResult(GuardStatus.INVALID_PAYLOAD, reason="Invalid zoom")
        payload["zoom"] = z

    # סינון קלט שאינו רלוונטי/חסום במצב הנוכחי ללא קריסה
    if "PAN" in event.event_type.name and current_state not in MAP_ACTIVE_STATES:
        return GuardResult(GuardStatus.IGNORED_IN_STATE, reason=f"Map pan ignored in state {current_state}")

    normalized_event = UiEvent(
        event_type=event.event_type,
        payload=payload,
        timestamp_ms=event.timestamp_ms,
    )
    return GuardResult(GuardStatus.OK, event=normalized_event)

# --- Guard, Routing & I/O Boundary End ---

#--- UI Event Router & Core Command Translation (BL-08 / TASK-11) Start---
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


# # TODO (BL-08 / ALIGN): לוודא מיפוי שמות פקודות מול cmd_queue / fsm.handle_event ב-sim_modular ו-state_machine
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
}


def route_ui_event(event: UiEvent, current_state: str = "IDLE_NAV") -> RouteResult:
    """מאמת אירוע דרך guard_ui_event ומתרגם אותו לפקודת ליבה מוכנה להזרקה לתור."""
    guarded = guard_ui_event(event, current_state=current_state)
    if guarded.status == GuardStatus.IGNORED_IN_STATE:
        return RouteResult(RouteStatus.IGNORED, reason=guarded.reason)
    if guarded.status != GuardStatus.OK or guarded.event is None:
        return RouteResult(RouteStatus.REJECTED, reason=guarded.reason)

    ev_name = guarded.event.event_type.name
    cmd_type = UI_TO_CORE_COMMAND_MAP.get(ev_name, ev_name)
    return RouteResult(
        status=RouteStatus.ROUTED,
        command_type=cmd_type,
        payload=dict(guarded.event.payload),
    )



# --- Core -> UI State Snapshot (MSG-OUT-01 / BL-07) ---
#This message is sent from the core to the UI only
class MapOrientation(str, Enum):
    HEAD_UP = "HEAD_UP"
    NORTH_UP = "NORTH_UP"


@dataclass(frozen=True)
class RenderSnapshot:
    state: str = "IDLE_NAV"
    batt_pct: int = 100
    charger_connected: bool = False
    gps_status: str = "GREEN_FIX"          # "GREEN_FIX" | "YELLOW_IMU" | "RED_NO_FIX"
    gps_lost_sec: float = 0.0
    map_orientation: str = MapOrientation.HEAD_UP.value  # "HEAD_UP" | "NORTH_UP"
    rec_state: str = "IDLE"                # "IDLE" | "REC" | "PAUSE"
    distance_km: float = 0.0
    speed_kmh: float = 0.0
    elev_gain_m: float = 0.0
    brightness_pct: int = 80
    zoom: int = 14
    active_overlay: OverlayType = OverlayType.NONE
    pan_active: bool = False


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


class UdpGpsBridge:
    """גשר קליטת GPS מ-LiveGpsUdpReceiver אל תור הפקודות הדטרמיניסטי."""

    def __init__(self, udp_receiver, command_queue: DeterministicCommandQueue | None = None):
        self.udp_receiver = udp_receiver
        self.command_queue = command_queue
        self._last_seq = 0
        self.packets_forwarded = 0

    def start(self):
        if self.udp_receiver is not None and hasattr(self.udp_receiver, "start"):
            self.udp_receiver.start()

    def stop(self):
        if self.udp_receiver is not None and hasattr(self.udp_receiver, "stop"):
            self.udp_receiver.stop()

    def poll(self, sim_time_s: float = 0.0) -> dict | None:
        if self.udp_receiver is None:
            return None
        snap = self.udp_receiver.get_snapshot()
        pt = snap.get("point")
        seq = snap.get("seq", 0)
        if pt is not None and seq != self._last_seq:
            self._last_seq = seq
            self.packets_forwarded += 1
            if self.command_queue is not None:
                self.command_queue.push(
                    SimMessage(
                        msg_type="GPS_FIX",
                        payload={"point": pt, "seq": seq, "age_sec": snap.get("age_sec", 0.0)},
                        sim_time_s=sim_time_s,
                    )
                )
        return snap


class GpxRecorder:
    """מקליט מסלול לקובץ GPX 1.1 תקני."""

    def __init__(self, out_dir: Path, creator: str = "AMOLED-1.8-NavSim"):
        self.out_dir = Path(out_dir)
        self.creator = creator
        self.file_path: Path | None = None
        self._fp = None
        self.active = False
        self.paused = False
        self.points_written = 0

    def start_new(self) -> Path | None:
        self.close()
        self.out_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.file_path = self.out_dir / f"ride_{stamp}.gpx"
        self._fp = self.file_path.open("w", encoding="utf-8")

        created_iso = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
        safe_creator = saxutils.quoteattr(self.creator)[1:-1]

        self._fp.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        self._fp.write(
            f'<gpx version="1.1" creator="{safe_creator}" '
            'xmlns="http://www.topografix.com/GPX/1/1" '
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

        if isinstance(raw_time, datetime):
            dt_utc = (
                raw_time.astimezone(timezone.utc)
                if raw_time.tzinfo
                else raw_time.replace(tzinfo=timezone.utc)
            )
        else:
            dt_utc = datetime.now(timezone.utc)

        iso_time = dt_utc.strftime("%Y-%m-%dT%H:%M:%SZ")
        self._fp.write(f'        <trkpt lat="{lat:.7f}" lon="{lon:.7f}">\n')
        if ele is not None:
            self._fp.write(f"          <ele>{float(ele):.1f}</ele>\n")
        self._fp.write(f"          <time>{iso_time}</time>\n")
        self._fp.write("        </trkpt>\n")
        self.points_written += 1

        if self.points_written % 5 == 0:
            self._fp.flush()

    def close(self) -> Path | None:
        saved_path = self.file_path
        if self._fp is not None:
            try:
                self._fp.write("      </trkseg>\n")
                self._fp.write("    </trk>\n")
                self._fp.write("</gpx>\n")
                self._fp.flush()
            finally:
                self._fp.close()
                self._fp = None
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
                "time": point.time,
                "speed_mps": speed_mps,
                "bearing_deg": bearing_deg,
            })

        self.points = points
        return points

    __call__ = load


def load_track_points(gpx_path: Path | str) -> list[dict]:
    return GpxTrackLoader(gpx_path).load()


#adding the voltage "reading"and conversion to battery percentage without any state logic or battery model.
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

#adding the charger state reading function without any state logic or battery model.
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

        # # TODO (BL-08 / ALIGN): לוודא שמות מפתחות payload ב-raw_events מול UI_EVENT_PAYLOAD_SCHEMAS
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