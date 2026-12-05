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
