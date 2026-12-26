import socket
import threading
import time
import math
from typing import Optional, Dict, Any

NMEA_PAIR_WINDOW_SECONDS = 0.4


def _nmea_to_decimal_deg(raw_val: str, hemi: str) -> Optional[float]:
    """
    ממיר קואורדינטה בפורמט NMEA (ddmm.mmmm או dddmm.mmmm) למעלות עשרוניות.
    """
    if not raw_val or "." not in raw_val:
        return None
    try:
        dot_idx = raw_val.index(".")
        deg_len = dot_idx - 2
        if deg_len <= 0:
            return None
        degrees = float(raw_val[:deg_len])
        minutes = float(raw_val[deg_len:])
        dec = degrees + (minutes / 60.0)
        if hemi in ("S", "W"):
            dec = -dec
        return dec
    except ValueError:
        return None


def _verify_nmea_checksum(sentence: str) -> bool:
    sentence = sentence.strip()
    if not sentence.startswith("$"):
        return False
    if "*" not in sentence:
        return True  # מאפשר שורות בדיקה ללא checksum
    body, csum_str = sentence[1:].split("*", 1)
    if len(csum_str) < 2:
        return False
    try:
        expected = int(csum_str[:2], 16)
    except ValueError:
        return False
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    return calc == expected


def parse_nmea_sentence(sentence: str) -> Optional[Dict[str, Any]]:
    """
    מפענח שורת NMEA מסוג RMC (מיקום, מהירות בקשרים, כיוון במעלות, תקינות A/V)
    או GGA (מיקום, גובה במטרים, איכות Fix).
    """
    line = sentence.strip()
    if not line or not _verify_nmea_checksum(line):
        return None

    body = line[1:].split("*", 1)[0]
    parts = body.split(",")
    if len(parts) < 6:
        return None

    msg_type = parts[0][-3:].upper()

    if msg_type == "RMC":
        # $GPRMC,hhmmss.ss,A,llll.ll,a,yyyyy.yy,a,x.x,x.x,ddmmyy,x.x,a*hh
        if len(parts) < 9:
            return None
        status = parts[2].upper()
        if status != "A":  # A = Active/Valid, V = Void
            return None
        lat = _nmea_to_decimal_deg(parts[3], parts[4].upper())
        lon = _nmea_to_decimal_deg(parts[5], parts[6].upper())
        if lat is None or lon is None:
            return None

        speed_mps = 0.0
        if parts[7]:
            try:
                knots = float(parts[7])
                speed_mps = knots * 0.514444
            except ValueError:
                pass

        bearing_deg = None
        if parts[8]:
            try:
                bearing_deg = float(parts[8]) % 360.0
            except ValueError:
                pass

        return {
            "type": "RMC",
            "lat": lat,
            "lon": lon,
            "speed_mps": speed_mps,
            "bearing_deg": bearing_deg,
            "ele": None,
            "timestamp": time.time(),
            "nmea_time": parts[1],
            "has_rmc": True,
            "has_gga": False,
            "last_raw": line,
            "sentence_count": 1,
        }

    elif msg_type == "GGA":
        # $GPGGA,hhmmss.ss,llll.ll,a,yyyyy.yy,a,x,xx,x.x,x.x,M,x.x,M,x.x,xxxx*hh
        if len(parts) < 10:
            return None
        fix_quality = parts[6]
        if fix_quality in ("", "0"):
            return None
        lat = _nmea_to_decimal_deg(parts[2], parts[3].upper())
        lon = _nmea_to_decimal_deg(parts[4], parts[5].upper())
        if lat is None or lon is None:
            return None

        ele = None
        if parts[9]:
            try:
                ele = float(parts[9])
            except ValueError:
                pass

        return {
            "type": "GGA",
            "lat": lat,
            "lon": lon,
            "speed_mps": None,
            "bearing_deg": None,
            "ele": ele,
            "timestamp": time.time(),
            "nmea_time": parts[1],
            "has_rmc": False,
            "has_gga": True,
            "last_raw": line,
            "sentence_count": 1,
        }

    return None


def parse_nmea_datagram(data: str) -> list[Dict[str, Any]]:
    """Parse and merge RMC/GGA lines into one result per UTC fix timestamp."""
    fixes: dict[str, Dict[str, Any]] = {}
    for line_number, raw_line in enumerate(data.splitlines()):
        parsed = parse_nmea_sentence(raw_line)
        if not parsed:
            continue
        nmea_time = parsed["nmea_time"]
        key = nmea_time if nmea_time else f"line:{line_number}"
        fix = fixes.get(key)
        if fix is None:
            fix = dict(parsed)
            fix["has_rmc"] = False
            fix["has_gga"] = False
            fix["sentence_count"] = 0
            fixes[key] = fix

        if parsed["has_rmc"]:
            fix.update(
                lat=parsed["lat"],
                lon=parsed["lon"],
                speed_mps=parsed["speed_mps"],
                bearing_deg=parsed["bearing_deg"],
                has_rmc=True,
            )
        if parsed["has_gga"]:
            if not fix["has_rmc"]:
                fix.update(lat=parsed["lat"], lon=parsed["lon"])
            fix.update(ele=parsed["ele"], has_gga=True)
        fix["sentence_count"] += 1
        fix["last_raw"] = parsed["last_raw"]

    return list(fixes.values())


class LiveGpsUdpReceiver:
    """
    מאזין UDP ברקע לקבלת שורות NMEA חיות מאפליקציית GPS2IP (או מכל שולח UDP אחר).
    """

    def __init__(self, host: str = "0.0.0.0", port: int = 11123):
        self.host = host
        self.port = port
        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._lock = threading.Lock()

        self.packets_received = 0
        self.valid_sentences = 0
        self.last_raw_line = ""
        self.last_fix_time = 0.0
        self.latest_point: Optional[Dict[str, Any]] = None
        self.sample_seq = 0

        self._prev_lat: Optional[float] = None
        self._prev_lon: Optional[float] = None
        self._prev_time: float = 0.0
        self._last_bearing: float = 0.0
        self._last_speed: float = 0.0
        self._last_ele: float = 0.0
        self._has_altitude = False
        self._pending_fix: Optional[Dict[str, Any]] = None
        self._pending_fix_since = 0.0

    def start(self):
        if self._running:
            return
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.settimeout(0.5)
        self._running = True
        self._thread = threading.Thread(target=self._listen_loop, daemon=True)
        self._thread.start()
        print(f"[GPS-UDP] Listening on {self.host}:{self.port} (NMEA)")

    def stop(self):
        self._flush_pending(force=True)
        self._running = False
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    @staticmethod
    def _calc_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        dlon = math.radians(lon2 - lon1)
        y = math.sin(dlon) * math.cos(phi2)
        x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlon)
        return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0

    def _listen_loop(self):
        while self._running and self._sock:
            try:
                data, _ = self._sock.recvfrom(2048)
            except socket.timeout:
                self._flush_pending()
                continue
            except OSError:
                break
            self._process_datagram(data)

    def _process_datagram(self, data: bytes | str):
        text = data.decode("utf-8", errors="ignore") if isinstance(data, bytes) else data
        fixes = parse_nmea_datagram(text)
        with self._lock:
            self.packets_received += 1
            self.valid_sentences += sum(fix["sentence_count"] for fix in fixes)
            if fixes:
                self.last_raw_line = fixes[-1]["last_raw"]

        for parsed in fixes:
            self._queue_fix(parsed)

    def _merge_fixes(self, first: Dict[str, Any], second: Dict[str, Any]) -> Dict[str, Any]:
        merged = dict(first)
        if second["has_rmc"]:
            merged.update(
                lat=second["lat"],
                lon=second["lon"],
                speed_mps=second["speed_mps"],
                bearing_deg=second["bearing_deg"],
                has_rmc=True,
            )
        if second["has_gga"]:
            if not merged["has_rmc"]:
                merged.update(lat=second["lat"], lon=second["lon"])
            merged.update(ele=second["ele"], has_gga=True)
        merged["sentence_count"] += second["sentence_count"]
        merged["last_raw"] = second["last_raw"]
        return merged

    def _queue_fix(self, parsed: Dict[str, Any]):
        monotonic_now = time.monotonic()
        ready: list[Dict[str, Any]] = []
        with self._lock:
            pending = self._pending_fix
            same_time = (
                pending is not None
                and parsed["nmea_time"]
                and parsed["nmea_time"] == pending["nmea_time"]
                and monotonic_now - self._pending_fix_since <= NMEA_PAIR_WINDOW_SECONDS
            )
            if same_time:
                merged = self._merge_fixes(pending, parsed)
                if merged["has_rmc"] and merged["has_gga"]:
                    ready.append(merged)
                    self._pending_fix = None
                else:
                    self._pending_fix = merged
            else:
                if pending is not None:
                    ready.append(pending)
                    self._pending_fix = None
                if parsed["has_rmc"] and parsed["has_gga"]:
                    ready.append(parsed)
                else:
                    self._pending_fix = parsed
                    self._pending_fix_since = monotonic_now

        for fix in ready:
            self._accept_fix(fix)

    def _flush_pending(self, force: bool = False):
        with self._lock:
            pending = self._pending_fix
            if pending is None or (
                not force
                and time.monotonic() - self._pending_fix_since < NMEA_PAIR_WINDOW_SECONDS
            ):
                return
            self._pending_fix = None
        self._accept_fix(pending)

    def _accept_fix(self, parsed: Dict[str, Any]):
        now = time.time()
        lat = parsed["lat"]
        lon = parsed["lon"]

        with self._lock:
            self.last_fix_time = now
            if parsed["has_gga"]:
                self._has_altitude = parsed["ele"] is not None
                if self._has_altitude:
                    self._last_ele = parsed["ele"]

            if parsed["speed_mps"] is not None:
                self._last_speed = parsed["speed_mps"]
            elif self._prev_lat is not None and (now - self._prev_time) > 0.2:
                dlat = (lat - self._prev_lat) * 111320.0
                dlon = (lon - self._prev_lon) * 111320.0 * math.cos(math.radians(lat))
                self._last_speed = math.hypot(dlat, dlon) / (now - self._prev_time)

            if parsed["bearing_deg"] is not None:
                self._last_bearing = parsed["bearing_deg"]
            elif self._prev_lat is not None:
                dlat = (lat - self._prev_lat) * 111320.0
                dlon = (lon - self._prev_lon) * 111320.0 * math.cos(math.radians(lat))
                if math.hypot(dlat, dlon) >= 1.5:
                    self._last_bearing = self._calc_bearing(self._prev_lat, self._prev_lon, lat, lon)

            self._prev_lat = lat
            self._prev_lon = lon
            self._prev_time = now
            self.sample_seq += 1
            self.latest_point = {
                "lat": lat,
                "lon": lon,
                "ele": self._last_ele if self._has_altitude else None,
                "has_altitude": self._has_altitude,
                "time": now,
                "speed_mps": self._last_speed,
                "bearing_deg": self._last_bearing,
                "has_rmc": parsed["has_rmc"],
            }

    def get_snapshot(self):
        self._flush_pending()
        with self._lock:
            age = (time.time() - self.last_fix_time) if self.last_fix_time > 0 else 9999.0
            return {
                "point": dict(self.latest_point) if self.latest_point else None,
                "seq": self.sample_seq,
                "age_sec": age,
                "packets": self.packets_received,
                "sentences": self.valid_sentences,
                "last_raw": self.last_raw_line,
            }
