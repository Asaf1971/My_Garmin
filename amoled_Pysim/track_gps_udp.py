"""Send 2 Hz, checksummed NMEA GPS fixes from a GPX track to the navigator."""

import argparse
from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
import socket
import sys
import time

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.comm_and_io import (
    GpsSample,
    GpsStreamMux,
    GpxStreamBridge,
    load_track_points,
)

TICK_SECONDS = 0.5


def _utc_timestamp(sample: GpsSample, when: datetime | None) -> datetime:
    if when is None:
        timestamp = sample.utc_epoch_sec if sample.utc_epoch_sec is not None else sample.timestamp_sec
        if not math.isfinite(timestamp) or timestamp < 0:
            raise ValueError("GPS sample timestamp must be finite and nonnegative")
        when = datetime.fromtimestamp(timestamp, timezone.utc)
    if when.tzinfo is None:
        raise ValueError("NMEA timestamp must be timezone-aware")
    return when.astimezone(timezone.utc)


def _nmea_time(when: datetime) -> str:
    return f"{when:%H%M%S}.{when.microsecond // 10000:02d}"


def _sentence(body: str) -> bytes:
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return f"${body}*{checksum:02X}\r\n".encode("ascii")


def _nmea_coordinate(value: float, latitude: bool) -> tuple[str, str]:
    if not math.isfinite(value) or abs(value) > (90 if latitude else 180):
        raise ValueError("GPS coordinate outside valid range")
    degrees = int(abs(value))
    minutes = (abs(value) - degrees) * 60.0
    width = 2 if latitude else 3
    return f"{degrees:0{width}d}{minutes:07.4f}", (
        ("N" if value >= 0 else "S") if latitude else ("E" if value >= 0 else "W")
    )


def format_rmc(sample: GpsSample, when: datetime | None = None, *, talker: str = "GP") -> bytes:
    """Encode one GPS sample as a checksummed NMEA RMC sentence."""
    when = _utc_timestamp(sample, when)
    if talker not in ("GP", "GN"):
        raise ValueError("NMEA talker must be GP or GN")
    if not math.isfinite(sample.speed_mps) or sample.speed_mps < 0:
        raise ValueError("GPS speed must be finite and nonnegative")
    if not math.isfinite(sample.bearing_deg):
        raise ValueError("GPS bearing must be finite")
    lat, lat_hemi = _nmea_coordinate(sample.lat, True)
    lon, lon_hemi = _nmea_coordinate(sample.lon, False)
    knots = sample.speed_mps / 0.514444
    bearing = sample.bearing_deg % 360.0
    status = "A" if sample.valid else "V"
    body = (
        f"{talker}RMC,{_nmea_time(when)},{status},{lat},{lat_hemi},{lon},{lon_hemi},"
        f"{knots:.2f},{bearing:.2f},{when:%d%m%y},,,A"
    )
    return _sentence(body)


def format_gga(
    sample: GpsSample,
    when: datetime | None = None,
    *,
    satellites: int | None = None,
    hdop: float | None = None,
    geoid_separation_m: float | None = None,
    altitude_available: bool | None = None,
    talker: str = "GP",
) -> bytes:
    """Encode one GPS sample as a checksummed NMEA GGA sentence."""
    when = _utc_timestamp(sample, when)
    if talker not in ("GP", "GN"):
        raise ValueError("NMEA talker must be GP or GN")
    satellites = satellites if satellites is not None else (
        sample.satellites if sample.satellites is not None else 8
    )
    hdop = hdop if hdop is not None else (sample.hdop if sample.hdop is not None else 0.9)
    geoid_separation_m = geoid_separation_m if geoid_separation_m is not None else (
        sample.geoid_sep_m if sample.geoid_sep_m is not None else 0.0
    )
    if not isinstance(satellites, int) or isinstance(satellites, bool) or not 0 <= satellites <= 99:
        raise ValueError("satellite count must be an integer in 0..99")
    if not math.isfinite(hdop) or hdop < 0:
        raise ValueError("HDOP must be finite and nonnegative")
    if not math.isfinite(geoid_separation_m):
        raise ValueError("geoid separation must be finite")
    lat, lat_hemi = _nmea_coordinate(sample.lat, True)
    lon, lon_hemi = _nmea_coordinate(sample.lon, False)

    has_altitude = (
        altitude_available
        if altitude_available is not None
        else sample.altitude_available and sample.alt_m is not None and math.isfinite(sample.alt_m)
    )
    altitude = (
        f"{sample.alt_m:.1f}"
        if sample.valid and has_altitude and sample.alt_m is not None and math.isfinite(sample.alt_m)
        else ""
    )
    quality = (sample.fix_quality if sample.fix_quality is not None else 1) if sample.valid else 0
    if isinstance(quality, bool) or not isinstance(quality, int) or (sample.valid and not 1 <= quality <= 9):
        raise ValueError("valid GGA fix quality must be an integer in 1..9")
    satellite_field = satellites if sample.valid else 0
    hdop_field = f"{hdop:.1f}" if sample.valid else ""
    body = (
        f"{talker}GGA,{_nmea_time(when)},{lat},{lat_hemi},{lon},{lon_hemi},"
        f"{quality},{satellite_field:02d},{hdop_field},{altitude},M,"
        f"{geoid_separation_m:.1f},M,,"
    )
    return _sentence(body)


def _sample_when(
    point: dict,
    sample: GpsSample,
    fallback_utc: datetime,
) -> datetime:
    point_time = point.get("time")
    if isinstance(point_time, datetime):
        if point_time.tzinfo is None:
            point_time = point_time.replace(tzinfo=timezone.utc)
        return point_time.astimezone(timezone.utc)
    if sample.utc_epoch_sec is not None:
        return datetime.fromtimestamp(sample.utc_epoch_sec, timezone.utc)
    elapsed = sample.timestamp_sec
    if not math.isfinite(elapsed) or elapsed < 0:
        elapsed = 0.0
    return fallback_utc + timedelta(seconds=elapsed)


def _parse_sentences(value: str) -> tuple[str, ...]:
    sentences = tuple(part.strip().lower() for part in value.split(",") if part.strip())
    if not sentences or len(set(sentences)) != len(sentences) or any(
        sentence not in {"rmc", "gga"} for sentence in sentences
    ):
        raise argparse.ArgumentTypeError("sentences must be rmc, gga, or rmc,gga")
    return sentences


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board-ip", required=True, help="AMOLED Wi-Fi address")
    parser.add_argument("--port", type=int, default=5005, help="Firmware UDP port")
    parser.add_argument("--track", type=Path, default=PROJECT_ROOT / "data" / "track-000012.gpx")
    parser.add_argument("--steps", type=int, help="Send at most this many fixes")
    parser.add_argument("--loop", action="store_true", help="Repeat the track until interrupted")
    parser.add_argument("--sentences", type=_parse_sentences, default=("rmc", "gga"),
                        metavar="LIST", help="NMEA sentences per fix (default: rmc,gga)")
    parser.add_argument("--satellites", type=int, default=8, help="GGA satellite count (0..99)")
    parser.add_argument("--hdop", type=float, default=0.9, help="GGA horizontal dilution")
    parser.add_argument("--geoid-separation", type=float, default=0.0,
                        help="GGA geoid separation in metres")
    args = parser.parse_args(argv)
    if not args.track.is_file():
        parser.error(f"track not found: {args.track}")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if args.steps is not None and args.steps < 1:
        parser.error("--steps must be positive")
    if not 0 <= args.satellites <= 99:
        parser.error("--satellites must be in 0..99")
    if not math.isfinite(args.hdop) or args.hdop < 0:
        parser.error("--hdop must be finite and nonnegative")
    if not math.isfinite(args.geoid_separation):
        parser.error("--geoid-separation must be finite")

    points = load_track_points(args.track)
    if not points:
        parser.error(f"track contains no GPS points: {args.track}")
    bridge = GpxStreamBridge(points, tick_seconds=TICK_SECONDS, loop=args.loop)
    bridge.start(reset=True)
    mux = GpsStreamMux(gpx_bridge=bridge)

    sent = 0
    send_limit = args.steps if args.steps is not None else (None if args.loop else len(points))
    sim_time = 0.001
    fallback_utc = datetime.now(timezone.utc)
    next_send = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        while send_limit is None or sent < send_limit:
            remaining = next_send - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            dt = 0.001 if sent == 0 else TICK_SECONDS
            sim_time += dt
            samples = mux.collect_samples(dt_sec=dt, sim_time_sec=sim_time)
            if not samples:
                break
            for sample in samples:
                point = points[sent % len(points)]
                when = _sample_when(point, sample, fallback_utc)
                packet_parts = []
                if "rmc" in args.sentences:
                    packet_parts.append(format_rmc(sample, when))
                if "gga" in args.sentences:
                    packet_parts.append(format_gga(
                        sample,
                        when,
                        satellites=args.satellites,
                        hdop=args.hdop,
                        geoid_separation_m=args.geoid_separation,
                        altitude_available=point.get("has_altitude", True),
                    ))
                packet = b"".join(packet_parts)
                written = sock.sendto(packet, (args.board_ip, args.port))
                if written != len(packet):
                    raise OSError(f"short UDP send: {written}/{len(packet)}")
                sent += 1
                print(f"[GPS] fix={sent} lat={sample.lat:.6f} "
                      f"lon={sample.lon:.6f} sentences={','.join(args.sentences)}", flush=True)
            next_send += TICK_SECONDS
    print(f"Finished: sent {sent} GPS fixes at 2 Hz to {args.board_ip}:{args.port}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
