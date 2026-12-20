"""Send only 2 Hz RMC GPS fixes from a GPX track to the hardware navigator."""

import argparse
from datetime import datetime, timezone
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


def _nmea_coordinate(value: float, latitude: bool) -> tuple[str, str]:
    if not math.isfinite(value) or abs(value) > (90 if latitude else 180):
        raise ValueError("GPS coordinate outside valid range")
    degrees = int(abs(value))
    minutes = (abs(value) - degrees) * 60.0
    width = 2 if latitude else 3
    return f"{degrees:0{width}d}{minutes:07.4f}", (
        ("N" if value >= 0 else "S") if latitude else ("E" if value >= 0 else "W")
    )


def format_rmc(sample: GpsSample, when: datetime | None = None) -> bytes:
    """Encode one GPS sample as a checksummed NMEA RMC sentence."""
    when = when or datetime.now(timezone.utc)
    if when.tzinfo is None:
        raise ValueError("NMEA timestamp must be timezone-aware")
    lat, lat_hemi = _nmea_coordinate(sample.lat, True)
    lon, lon_hemi = _nmea_coordinate(sample.lon, False)
    knots = max(0.0, sample.speed_mps) / 0.514444
    bearing = sample.bearing_deg % 360.0
    body = (
        f"GPRMC,{when:%H%M%S}.00,A,{lat},{lat_hemi},{lon},{lon_hemi},"
        f"{knots:.2f},{bearing:.2f},{when:%d%m%y},,,A"
    )
    checksum = 0
    for character in body:
        checksum ^= ord(character)
    return f"${body}*{checksum:02X}\r\n".encode("ascii")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board-ip", required=True, help="AMOLED Wi-Fi address")
    parser.add_argument("--port", type=int, default=5005, help="Firmware UDP port")
    parser.add_argument("--track", type=Path, default=PROJECT_ROOT / "data" / "track01.gpx")
    parser.add_argument("--steps", type=int, help="Send at most this many fixes")
    args = parser.parse_args(argv)
    if not args.track.is_file():
        parser.error(f"track not found: {args.track}")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if args.steps is not None and args.steps < 1:
        parser.error("--steps must be positive")

    points = load_track_points(args.track)
    if not points:
        parser.error(f"track contains no GPS points: {args.track}")
    if args.steps is not None:
        points = points[:args.steps]
    bridge = GpxStreamBridge(points, tick_seconds=TICK_SECONDS, loop=False)
    bridge.start(reset=True)
    mux = GpsStreamMux(gpx_bridge=bridge)

    sent = 0
    sim_time = 0.001
    next_send = time.monotonic()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        while sent < len(points):
            remaining = next_send - time.monotonic()
            if remaining > 0:
                time.sleep(remaining)
            dt = 0.001 if sent == 0 else TICK_SECONDS
            sim_time += dt
            samples = mux.collect_samples(dt_sec=dt, sim_time_sec=sim_time)
            if not samples:
                break
            for sample in samples:
                packet = format_rmc(sample)
                written = sock.sendto(packet, (args.board_ip, args.port))
                if written != len(packet):
                    raise OSError(f"short UDP send: {written}/{len(packet)}")
                sent += 1
                print(f"[GPS] {sent}/{len(points)} lat={sample.lat:.6f} "
                      f"lon={sample.lon:.6f} zoom-independent RMC", flush=True)
            next_send += TICK_SECONDS
    print(f"Finished: sent {sent} GPS fixes at 2 Hz to {args.board_ip}:{args.port}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
