"""Replay GPX fixes as unmerged NMEA datagrams, or through the host diagnostic harness."""

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time

PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from amoled_Pysim.comm_and_io import (
    load_track_points,
    point_dict_to_gps_sample,
    validate_gps_sample,
)
from amoled_Pysim.track_gps_udp import TICK_SECONDS, _sentence, format_gga, format_rmc


def replay_packets(points, start, count, mix, pacing):
    """Yield one entry per UDP datagram; point numbers are one-based."""
    selected = points[start:start + count]
    previous_time = None
    elapsed = 0.0
    for offset, point in enumerate(selected):
        when = point.get("time")
        if not isinstance(when, datetime) or when.tzinfo is None:
            raise ValueError(f"trkpt {start + offset + 1} needs a timezone-aware GPX time")
        when = when.astimezone(timezone.utc)
        if previous_time is not None:
            gap = (when - previous_time).total_seconds()
            if gap <= 0:
                raise ValueError(f"trkpt {start + offset + 1} time must increase")
            elapsed += gap if pacing == "gpx" else TICK_SECONDS
        previous_time = when
        index = start + offset + 1
        sample = point_dict_to_gps_sample(
            point, source="GPX", seq=index, timestamp_sec=elapsed, valid=True
        )
        checked = validate_gps_sample(sample)
        if not checked.accepted or checked.sample is None:
            raise ValueError(f"invalid trkpt {index}: {checked.reason}")
        sample = checked.sample
        kinds = ("rmc", "gga") if mix == "split" else (
            ("rmc",) if mix == "alternating" and offset % 2 == 0 else
            ("gga",) if mix == "alternating" else (mix,)
        )
        for kind in kinds:
            packet = (
                format_rmc(sample, when) if kind == "rmc" else
                format_gga(sample, when, altitude_available=point["has_altitude"])
            )
            # Keep GPX millisecond timestamps; the normal sender uses centiseconds.
            fields = packet.decode("ascii").split("*", 1)[0][1:].split(",")
            fields[1] = f"{when:%H%M%S}.{when.microsecond // 1000:03d}"
            yield index, when, elapsed, kind, _sentence(",".join(fields))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    destination = parser.add_mutually_exclusive_group(required=True)
    destination.add_argument("--board-ip", help="send UDP to the device")
    destination.add_argument("--harness", type=Path, help="host raw_replay_harness executable")
    parser.add_argument("--port", type=int, default=5005)
    parser.add_argument("--track", type=Path, default=PROJECT_ROOT / "data" / "track-000012.gpx")
    parser.add_argument("--start-point", type=int, default=1, help="first GPX trkpt (one-based)")
    parser.add_argument("--steps", type=int, help="maximum number of GPX points")
    parser.add_argument("--mix", choices=("split", "alternating", "rmc", "gga"), default="split",
                        help="split sends RMC then GGA in separate datagrams for each point")
    parser.add_argument("--pacing", choices=("fixed", "gpx"), default="fixed")
    parser.add_argument("--log", type=Path, help="harness JSONL telemetry output (required with --harness)")
    parser.add_argument("--rtc-offset", type=float, default=0.0,
                        help="harness RTC initial offset in seconds; default: aligned whole second")
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    if args.start_point < 1 or (args.steps is not None and args.steps < 1):
        parser.error("--start-point and --steps must be positive")
    if not math.isfinite(args.rtc_offset):
        parser.error("--rtc-offset must be finite")
    if args.harness and not args.log:
        parser.error("--log is required with --harness")
    if args.board_ip and (args.log or args.rtc_offset != 0.0):
        parser.error("--log and --rtc-offset require --harness")
    points = load_track_points(args.track)
    start = args.start_point - 1
    if start >= len(points):
        parser.error("--start-point is beyond the end of the track")
    count = min(args.steps or len(points), len(points) - start)
    packets = list(replay_packets(points, start, count, args.mix, args.pacing))

    if args.harness:
        initial_rtc = math.floor(packets[0][1].timestamp() + args.rtc_offset)
        requests = "".join(
            f"{index}|{when.isoformat()}|{elapsed:.6f}|{initial_rtc}|"
            f"{packet.decode('ascii').strip()}\n"
            for index, when, elapsed, _, packet in packets
        )
        result = subprocess.run(
            [str(args.harness)], input=requests, text=True, capture_output=True, check=True
        )
        rows = [json.loads(line) for line in result.stdout.splitlines()]
        if len(rows) != len(packets):
            raise RuntimeError(f"harness returned {len(rows)} results for {len(packets)} datagrams")
        with args.log.open("w", encoding="utf-8", newline="\n") as log:
            for row in rows:
                log.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
        first = next((row for row in rows if row["transition"] == "set"), None)
        print(f"Harness: {len(rows)} datagrams; log={args.log}")
        if first:
            print(f"GPX_ERROR YES: first trkpt={first['trkpt']} time={first['gpx_time']} "
                  f"sentence={first['sentence']} reason={first['reason']} "
                  f"delta_ms={first['delta_ms']}")
        else:
            print("GPX_ERROR NO: no recording error transition in this modeled run")
        print("RTC and navigation tick timing are modeled, not hardware observations.")
    else:
        started = time.monotonic()
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            for index, when, elapsed, kind, packet in packets:
                remaining = started + elapsed - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                written = sock.sendto(packet, (args.board_ip, args.port))
                if written != len(packet):
                    raise OSError(f"short UDP send: {written}/{len(packet)}")
                print(f"trkpt={index} time={when.isoformat()} elapsed_s={elapsed:.3f} "
                      f"sentence={kind.upper()}", flush=True)
        print(f"Sent {len(packets)} separate datagrams to {args.board_ip}:{args.port}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
