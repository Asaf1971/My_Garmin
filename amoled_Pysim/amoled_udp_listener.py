"""Standalone listener for the isolated AMOLED UDP test."""

import argparse
from datetime import datetime
import json
import socket


def parse_packet(data: bytes) -> dict:
    message = json.loads(data.decode("utf-8"))
    if not isinstance(message, dict):
        raise ValueError("message must be a JSON object")
    if message.get("source") != "AMOLED_UDP_TEST":
        raise ValueError("unexpected source")
    for field in ("seq", "timestamp_ms"):
        value = message.get(field)
        if type(value) is not int or value < 0:
            raise ValueError(f"{field} must be a non-negative integer")
    if not isinstance(message.get("dummy"), dict):
        raise ValueError("dummy must be an object")
    return message


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=5005)
    args = parser.parse_args()

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind(("0.0.0.0", args.port))
        print(f"Listening on 0.0.0.0:{sock.getsockname()[1]}", flush=True)
        while True:
            data, (host, port) = sock.recvfrom(65535)
            received_at = datetime.now().astimezone().isoformat(timespec="seconds")
            try:
                message = parse_packet(data)
            except (ValueError, RecursionError) as exc:
                print(f"[{received_at}] {host}:{port} invalid packet: {exc}", flush=True)
                continue
            print(f"[{received_at}] {host}:{port} {json.dumps(message, separators=(',', ':'))}",
                  flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
