"""Desktop hybrid snapshot encoder and UDP sender."""

from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import re
import secrets
import socket

from .nav_udp_protocol import parse_nav_datagram
from .osm_render_tiles import select_osm_tiles


def desktop_defaults(path: Path) -> tuple[str, int]:
    text = path.read_text(encoding="utf-8")
    address = re.search(r'\bkDesktopIp\s*\[\s*\]\s*=\s*"([^"]+)"\s*;', text)
    port = re.search(r"\bkDesktopPort\s*=\s*(\d+)\s*;", text)
    if not address or not port or not 1 <= int(port.group(1)) <= 65535:
        raise ValueError(f"{path}: expected literal kDesktopIp and kDesktopPort")
    return address.group(1), int(port.group(1))


def snapshot_payload(result, boot_id: int, seq: int) -> dict:
    snapshot = asdict(result.snapshot)
    s = result.snapshot
    heading = s.heading_deg if s.map_orientation == "HEAD_UP" else 0.0
    pan = s.pan_offset_px if s.pan_active else (0.0, 0.0)
    snapshot.update(
        version=1, msg_type="NAV_RENDER_SNAPSHOT", boot_id=boot_id,
        seq=seq, sim_time_sec=result.sim_time_sec,
        active_tiles=result.solution.active_tiles, has_fix=True,
        power_simulated=True, track_status="PLAYING",
        render_tiles=select_osm_tiles(s.lat, s.lon, s.zoom, heading, pan, 368, 448),
    )
    return snapshot


class HybridSender:
    def __init__(self, board: tuple[str, int], viewer: tuple[str, int] | None, log_path: Path):
        self.board = board
        self.viewer = viewer
        self.boot_id = secrets.randbits(32)
        self.seq = 0
        log_path.parent.mkdir(parents=True, exist_ok=True)
        self.log = log_path.open("a", encoding="utf-8", buffering=1)
        try:
            self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        except OSError:
            self.log.close()
            raise

    def send(self, result) -> None:
        payload = snapshot_payload(result, self.boot_id, self.seq)
        data = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8")
        parse_nav_datagram(data)
        sent = self.socket.sendto(data, self.board)
        if sent != len(data):
            raise OSError(f"short UDP send: {sent}/{len(data)}")
        self.log.write(json.dumps({
            "tx_time": datetime.now().astimezone().isoformat(),
            "seq": self.seq, "boot_id": self.boot_id, "payload": payload,
        }, separators=(",", ":"), allow_nan=False) + "\n")
        self.log.flush()
        self.seq += 1
        if self.viewer:
            sent = self.socket.sendto(data, self.viewer)
            if sent != len(data):
                raise OSError(f"short viewer UDP send: {sent}/{len(data)}")

    def close(self) -> None:
        self.socket.close()
        self.log.close()
