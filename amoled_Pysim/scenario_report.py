"""Incremental, best-effort record of firmware scenario snapshots."""

import ctypes
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import uuid


def desktop_directory():
    if os.name != "nt":
        return Path.home() / "Desktop"
    folder_id = (ctypes.c_ubyte * 16).from_buffer_copy(
        uuid.UUID("B4BFCC3A-DB2C-424C-B029-7FE99A87C641").bytes_le
    )
    path = ctypes.c_wchar_p()
    shell = ctypes.windll.shell32
    result = shell.SHGetKnownFolderPath(ctypes.byref(folder_id), 0, None, ctypes.byref(path))
    if result != 0:
        raise OSError(f"Cannot locate Windows Desktop (HRESULT {result:#x})")
    try:
        return Path(path.value)
    finally:
        ctypes.windll.ole32.CoTaskMemFree(ctypes.cast(path, ctypes.c_void_p))


def timestamp():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


class ScenarioReport:
    def __init__(self, directory, host, message):
        info = message.scenario
        if info is None:
            raise ValueError("scenario metadata required")
        self.key = (host, message.boot_id, info.id)
        name = f"imoled_scenario_{message.boot_id}_{info.id}_{uuid.uuid4().hex[:8]}.jsonl"
        self.path = Path(directory) / name
        self.file = self.path.open("x", encoding="utf-8")
        self.last_seq = info.first_seq - 1
        self.last_change = 0
        self.missing_packets = 0
        self.missing_changes = 0
        self.draw_failures = 0
        self.closed = False
        self.write({"type": "start", "source": host, "boot_id": message.boot_id,
                    "scenario_id": info.id, "first_seq": info.first_seq,
                    "note": "Device times are uptime milliseconds, not synchronized with PC UTC."})

    def write(self, entry):
        self.file.write(json.dumps(entry, separators=(",", ":"), allow_nan=False) + "\n")
        self.file.flush()

    def record(self, message, received_at, rendered_at, frame, drawn):
        info = message.scenario
        if info is None:
            raise ValueError("scenario metadata required")
        missing = max(0, message.seq - self.last_seq - 1)
        missing_changes = max(0, info.change - self.last_change - 1)
        self.missing_packets += missing
        self.missing_changes += missing_changes
        self.last_seq = message.seq
        self.last_change = info.change
        matches = frame is not None and frame.snapshot == message.snapshot
        expected_label = "HU ^" if message.snapshot.map_orientation == "HEAD_UP" else "NU N"
        frame_checks = (matches and frame.active_tiles == message.active_tiles
                        and frame.hud.orientation_label == expected_label)
        if not drawn or not frame_checks:
            self.draw_failures += 1
        snapshot = message.snapshot
        self.write({
            "type": "snapshot", "seq": message.seq, "sim_time_sec": message.sim_time_sec,
            "scenario_status": info.status, "change": info.change,
            "start_uptime_ms": info.start_ms, "change_uptime_ms": info.change_ms,
            "send_attempt_uptime_ms": info.sent_ms, "received_utc": received_at,
            "draw_completed_utc": rendered_at, "draw_completed": drawn,
            "frame_matches_snapshot": matches, "frame_checks_passed": bool(frame_checks),
            "rider_position_px": frame.rider_position if frame else None,
            "orientation_label": frame.hud.orientation_label if frame else None,
            "missing_packets_before": missing,
            "missing_changes_before": missing_changes, "zoom": snapshot.zoom,
            "orientation": snapshot.map_orientation, "pan_active": snapshot.pan_active,
            "pan_offset_px": snapshot.pan_offset_px, "brightness_pct": snapshot.brightness_pct,
            "track_status": message.track_status, "has_fix": message.has_fix,
            "gps_status": snapshot.gps_status.value, "active_tiles": message.active_tiles,
        })

    def finish(self, status):
        if self.closed:
            return
        complete = (status == "complete" and not self.missing_packets
                    and not self.missing_changes and not self.draw_failures)
        self.write({"type": "summary", "status": "complete" if complete else "incomplete",
                    "reason": status, "missing_packets": self.missing_packets,
                    "missing_changes": self.missing_changes, "draw_failures": self.draw_failures,
                    "last_change": self.last_change, "ended_utc": timestamp(),
                    "note": "Successful drawing does not verify physical pixels or one-way latency."})
        self.file.close()
        self.closed = True
