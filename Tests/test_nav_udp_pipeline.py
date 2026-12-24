import json
import os
import socket
import subprocess
import sys
import tempfile
import unittest
from datetime import datetime

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")

from amoled_Pysim.nav_udp_protocol import SequenceGuard, parse_nav_datagram
from amoled_Pysim.scenario_report import ScenarioReport
from amoled_Pysim.compare_hybrid_logs import compare
from amoled_Pysim.comm_and_io import UiEventType
from amoled_Pysim.hybrid_udp import HybridSender, desktop_defaults
from amoled_Pysim.step_schedular import StepScheduler
from pathlib import Path


def packet(**changes):
    data = {
        "version": 1, "msg_type": "NAV_RENDER_SNAPSHOT", "boot_id": 123,
        "seq": 7, "sim_time_sec": 8.0, "active_tiles": [[3, 0, 0], [3, -1, 0]],
        "lat": 32.750578, "lon": 35.243729, "speed_kmh": 3.0,
        "heading_deg": 45.0, "distance_km": 0.1, "elev_gain_m": 2.0,
        "gps_status": "GPS", "gps_lost_sec": 0.0, "pos_uncertainty_m": 2.0,
        "state": "NAV_RECORDING", "zoom": 14, "map_orientation": "HEAD_UP",
        "pan_active": False, "pan_offset_px": [0.0, 0.0],
        "rec_state": "IDLE_NAV", "brightness_pct": 100, "active_overlay": "NONE",
        "settings_selection": "BRIGHTNESS", "batt_pct": 100,
        "charger_connected": False, "has_fix": True, "power_simulated": True, "track_status": "PLAYING",
    }
    data.update(changes)
    return json.dumps(data).encode()


class NavUdpPipelineTests(unittest.TestCase):
    def test_interactive_desktop_entry_sends_fixed_cadence(self):
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory() as directory, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(2)
            path = Path(directory)
            config = path / "config.h"
            config.write_text('constexpr char kDesktopIp[] = "127.0.0.1";\n'
                              'constexpr unsigned short kDesktopPort = 5005;\n')
            tx = path / "tx.jsonl"
            completed = subprocess.run(
                [sys.executable, str(root / "amoled_Pysim" / "Garmin_pydisp.py"),
                 "--board-ip", "127.0.0.1", "--board-port", str(receiver.getsockname()[1]),
                 "--config", str(config), "--track", str(root / "data" / "track01.gpx"),
                 "--tx-log", str(tx), "--steps", "4", "--auto-navigate"],
                cwd=root, env={**os.environ, "SDL_VIDEODRIVER": "dummy", "SDL_AUDIODRIVER": "dummy"},
                capture_output=True, text=True, timeout=30,
            )
            self.assertEqual(completed.returncode, 0, completed.stderr)
            first = parse_nav_datagram(receiver.recvfrom(8193)[0])
            second = parse_nav_datagram(receiver.recvfrom(8193)[0])
            self.assertEqual((first.seq, second.seq), (0, 1))
            self.assertEqual((first.sim_time_sec, second.sim_time_sec), (0.5, 1.0))
            records = [json.loads(line) for line in tx.read_text().splitlines()]
            self.assertEqual(len(records), 4)
            elapsed = (datetime.fromisoformat(records[1]["tx_time"]) -
                       datetime.fromisoformat(records[0]["tx_time"])).total_seconds()
            self.assertGreaterEqual(elapsed, 0.4)

    def test_hybrid_sender_and_execution_log_comparison(self):
        scheduler = StepScheduler(route_points=[
            {"lat": 32.7, "lon": 35.2, "speed_mps": 1.0, "bearing_deg": 45},
            {"lat": 32.7001, "lon": 35.2001, "speed_mps": 1.0, "bearing_deg": 90},
        ])
        with tempfile.TemporaryDirectory() as directory, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver, \
             socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as viewer:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(2)
            viewer.bind(("127.0.0.1", 0))
            viewer.settimeout(2)
            tx = Path(directory) / "tx.jsonl"
            rx = Path(directory) / "rx.jsonl"
            sender = HybridSender(receiver.getsockname(), viewer.getsockname(), tx)
            try:
                for _ in range(4):
                    result = scheduler.run_step(dt_sec=0.25)
                    sender.send(result)
                    self.assertEqual(receiver.recvfrom(8193)[0], viewer.recvfrom(8193)[0])
                self.assertTrue(scheduler.handle_button_press("TOP", 100))
                scheduler.ui_controls.adjust_zoom_level(1)
                self.assertTrue(scheduler.handle_button_press("TOP", 100))
                scheduler.page = "STATS"
                self.assertTrue(scheduler.handle_ui_event(
                    UiEventType.SET_MAP_PAN, {"pan_active": True, "pan_offset_px": (20.0, -10.0)}))
                result = scheduler.run_step(dt_sec=0.25, toggle_orientation=True)
                sender.send(result)
                packet_data, _ = receiver.recvfrom(8193)
                message = parse_nav_datagram(packet_data)
                self.assertEqual(viewer.recvfrom(8193)[0], packet_data)
                self.assertEqual(message.snapshot.zoom, 15)
                self.assertEqual(message.snapshot.map_orientation, "NORTH_UP")
                self.assertTrue(message.snapshot.pan_active)
                self.assertEqual(message.snapshot.pan_offset_px, (20.0, -10.0))
                self.assertEqual(message.snapshot.page, "STATS")
                self.assertEqual(message.snapshot.recording_elapsed_sec, 0.25)
                self.assertEqual(message.sim_time_sec, 1.25)
                self.assertTrue(message.render_tiles)
                self.assertTrue(all(tile[0] == 15 for tile in message.render_tiles))
            finally:
                sender.close()
            sent = [json.loads(line) for line in tx.read_text().splitlines()]
            self.assertEqual([entry["seq"] for entry in sent], list(range(5)))
            self.assertEqual(sent[-1]["payload"], json.loads(packet_data))
            execution = []
            for entry in sent:
                payload = entry["payload"]
                execution.append({**{name: payload[name] for name in (
                    "boot_id", "seq", "zoom", "heading_deg", "map_orientation",
                    "pan_active", "pan_offset_px", "active_tiles")},
                    "parse_ok": True, "applied": True})
            rx.write_text("".join(json.dumps(entry) + "\n" for entry in execution))
            self.assertEqual(compare(tx, rx)["missing"], [])
            execution.pop(0)
            execution[-1]["zoom"] = 11
            execution[-1]["pan_offset_px"] = [999, 0]
            execution[-1]["heading_deg"] = -1
            execution.append({"parse_ok": False, "error": "invalid"})
            rx.write_text("".join(json.dumps(entry) + "\n" for entry in execution))
            summary = compare(tx, rx)
            self.assertEqual(len(summary["missing"]), 1)
            self.assertEqual(summary["mismatches"][0]["fields"],
                             ["zoom", "heading_deg", "pan_offset_px"])
            self.assertEqual(len(summary["invalid"]), 1)

    def test_desktop_config_uses_explicit_constants(self):
        with tempfile.TemporaryDirectory() as directory:
            config = Path(directory) / "config.h"
            config.write_text('constexpr char kDesktopIp[] = "127.0.0.1";\n'
                              'constexpr unsigned short kDesktopPort = 5005;\n')
            self.assertEqual(desktop_defaults(config), ("127.0.0.1", 5005))
            config.write_text("constexpr int kDesktopPort = 0;\n")
            with self.assertRaises(ValueError):
                desktop_defaults(config)

    def test_packet_validation_rejects_malformed_and_out_of_range_fields(self):
        invalid = (
            b"{",
            b"\xff",
            b" " * 8193,
            packet(version=True),
            packet(seq=True),
            packet(lat=float("nan")),
            packet(lon=181),
            packet(heading_deg=360),
            packet(gps_status="UNKNOWN"),
            packet(map_orientation="SOUTH_UP"),
            packet(zoom=17),
            packet(active_tiles=[[3, True, 0]]),
            packet(active_tiles=[[2, 0, 0]]),
            packet(active_tiles=[[3, 0, 0], [3, 0, 0]]),
            packet(render_tiles=[]),
            packet(render_tiles=[[14, 1, 2], [14, 1, 2]]),
            packet(render_tiles=[[13, 1, 2]]),
            packet(render_tiles=[[14, -1, 2]]),
            packet(render_tiles=[[14, i, 0] for i in range(17)]),
            packet(pan_offset_px=[0]),
            packet(batt_pct=101),
            packet(charger_connected=1),
            packet(has_fix=False),
            packet(track_status="MISSING"),
            packet(page="OTHER"),
            packet(recording_elapsed_sec=-1),
            packet(recording_elapsed_sec=float("nan")),
            packet(recording_elapsed_sec=True),
            packet(clock_hhmm=1234),
        )
        for data in invalid:
            with self.subTest(data=data[:120]):
                with self.assertRaises(ValueError):
                    parse_nav_datagram(data)

    def test_render_tiles_are_optional_and_absolute(self):
        legacy = parse_nav_datagram(packet())
        self.assertEqual((legacy.snapshot.page, legacy.snapshot.recording_elapsed_sec), ("MAP", 0))
        self.assertEqual(legacy.snapshot.clock_hhmm, "00:00")
        menu = parse_nav_datagram(packet(
            state="MAIN_MENU", main_menu_selection="BATTERY", power_level="LOW_POWER",
            batt_pct=17, charger_connected=True,
        )).snapshot
        self.assertEqual((menu.main_menu_selection.value, menu.power_level, menu.battery_pct, menu.charger_connected),
                         ("BATTERY", "LOW_POWER", 17, True))
        self.assertEqual(parse_nav_datagram(packet(clock_hhmm="17:42")).snapshot.clock_hhmm, "17:42")
        for changes in ({"main_menu_selection": "UNKNOWN"}, {"power_level": "UNKNOWN"}):
            with self.assertRaises(ValueError):
                parse_nav_datagram(packet(**changes))
        self.assertIsNone(parse_nav_datagram(packet()).render_tiles)
        value = [[14, 9795, 6612], [14, 9796, 6612]]
        self.assertEqual(parse_nav_datagram(packet(render_tiles=value)).render_tiles,
                         tuple(map(tuple, value)))

    def test_sequence_guard_handles_reordering_and_boot_changes(self):
        guard = SequenceGuard()
        def accept(**changes):
            return guard.accept("127.0.0.1", parse_nav_datagram(packet(**changes)))
        self.assertTrue(accept())
        self.assertFalse(accept())
        self.assertFalse(accept(seq=6, sim_time_sec=9))
        self.assertFalse(accept(seq=8, sim_time_sec=7))
        self.assertTrue(accept(seq=8, sim_time_sec=9))
        self.assertTrue(accept(boot_id=456, seq=0, sim_time_sec=1))
        self.assertFalse(accept(boot_id=123, seq=9, sim_time_sec=10))

    def test_udp_packet_produces_blue_rider_frame(self):
        import pygame
        from amoled_Pysim.Render_display import DisplayRenderer, SCREEN_H, SCREEN_W

        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(2)
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(packet(), receiver.getsockname())
            data, _ = receiver.recvfrom(8193)
        message = parse_nav_datagram(data)
        pygame.init()
        try:
            surface = pygame.display.set_mode((SCREEN_W, SCREEN_H))
            renderer = DisplayRenderer(rider_color=(30, 120, 255))
            for mode in ("HEAD_UP", "NORTH_UP"):
                with self.subTest(mode=mode):
                    message = parse_nav_datagram(packet(
                        map_orientation=mode, pan_active=True, pan_offset_px=[15.0, -12.0],
                    ))
                    frame = renderer.render(message.snapshot, active_tiles=message.active_tiles)
                    renderer.draw(surface, frame)
                    x, y = map(int, frame.rider_position)
                    self.assertEqual(tuple(surface.get_at((x + 5, y)))[:3], (30, 120, 255))
                    self.assertEqual(tuple(surface.get_at((x + 10, y)))[:3], (255, 255, 255))
                    self.assertNotEqual((x, y), (SCREEN_W // 2, SCREEN_H // 2))
                    self.assertEqual(frame.active_tiles, ((3, 0, 0), (3, -1, 0)))
            message = parse_nav_datagram(packet(
                has_fix=False, gps_status="NAV_FAIL", zoom=11, active_tiles=[[0, 0, 0]],
            ))
            frame = renderer.render(message.snapshot, show_rider=message.has_fix)
            renderer.draw(surface, frame)
            x, y = map(int, frame.rider_position)
            self.assertNotEqual(tuple(surface.get_at((x + 5, y)))[:3], (30, 120, 255))
        finally:
            pygame.quit()

    def test_scenario_metadata_rejects_missing_or_invalid_fields(self):
        info = {"id": 1, "status": "running", "first_seq": 7, "change": 0,
                "start_ms": 100, "change_ms": 100, "sent_ms": 110}
        self.assertEqual(parse_nav_datagram(packet(scenario=info)).scenario.id, 1)
        for invalid in ({}, {**info, "status": "unknown"}, {**info, "first_seq": 8},
                        {**info, "sent_ms": True}, None):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    parse_nav_datagram(packet(scenario=invalid))

    def test_scenario_report_records_render_and_missing_packets(self):
        import pygame
        from amoled_Pysim.Render_display import DisplayRenderer, SCREEN_H, SCREEN_W

        info = {"id": 1, "status": "running", "first_seq": 7, "change": 0,
                "start_ms": 100, "change_ms": 100, "sent_ms": 110}
        pygame.init()
        try:
            with tempfile.TemporaryDirectory() as directory:
                renderer = DisplayRenderer(rider_color=(30, 120, 255))
                surface = pygame.display.set_mode((SCREEN_W, SCREEN_H))
                first = parse_nav_datagram(packet(scenario=info))
                report = ScenarioReport(directory, "127.0.0.1", first)
                frame = renderer.render(first.snapshot, active_tiles=first.active_tiles)
                renderer.draw(surface, frame)
                report.record(first, "received", "drawn", frame, True)
                last = parse_nav_datagram(packet(
                    seq=9, sim_time_sec=8.5, brightness_pct=20, zoom=11,
                    active_tiles=[[0, 0, 0]],
                    scenario={**info, "status": "complete", "change": 2, "sent_ms": 200},
                ))
                frame = renderer.render(last.snapshot, active_tiles=last.active_tiles)
                renderer.draw(surface, frame)
                report.record(last, "received2", "drawn2", frame, True)
                report.finish("complete")
                entries = [json.loads(line) for line in report.path.read_text().splitlines()]
                self.assertEqual(entries[1]["send_attempt_uptime_ms"], 110)
                self.assertTrue(entries[1]["draw_completed"])
                self.assertTrue(entries[2]["frame_matches_snapshot"])
                self.assertTrue(entries[2]["frame_checks_passed"])
                self.assertEqual(entries[2]["brightness_pct"], 20)
                self.assertEqual(entries[-1]["status"], "incomplete")
                self.assertEqual(entries[-1]["missing_packets"], 1)
                self.assertEqual(entries[-1]["missing_changes"], 1)
        finally:
            pygame.quit()

    def test_scenario_interruption_does_not_claim_success(self):
        info = {"id": 1, "status": "running", "first_seq": 7, "change": 0,
                "start_ms": 100, "change_ms": 100, "sent_ms": 110}
        with tempfile.TemporaryDirectory() as directory:
            report = ScenarioReport(directory, "127.0.0.1", parse_nav_datagram(packet(scenario=info)))
            report.finish("receiver stopped")
            summary = json.loads(report.path.read_text().splitlines()[-1])
            self.assertEqual(summary["status"], "incomplete")

    def test_scenario_completed_report_and_brightness_drawing(self):
        import pygame
        from amoled_Pysim.Render_display import DisplayRenderer, SCREEN_H, SCREEN_W

        info = {"id": 2, "status": "complete", "first_seq": 7, "change": 1,
                "start_ms": 100, "change_ms": 150, "sent_ms": 160}
        pygame.init()
        try:
            with tempfile.TemporaryDirectory() as directory:
                renderer = DisplayRenderer(rider_color=(30, 120, 255))
                surface = pygame.display.set_mode((SCREEN_W, SCREEN_H))
                bright = parse_nav_datagram(packet(brightness_pct=100, scenario=info))
                frame = renderer.render(bright.snapshot, active_tiles=bright.active_tiles)
                renderer.draw(surface, frame)
                bright_total = sum(pygame.image.tostring(surface, "RGB"))
                dim = parse_nav_datagram(packet(brightness_pct=20, scenario=info))
                frame = renderer.render(dim.snapshot, active_tiles=dim.active_tiles)
                renderer.draw(surface, frame)
                self.assertLess(sum(pygame.image.tostring(surface, "RGB")), bright_total)
                report = ScenarioReport(directory, "127.0.0.1", dim)
                report.record(dim, "received", "drawn", frame, True)
                report.finish("complete")
                entries = [json.loads(line) for line in report.path.read_text().splitlines()]
                self.assertTrue(entries[1]["frame_checks_passed"])
                self.assertEqual(entries[-1]["status"], "complete")
        finally:
            pygame.quit()


if __name__ == "__main__":
    unittest.main()
