import io
import json
import subprocess
import tempfile
import unittest
from datetime import datetime, timezone
from pathlib import Path
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

from amoled_Pysim.comm_and_io import GpsSample
from amoled_Pysim.raw_gpx_replay import main as raw_replay_main
from amoled_Pysim.track_gps_udp import format_gga, format_rmc

from cpp_core_parity import compare_core, compare_tiles, verify_comm_and_io


class CompareCoreTests(unittest.TestCase):
    def test_device_stats_render_and_speed_elevation_pipeline(self):
        rmc = "$GPRMC,123456,A,3245.0000,N,03514.4000,E,10,90,201226,,,"
        stopped = "$GPRMC,123457,A,3245.0000,N,03514.4000,E,0,90,201226,,,"
        missing_speed = "$GPRMC,123458,A,3245.0000,N,03514.4000,E,,90,201226,,,"
        def gga(altitude):
            return f"$GPGGA,123456,3245.0000,N,03514.4000,E,1,08,0.9,{altitude},M,0,M,,"

        steps = [
            ("1", rmc), (".25", gga("100")), (".25", gga("")),
            ("2.5", gga("105")), (".01", "EMPTY"),
            ("1", rmc), (".25", missing_speed), (".25", stopped),
            ("1", rmc), (".25", "NOFIX"), (".25", gga("")),
            ("1", rmc), (".25", "STALL"), (".25", gga("")),
            ("1", rmc + "~" + gga("105")), ("1", gga("105") + "~" + rmc),
        ]
        from amoled_Pysim.hybrid_udp import snapshot_payload
        from amoled_Pysim.step_schedular import StepScheduler
        snapshot = snapshot_payload(StepScheduler(route_points=[
            {"lat": 32, "lon": 35, "ele": -12.5}
        ]).run_step(dt_sec=.25), 1, 1)
        snapshot.pop("elevation_m", None)
        def hybrid(**fields):
            return "HYBRID_ELEVATION|" + json.dumps({**snapshot, **fields})
        commands = [
            "ELEVATION_VALIDATE",
            "METRICS_SEQUENCE|" + "|".join(item for step in steps for item in step),
            "STATS_RENDER|17.4|274",
            "STATS_RENDER|0|none",
            hybrid(), hybrid(elevation_m=None), hybrid(elevation_m=-12.5),
            hybrid(elevation_m=True), hybrid(elevation_m=float("inf")),
            "PAGE_DOTS|MAP", "PAGE_DOTS|STATS",
        ]
        with tempfile.TemporaryDirectory(prefix="activity_stats_") as tmp:
            exe = verify_comm_and_io.build_harness(Path(tmp))
            result = subprocess.run([str(exe)], input="\n".join(commands) + "\n",
                                    text=True, capture_output=True, check=True)
        lines = result.stdout.splitlines()
        self.assertEqual(lines[0], "1|1|1|1|1|1|1")
        metrics = [item.split(",") for item in lines[1].split("|")]
        moving = 10 * 0.514444 * 3.6
        for i in (0, 1, 2, 3, 5, 6, 8, 11, 14, 15):
            self.assertAlmostEqual(float(metrics[i][0]), moving)
        for i in (4, 7, 9, 10, 12, 13):
            self.assertEqual(float(metrics[i][0]), 0)
        self.assertEqual([x[1] for x in metrics[:5]], ["none", "100", "100", "105", "105"])
        self.assertEqual([float(x[2]) for x in metrics[:5]], [0, 0, 0, 5, 5])
        self.assertEqual([int(x[3]) for x in metrics],
                         [1, 0, 0, 0, -1, 1, 0, 1, 1, -1, 0, 1, -1, 0, 1, 1])
        self.assertEqual(lines[4:9], ["1|none", "1|none", "1|-12.5", "0", "0"])
        map_dots = [entry.split(",") for entry in lines[9].split("|") if entry]
        stats_dots = [entry.split(",") for entry in lines[10].split("|") if entry]
        self.assertEqual([dot[1:4] for dot in map_dots], [["340", "20", "8"], ["340", "44", "8"]])
        self.assertEqual([dot[1:4] for dot in stats_dots], [dot[1:4] for dot in map_dots])
        self.assertEqual([dot[4] for dot in stats_dots], [map_dots[1][4], map_dots[0][4]])
        self.assertNotEqual(stats_dots[0][4], stats_dots[1][4])

        for line, speed, elevation in zip(lines[2:4], ("17.4", "0.0"), ("274", "--")):
            entries = [item.split(",") for item in line.split("|") if item]
            rects = [entry for entry in entries if entry[0] == "R"]
            outlines = [entry for entry in entries if entry[0] == "O"]
            dots = [entry for entry in entries if entry[0] == "C" and entry[1] == "340"]
            texts = [entry for entry in entries if entry[0] == "T"]
            self.assertEqual(len(rects), 5)  # clock pill and four cards
            self.assertEqual([entry[1:5] for entry in outlines], [entry[1:5] for entry in rects[1:]])
            self.assertEqual(dots, stats_dots)
            self.assertEqual(len({entry[5] for entry in rects[1:]}), 4)
            content = {entry[5] for entry in texts}
            self.assertTrue({"ACTIVITY STATS", "05:47", "00:11:34", "DISTANCE",
                             "SPEED", "ELEVATION", "ELEV. GAIN", "6.4", speed,
                             elevation, "+288", "km", "km/h", "m"} <= content)
            def bounds(entry):
                x, y, size = map(int, entry[1:4])
                return x, y, x + len(entry[5]) * 6 * size, y + 8 * size
            title = bounds(next(entry for entry in texts if entry[5] == "ACTIVITY STATS"))
            clock = bounds(next(entry for entry in texts if entry[5] == "05:47"))
            timer = bounds(next(entry for entry in texts if entry[5] == "00:11:34"))
            self.assertLessEqual(title[2], clock[0])
            self.assertEqual(title[1], clock[1])
            self.assertLess(clock[0], 260)
            self.assertLessEqual(title[3], timer[1])
            self.assertLessEqual(clock[2], int(dots[0][1]) - int(dots[0][3]))
            for entry in texts:
                left, top, right, bottom = bounds(entry)
                self.assertTrue(0 <= left < right <= 368, entry)
                self.assertTrue(0 <= top < bottom <= 448, entry)
            for rect in rects[1:]:
                x, y, width, height = map(int, rect[1:5])
                card_text = [bounds(entry) for entry in texts
                             if x <= int(entry[1]) < x + width and y <= int(entry[2]) < y + height]
                self.assertEqual(len(card_text), 3)
                for left, top, right, bottom in card_text:
                    self.assertTrue(x <= left < right <= x + width)
                    self.assertTrue(y <= top < bottom <= y + height)
                for a, b in zip(card_text, card_text[1:]):
                    self.assertLessEqual(a[3], b[1])

    def test_split_nmea_heading_and_raw_bearing_diagnostics(self):
        def rmc(speed, bearing):
            return f"$GPRMC,123456,A,3245.0000,N,03514.4000,E,{speed},{bearing},201226,,,"

        gga = "$GPGGA,123456,3245.0000,N,03514.4000,E,1,08,0.9,100,M,0,M,,"
        packets = [
            rmc(2, 90), gga, rmc(2, 90), gga, rmc(2, 270),
            gga, rmc(0, 0), rmc(2, 90), rmc(2, ""), gga,
        ]
        with tempfile.TemporaryDirectory(prefix="heading_sequence_") as tmp:
            exe = verify_comm_and_io.build_harness(Path(tmp))
            commands = [
                "HEADING_SEQUENCE|" + "|".join(packets),
                "NMEA_BEARING|" + rmc(2, 180) + "|" + gga,
                "NMEA_BEARING|" + gga + "|" + rmc(2, 180),
                "NMEA_BEARING|" + gga,
                "NMEA_BEARING|" + rmc(2, "") + "|" + gga,
                "NMEA_BEARING|$GPRMC,123456,V,,,,,,,",
                "NMEA_BEARING|" + rmc(2, 0),
                "NMEA_BEARING|" + rmc(2, 90) + "|" + gga.replace("123456", "123457"),
                "HEADING_BOUNDARY|HEAD_UP",
                "HEADING_BOUNDARY|NORTH_UP",
            ]
            result = subprocess.run(
                [str(exe)], input="\n".join(commands) + "\n",
                text=True, capture_output=True, check=True,
            )
        lines = result.stdout.strip().splitlines()
        values = [entry.split(",") for entry in lines[0].split("|")]
        self.assertEqual([int(v[0]) for v in values], [1, 0, 1, 0, 1, 0, 1, 1, 0, 0])
        self.assertEqual([int(v[2]) for v in values], [0, 0, 0, 0, 1, 0, 0, 0, 0, 0])
        headings = [float(v[1]) for v in values]
        self.assertEqual(headings[1], headings[0])
        self.assertGreater(headings[2], headings[1])
        self.assertEqual(headings[3], headings[2])
        self.assertEqual(headings[5], headings[4])
        self.assertEqual(headings[6], headings[5])
        self.assertEqual(headings[8], headings[7])
        self.assertEqual(headings[9], headings[8])
        self.assertEqual(lines[1:8], ["1|1|1", "1|1|1", "1|1|0", "1|1|0",
                                      "1|1|0", "1|1|1", "1|1|0"])
        for line in lines[8:]:
            first, stopped, slow, missing, boundary = map(float, line.split("|"))
            self.assertGreater(first, 0)
            self.assertEqual((stopped, slow, missing), (first, first, first))
            self.assertLess(boundary, first)

    def test_raw_replay_harness_reports_recording_transitions_and_gap_telemetry(self):
        when = datetime(2026, 12, 30, 6, 27, 34, 123000, tzinfo=timezone.utc)
        points = [
            {"lat": 32.0, "lon": 35.0, "ele": 10.0, "has_altitude": True,
             "time": when, "speed_mps": 2.0},
            {"lat": 32.001, "lon": 35.0, "ele": 12.0, "has_altitude": True,
             "time": when.replace(second=36), "speed_mps": 3.0},
        ]
        root = Path(__file__).resolve().parents[1]
        with tempfile.TemporaryDirectory(prefix="raw_replay_") as tmp:
            build = Path(tmp) / "build"
            subprocess.run(["cmake", "-S", str(root / "cpp_core_parity"), "-B", str(build)],
                           check=True, stdout=subprocess.DEVNULL)
            subprocess.run(["cmake", "--build", str(build), "--config", "Release",
                            "--target", "raw_replay_harness"],
                           check=True, stdout=subprocess.DEVNULL)
            executable = next(
                path for path in (build / "Release" / "raw_replay_harness.exe",
                                  build / "raw_replay_harness", build / "raw_replay_harness.exe")
                if path.exists()
            )
            log = Path(tmp) / "events.jsonl"
            with patch("amoled_Pysim.raw_gpx_replay.load_track_points", return_value=points):
                for mix in ("split", "gga"):
                    raw_replay_main(["--harness", str(executable), "--log", str(log),
                                     "--mix", mix, "--pacing", "gpx"])
                    rows = [json.loads(line) for line in log.read_text().splitlines()]
                    if mix == "split":
                        self.assertEqual([r["transition"] for r in rows],
                                         ["none", "set", "clear", "re-set"])
                        self.assertEqual(rows[1]["timestamp_source"], "RTC")
                        self.assertAlmostEqual(rows[1]["delta_ms"], -123, places=2)
                        self.assertEqual(rows[2]["elapsed_s"], 2)
                        self.assertGreater(rows[2]["speed_kmh"], 0)
                        self.assertAlmostEqual(rows[3]["speed_kmh"], rows[2]["speed_kmh"])
                        self.assertIsNone(rows[3]["last_buffered_elevation_m"])
                        self.assertEqual(rows[3]["sample_elevation_m"], 12)
                    else:
                        self.assertEqual([r["transition"] for r in rows], ["none", "none"])
                        self.assertEqual(rows[1]["last_buffered_elevation_m"], 12)
                        self.assertEqual(rows[1]["elev_gain_m"], 2)

    def test_rtc_gps_sync_and_nmea_time_sources(self):
        requests = [
            "RTC_SYNC",
            "NMEA_TIME|$GNZDA,123456.25,20,12,2026,,",
            "NMEA_TIME|$GNZDA,123456,31,02,2026,,",
            "NMEA_TIME|$GNZDA,256000,20,12,2026,,",
            "NMEA_TIME|$GPRMC,123456.25,A,3245.0000,N,03514.4000,E,0,0,201226,,,",
            "NMEA_TIME|$GPRMC,123456,V,,,,,,,",
            "NMEA_TIME|$GPGGA,123456.25,3245.0000,N,03514.4000,E,1,08,0.9,100.0,M,0,M,,"
            "|$GNZDA,123456.25,20,12,2026,,",
            "NMEA_TIME|$GNZDA,123456,20,12,2026,,*00",
            "NMEA_TIME|$GPGGA,123456.25,,,,,0,00,,,,,,,"
            "|$GNZDA,123456.25,20,12,2026,,",
            "NMEA_TIME|$GPRMC,123456,A,3245.0000,N,03514.4000,E,0,0,310226,,,",
        ]
        with tempfile.TemporaryDirectory(prefix="rtc_gps_sync_") as tmp:
            exe = verify_comm_and_io.build_harness(Path(tmp))
            result = subprocess.run([str(exe)], input="\n".join(requests) + "\n",
                                    text=True, capture_output=True, check=True)
        lines = result.stdout.splitlines()
        self.assertEqual(lines[0].split("|"), ["1"] * 15)
        expected = datetime(2026, 12, 20, 12, 34, 56, 250000, tzinfo=timezone.utc).timestamp()
        zda = lines[1].split("|")
        self.assertEqual(zda[:3], ["1", "0", "0"])
        self.assertEqual(float(zda[5]), expected)
        self.assertEqual(lines[2].split("|")[0], "0")
        self.assertEqual(lines[3].split("|")[0], "0")
        rmc = lines[4].split("|")
        self.assertEqual(rmc[:3], ["1", "1", "1"])
        self.assertEqual(float(rmc[3]), 45296.25)
        self.assertEqual(float(rmc[4]), expected)
        self.assertEqual(lines[5].split("|")[:3], ["1", "1", "0"])
        combined = lines[6].split("|")
        self.assertEqual(combined[:3], ["1", "1", "1"])
        self.assertEqual(float(combined[5]), expected)
        self.assertEqual(lines[7].split("|")[0], "0")
        self.assertEqual(lines[8].split("|")[:3], ["1", "1", "0"])
        self.assertEqual(lines[9].split("|")[0], "0")

    def test_wifi_modes_fallback_reconnect_and_udp_rebinding(self):
        with tempfile.TemporaryDirectory(prefix="wifi_lifecycle_") as tmp:
            exe = verify_comm_and_io.build_harness(Path(tmp))
            result = subprocess.run([str(exe)], input="WIFI_LIFECYCLE\n", text=True,
                                    capture_output=True, check=True)
        self.assertEqual(result.stdout.strip().split("|"), ["1"] * 18)

    def test_nmea_and_recording_metadata_pipeline(self):
        when = datetime(2026, 12, 20, 12, 34, 56, 250000, tzinfo=timezone.utc)
        sample = GpsSample("UDP", 1, 0, 32.75, 35.24, alt_m=123.4)
        rmc = format_rmc(sample, when, talker="GN").decode().strip()
        gga = format_gga(sample, when, talker="GN").decode().strip()
        nofix = "$GNGGA,123456.25,,,,,0,00,,,,,,,"
        commands = [
            f"NMEA_EXT|{rmc}|{gga}|$GNVTG,1,T,,M,1,N,1,K|$GNGSA,A,3|$GNZDA,123456,20,12,2026,,",
            f"NMEA_EXT|{gga}|{rmc}",
            f"NMEA_EXT|{rmc}|{nofix}",
            "NMEA_EXT|$GPRMC,123456,V,,,,,,,",
            "NMEA_EXT|$GNVTG,1,T,,M,1,N,1,K",
            "RTC_EPOCH",
            "GPX_GUARD",
            "GPX_HEX",
            "NMEA_GAIN|$GPGGA,123456,3245.0000,N,03514.4000,E,1,08,0.9,100.0,M,0,M,,"
            "|$GPRMC,123457,A,3245.0000,N,03514.4000,E,0,0,201226,,,"
            "|$GPGGA,123458,3245.0000,N,03514.4000,E,1,08,0.9,125.0,M,0,M,,",
        ]
        with tempfile.TemporaryDirectory(prefix="navigation_recording_") as tmp:
            exe = verify_comm_and_io.build_harness(Path(tmp))
            result = subprocess.run([str(exe)], input="\n".join(commands) + "\n",
                                    text=True, capture_output=True, check=True)
        lines = result.stdout.splitlines()
        for line in lines[:2]:
            values = line.split("|")
            self.assertEqual(values[:3], ["1", "1", "1"])
            self.assertAlmostEqual(float(values[5]), 123.4)
            self.assertEqual(values[6:9], ["1", "1", "8"])
            self.assertAlmostEqual(float(values[9]), 0.9)
            self.assertAlmostEqual(float(values[11]), when.timestamp())
            self.assertEqual(values[12], "1")
        self.assertEqual(lines[2].split("|")[2], "0")
        self.assertEqual(lines[3].split("|")[2], "0")
        self.assertEqual(lines[4], "1|0")
        rtc = lines[5].split("|")
        self.assertEqual((rtc[0], rtc[2]), ("1", "1"))
        self.assertEqual(float(rtc[1]), datetime(2026, 12, 20, 10, 34, 56, tzinfo=timezone.utc).timestamp())
        self.assertEqual(lines[6], "1|1|1|1|1|1|1")
        root = ET.fromstring(bytes.fromhex(lines[7]))
        ns = {"g": "http://www.topografix.com/GPX/1/1"}
        points = root.findall(".//g:trkpt", ns)
        self.assertEqual(root.findtext("g:metadata/g:desc", namespaces=ns),
                         "session_id=0123456789abcdef")
        self.assertEqual(root.findtext("g:trk/g:type", namespaces=ns), "cycling")
        self.assertEqual([p.findtext("g:ele", namespaces=ns) for p in points], ["100.0", "102.0"])
        self.assertEqual([p.findtext("g:time", namespaces=ns) for p in points],
                         ["2026-12-20T12:34:56.000Z", "2026-12-20T12:34:56.500Z"])
        self.assertEqual(lines[8], "1|25")

    def test_hardware_holds_position_and_zoom_preserves_panned_map_center(self):
        requests = [
            "GPS_HOLD",
            "ZOOM_UI",
            "ZOOM_ANCHOR|14|15|NORTH_UP|80|-60|0",
            "ZOOM_ANCHOR|15|14|HEAD_UP|80|-60|73",
            "ZOOM_ANCHOR|11|16|HEAD_UP|45|30|315",
            "ZOOM_ANCHOR|16|16|NORTH_UP|80|-60|0",
        ]
        with tempfile.TemporaryDirectory(prefix="navigation_render_test_") as tmp:
            exe = verify_comm_and_io.build_harness(Path(tmp))
            result = subprocess.run(
                [str(exe)], input="\n".join(requests) + "\n", text=True,
                capture_output=True, check=True,
            )
        lines = result.stdout.splitlines()
        self.assertEqual(lines[0], "1|1|1|1")
        self.assertEqual(lines[1], "1|1|1|1")
        for line in lines[2:]:
            values = line.split("|")
            self.assertEqual(values[0], "1")
            self.assertEqual(values[2], "1")
            self.assertAlmostEqual(float(values[5]), float(values[7]), places=12)
            self.assertAlmostEqual(float(values[6]), float(values[8]), places=12)

    def test_tile_parity_handles_pan_orientation_cache_hits_and_zoom(self):
        try:
            exe = compare_core.find_executable(None)
        except FileNotFoundError:
            self.skipTest("C++ parity executable has not been built")

        point = {
            "lat": 32.0, "lon": 35.0, "ele": 10.0,
            "speed_mps": 0.0, "bearing_deg": 0.0,
        }
        ticks = list(compare_tiles.track_ticks([point] * 8))
        for request in ticks:
            request.update(
                zoom_level=16, map_orientation="NORTH_UP",
                pan_active=False, pan_x=0.0, pan_y=0.0, viewport_width=368,
            )
        ticks[2].update(pan_active=True, pan_x=500.0, pan_y=-350.0)
        ticks[3].update(pan_active=False, pan_x=500.0, pan_y=-350.0)
        ticks[4].update(pan_active=True, pan_x=500.0, pan_y=-350.0, bearing_deg=810.0)
        ticks[5].update(
            pan_active=True, pan_x=500.0, pan_y=-350.0,
            bearing_deg=-270.0, map_orientation="HEAD_UP",
        )
        ticks[6].update(zoom_level=11, has_sample=False)
        ticks[7].update(zoom_level=11, has_sample=False)

        output = io.StringIO()
        self.assertEqual(compare_tiles.compare_ticks(ticks, exe, output), 0, output.getvalue())
        reports = [json.loads(line) for line in output.getvalue().splitlines()[:-1]]
        self.assertEqual(reports[1]["loads"], [])
        self.assertEqual(reports[1]["evictions"], [])
        self.assertNotEqual(reports[0]["center"], reports[2]["center"])
        self.assertTrue(reports[2]["loads"])
        self.assertTrue(reports[2]["evictions"])
        self.assertEqual(reports[0]["center"], reports[3]["center"])
        self.assertNotEqual(reports[4]["active_tiles"], reports[5]["active_tiles"])
        self.assertTrue(reports[6]["replacement"])
        self.assertEqual(reports[7]["loads"], [])
        self.assertEqual(reports[7]["evictions"], [])

    def test_tile_comparison_reports_step_input_and_exact_difference(self):
        try:
            exe = compare_core.find_executable(None)
        except FileNotFoundError:
            self.skipTest("C++ parity executable has not been built")

        point = {
            "lat": 32.0, "lon": 35.0, "ele": 10.0,
            "speed_mps": 0.0, "bearing_deg": 0.0,
        }
        request = next(compare_tiles.track_ticks([point]))
        original_step = compare_tiles.python_step

        def altered_python_step(engine, tick):
            result = original_step(engine, tick)
            result["active_tiles"][0][1] += 100
            return result

        output = io.StringIO()
        with patch.object(compare_tiles, "python_step", side_effect=altered_python_step):
            self.assertEqual(compare_tiles.compare_ticks([request], exe, output), 1)
        report = json.loads(output.getvalue().splitlines()[0])
        self.assertEqual(report["step"], 0)
        self.assertEqual(report["input"], request)
        self.assertEqual(report["differences"]["center"]["python"][1], 100)
        self.assertEqual(report["differences"]["center"]["cpp"][1], 0)

    def test_cpp_output_preserves_coordinate_precision(self):
        try:
            exe = compare_core.find_executable(None)
        except FileNotFoundError:
            self.skipTest("C++ parity executable has not been built")

        requests = [
            {"command": "init", "route": [], "zoom_level": 14},
            {
                "command": "step",
                "dt_sec": 1.0,
                "sim_time_sec": 1.0,
                "lat": 32.763734,
                "lon": 35.221716,
            },
            {"command": "shutdown"},
        ]
        result = subprocess.run(
            [str(exe)],
            input="".join(json.dumps(request) + "\n" for request in requests),
            capture_output=True,
            text=True,
            check=True,
        )
        response = json.loads(result.stdout.splitlines()[1])
        for field in ("lat", "lon"):
            self.assertEqual(response[field], requests[1][field])
            self.assertEqual(response["snapshot"][field], requests[1][field])

    def test_timed_route_is_sent_as_step_data(self):
        point = {
            "lat": 32.1,
            "lon": 34.2,
            "ele": 12.0,
            "speed_mps": 3.0,
            "bearing_deg": 45.0,
            "time": datetime(2026, 12, 16, tzinfo=timezone.utc),
        }
        process = Mock()
        process.stdout = io.StringIO(
            '{"type":"ready"}\n'
            '{"type":"step","gps_status":"FIX","lat":32.1,"lon":34.2}\n'
        )
        process.poll.return_value = None

        with (
            patch.object(compare_core, "find_executable"),
            patch.object(compare_core, "load_route", return_value=[point]),
            patch.object(compare_core.subprocess, "Popen", return_value=process),
            patch.object(compare_core, "python_step", return_value={}),
            patch.object(compare_core, "compare_step", return_value=[]),
            patch("sys.argv", ["compare_core.py", "--steps", "1"]),
            patch("sys.stdout", new_callable=io.StringIO),
        ):
            self.assertEqual(compare_core.main(), 0)

        requests = [json.loads(call.args[0]) for call in process.stdin.write.call_args_list]
        self.assertEqual(requests[0]["command"], "init")
        self.assertEqual(requests[1]["command"], "step")
        for field in ("lat", "lon", "ele", "speed_mps", "bearing_deg"):
            self.assertEqual(requests[1][field], point[field])
        self.assertEqual(requests[2]["command"], "shutdown")


if __name__ == "__main__":
    unittest.main()
