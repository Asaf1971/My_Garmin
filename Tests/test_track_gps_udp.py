import unittest
import xml.etree.ElementTree as ET
from datetime import datetime, timedelta, timezone
from pathlib import Path
import socket
from tempfile import TemporaryDirectory
from unittest.mock import patch

import gpxpy

from amoled_Pysim.comm_and_io import GpsSample, GpsStreamMux, GpxRecorder, UdpGpsBridge, load_track_points, validate_gps_sample
from amoled_Pysim.gps_udp_receiver import LiveGpsUdpReceiver, parse_nmea_datagram, parse_nmea_sentence
from amoled_Pysim.nav_core import NavigationEngine
from amoled_Pysim.raw_gpx_replay import main as raw_replay_main, replay_packets
from amoled_Pysim.track_gps_udp import _sample_when, format_gga, format_rmc


class TrackGpsUdpTests(unittest.TestCase):
    def test_merged_rmc_gga_speed_availability_in_both_orders(self):
        sample = GpsSample("UDP", 1, 1, 32.75, 35.24, alt_m=100, speed_mps=5)
        when = datetime(2026, 12, 20, 12, 34, 56, tzinfo=timezone.utc)
        rmc, gga = format_rmc(sample, when), format_gga(sample, when)
        for packet in (rmc + gga, gga + rmc):
            fixes = parse_nmea_datagram(packet.decode("ascii"))
            self.assertEqual(len(fixes), 1)
            self.assertTrue(fixes[0]["speed_available"])
            self.assertAlmostEqual(fixes[0]["speed_mps"], 5, places=2)
            self.assertEqual(fixes[0]["ele"], 100)

    def test_live_fix_loss_reaches_engine_and_recovers(self):
        receiver = LiveGpsUdpReceiver()
        mux = GpsStreamMux(udp_bridge=UdpGpsBridge(receiver))
        mux.set_live_gps(True)
        engine = NavigationEngine(extrapolate_without_gps=False)
        def tick():
            return mux.build_tick_input(dt_sec=.25, sim_time_sec=1)
        self.assertFalse(tick().gps_fix_lost)
        sample = GpsSample("UDP", 1, 1, 32.75, 35.24, alt_m=100, speed_mps=5)
        when = datetime(2026, 12, 20, 12, 34, 56, tzinfo=timezone.utc)
        packet = format_rmc(sample, when) + format_gga(sample, when)
        receiver._process_datagram(packet)
        self.assertAlmostEqual(engine.step(tick()).speed_kmh, 18, places=2)
        self.assertAlmostEqual(engine.step(tick()).speed_kmh, 18, places=2)
        receiver._process_datagram(b"$GNGGA,123457,,,,,0,00,,,,,,,\r\n")
        no_fix = tick()
        self.assertTrue(no_fix.gps_fix_lost)
        self.assertEqual(engine.step(no_fix).speed_kmh, 0)
        receiver._process_datagram(packet)
        recovered = tick()
        self.assertFalse(recovered.gps_fix_lost)
        self.assertAlmostEqual(engine.step(recovered).speed_kmh, 18, places=2)

    def test_raw_replay_mixes_and_gpx_pacing(self):
        when = datetime(2026, 12, 30, 6, 27, 34, 123000, tzinfo=timezone.utc)
        points = [
            {"lat": 32.0, "lon": 35.0, "ele": 10.0, "has_altitude": True,
             "time": when + timedelta(seconds=i * 2), "speed_mps": 2.0}
            for i in range(3)
        ]
        split = list(replay_packets(points, 0, 3, "split", "gpx"))
        self.assertEqual([x[3] for x in split], ["rmc", "gga"] * 3)
        self.assertEqual([x[2] for x in split], [0, 0, 2, 2, 4, 4])
        self.assertEqual(
            [parse_nmea_sentence(x[4].decode())["nmea_time"] for x in split],
            ["062734.123", "062734.123", "062736.123", "062736.123",
             "062738.123", "062738.123"],
        )
        for mix, expected in (("rmc", ["rmc"] * 3), ("gga", ["gga"] * 3),
                              ("alternating", ["rmc", "gga", "rmc"])):
            packets = list(replay_packets(points, 0, 3, mix, "fixed"))
            self.assertEqual([x[3] for x in packets], expected)
            self.assertEqual([x[2] for x in packets], [0, 0.5, 1])
        with self.assertRaisesRegex(ValueError, "time must increase"):
            list(replay_packets([points[1], points[0]], 0, 2, "split", "gpx"))

    def test_raw_replay_sends_separate_udp_datagrams(self):
        when = datetime(2026, 12, 30, tzinfo=timezone.utc)
        points = [
            {"lat": 32.0, "lon": 35.0, "ele": 0.0, "has_altitude": False,
             "time": when + timedelta(seconds=i * 2)}
            for i in range(2)
        ]
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1", 0))
            receiver.settimeout(2)
            port = receiver.getsockname()[1]
            with patch("amoled_Pysim.raw_gpx_replay.load_track_points", return_value=points), \
                 patch("amoled_Pysim.raw_gpx_replay.time.monotonic", return_value=0), \
                 patch("amoled_Pysim.raw_gpx_replay.time.sleep") as sleep:
                self.assertEqual(raw_replay_main([
                    "--board-ip", "127.0.0.1", "--port", str(port),
                    "--pacing", "gpx", "--mix", "split",
                ]), 0)
            datagrams = [receiver.recvfrom(1024)[0] for _ in range(4)]
        self.assertEqual([packet[3:6] for packet in datagrams],
                         [b"RMC", b"GGA", b"RMC", b"GGA"])
        self.assertTrue(all(packet.endswith(b"\r\n") and packet.count(b"$") == 1
                            for packet in datagrams))
        self.assertEqual([call.args[0] for call in sleep.call_args_list], [2, 2])

    def test_metadata_talker_and_no_fix_after_valid_update(self):
        when = datetime(2026, 12, 20, 12, 34, 56, tzinfo=timezone.utc)
        sample = GpsSample("UDP", 1, 1, 32.75, 35.24, alt_m=100,
                           utc_epoch_sec=when.timestamp())
        packet = (format_rmc(sample, talker="GN") + format_gga(sample, talker="GN") +
                  b"$GNVTG,1,T,,M,1,N,1,K\r\n$GNGSA,A,3\r\n$GNZDA,123456,20,12,2026,,\r\n")
        receiver = LiveGpsUdpReceiver()
        receiver._process_datagram(packet)
        snapshot = receiver.get_snapshot()
        self.assertTrue(snapshot["valid"])
        self.assertEqual(snapshot["point"]["utc_epoch_sec"], when.timestamp())
        self.assertEqual(snapshot["point"]["fix_quality"], 1)
        self.assertEqual(snapshot["point"]["satellites"], 8)
        self.assertEqual(snapshot["point"]["hdop"], 0.9)
        receiver._process_datagram(b"$GNGGA,123457,,,,,0,00,,,,,,,\r\n")
        snapshot = receiver.get_snapshot()
        self.assertFalse(snapshot["valid"])
        self.assertIsNone(snapshot["point"])
        self.assertEqual(snapshot["status"]["fix_quality"], 0)
        receiver._process_datagram(b"$GPRMC,123458,V,,,,,,,\r\n")
        self.assertFalse(receiver.get_snapshot()["valid"])
        self.assertEqual(receiver.get_snapshot()["status"]["type"], "RMC")
        self.assertFalse(validate_gps_sample(GpsSample("UDP", 1, 1, 0, 0, hdop=float("nan"))).accepted)

    def test_gpx_export_retains_data_and_rejects_bad_points(self):
        with TemporaryDirectory() as directory:
            recorder = GpxRecorder(Path(directory))
            path = recorder.start_new()
            self.assertFalse(path.exists())
            point = {"lat": 32.75, "lon": 35.24, "ele": 123.4,
                     "time": "2026-12-20T12:34:56.250000Z",
                     "heart_rate": 140, "cadence": 80, "temperature": 23.5}
            recorder.record_point(point)
            for bad in (point, dict(point, time=None),
                        dict(point, time=datetime(2026, 12, 20, 12, 34, 57)),
                        dict(point, lat=float("nan"), time="2026-12-20T12:34:57Z")):
                with self.assertRaises(ValueError):
                    recorder.record_point(bad)
            recorder.close()
            root = ET.parse(path).getroot()
            ns = {"g": "http://www.topografix.com/GPX/1/1",
                  "t": "http://www.garmin.com/xmlschemas/TrackPointExtension/v1"}
            self.assertEqual(root.findtext("g:trk/g:type", namespaces=ns), "cycling")
            self.assertEqual(root.findtext(".//g:trkpt/g:ele", namespaces=ns), "123.4")
            self.assertEqual(root.findtext(".//g:trkpt/g:time", namespaces=ns),
                             "2026-12-20T12:34:56.250000Z")
            self.assertEqual(root.findtext(".//t:TrackPointExtension/t:hr", namespaces=ns), "140")
            with path.open(encoding="utf-8") as file:
                parsed = gpxpy.parse(file)
            self.assertEqual(parsed.tracks[0].segments[0].points[0].elevation, 123.4)

    def test_gpx_sync_failure_never_publishes_partial_file(self):
        with TemporaryDirectory() as directory:
            recorder = GpxRecorder(Path(directory))
            path = recorder.start_new()
            recorder.record_point({"lat": 32, "lon": 35, "time": "2026-12-20T12:34:56Z"})
            with patch("amoled_Pysim.comm_and_io.os.fsync", side_effect=OSError("sync failed")):
                with self.assertRaises(OSError):
                    recorder.close()
            self.assertFalse(path.exists())
            self.assertFalse(recorder.active)
            with self.assertRaises(RuntimeError):
                recorder.close()

    def test_rmc_and_gga_share_utc_time_and_gga_carries_altitude(self):
        sample = GpsSample(
            source="GPX", seq=1, timestamp_sec=0.5,
            lat=-32.750578, lon=35.243729, alt_m=13.0,
            speed_mps=2.5, bearing_deg=91.0,
        )
        when = datetime(2026, 12, 20, 12, 34, 56, 987654, tzinfo=timezone.utc)
        rmc = format_rmc(sample, when).decode("ascii").strip()
        gga = format_gga(sample, when).decode("ascii").strip()
        parsed_rmc = parse_nmea_sentence(rmc)
        parsed_gga = parse_nmea_sentence(gga)

        self.assertTrue(rmc.endswith(f"*{self._checksum(rmc)}"))
        self.assertTrue(gga.endswith(f"*{self._checksum(gga)}"))
        self.assertEqual(rmc.split("*", 1)[0].split(",")[0], "$GPRMC")
        self.assertEqual(gga.split("*", 1)[0].split(",")[0], "$GPGGA")
        self.assertEqual(parsed_rmc["nmea_time"], parsed_gga["nmea_time"])
        self.assertAlmostEqual(parsed_rmc["lat"], sample.lat, places=5)
        self.assertAlmostEqual(parsed_rmc["lon"], sample.lon, places=5)
        self.assertAlmostEqual(parsed_rmc["speed_mps"], sample.speed_mps, places=3)
        self.assertAlmostEqual(parsed_rmc["bearing_deg"], sample.bearing_deg)
        self.assertEqual(parsed_gga["ele"], sample.alt_m)
        gga_fields = gga.split("*", 1)[0].split(",")
        self.assertEqual(gga_fields[6:9], ["1", "08", "0.9"])
        self.assertEqual(gga_fields[9], "13.0")
        self.assertEqual(gga_fields[10:13], ["M", "0.0", "M"])

    def test_missing_elevation_and_invalid_fix_are_encoded_without_fake_values(self):
        sample = GpsSample(
            source="GPX", seq=1, timestamp_sec=1.0, lat=32.75, lon=35.24,
            alt_m=0.0,
        )
        when = datetime(2026, 12, 20, 12, 34, 56, tzinfo=timezone.utc)
        gga = format_gga(sample, when, altitude_available=False).decode("ascii").strip()
        gga_fields = gga.split("*", 1)[0].split(",")
        self.assertEqual(gga_fields[6], "1")
        self.assertEqual(gga_fields[9], "")

        invalid_sample = GpsSample(
            source="GPX", seq=1, timestamp_sec=1.0, lat=32.75, lon=35.24,
            alt_m=0.0, valid=False,
        )
        rmc = format_rmc(invalid_sample, when).decode("ascii").strip()
        invalid_gga = format_gga(invalid_sample, when, altitude_available=False).decode("ascii").strip()

        self.assertEqual(rmc.split("*", 1)[0].split(",")[2], "V")
        self.assertEqual(invalid_gga.split("*", 1)[0].split(",")[6], "0")
        self.assertFalse(parse_nmea_sentence(rmc)["valid"])
        self.assertFalse(parse_nmea_sentence(invalid_gga)["valid"])
        nan_altitude = GpsSample(
            source="GPX", seq=1, timestamp_sec=1.0, lat=32.75, lon=35.24,
            alt_m=float("nan"),
        )
        nan_gga = format_gga(nan_altitude, when).decode("ascii").strip()
        self.assertEqual(nan_gga.split("*", 1)[0].split(",")[9], "")

    def test_receiver_merges_bundled_or_separate_sentences_once_per_fix(self):
        sample = GpsSample(
            source="GPX", seq=1, timestamp_sec=0.5, lat=32.75, lon=35.24,
            alt_m=100.0, speed_mps=2.5, bearing_deg=91.0,
        )
        when = datetime(2026, 12, 20, 12, 34, 56, 500000, tzinfo=timezone.utc)
        rmc = format_rmc(sample, when)
        gga = format_gga(sample, when)

        bundled = LiveGpsUdpReceiver()
        bundled._process_datagram(rmc + gga)
        bundled_snapshot = bundled.get_snapshot()
        self.assertEqual(bundled_snapshot["seq"], 1)
        self.assertEqual(bundled_snapshot["sentences"], 2)
        self.assertAlmostEqual(bundled_snapshot["point"]["ele"], 100.0)
        self.assertAlmostEqual(bundled_snapshot["point"]["speed_mps"], 2.5, places=3)

        separate = LiveGpsUdpReceiver()
        separate._process_datagram(rmc)
        self.assertIsNone(separate.get_snapshot()["point"])
        separate._process_datagram(gga)
        separate_snapshot = separate.get_snapshot()
        self.assertEqual(separate_snapshot["seq"], 1)
        self.assertAlmostEqual(separate_snapshot["point"]["ele"], 100.0)
        self.assertAlmostEqual(separate_snapshot["point"]["speed_mps"], 2.5, places=3)
        self.assertTrue(separate_snapshot["point"]["bearing_valid"])

        reverse = LiveGpsUdpReceiver()
        reverse._process_datagram(gga + rmc)
        reverse_snapshot = reverse.get_snapshot()
        self.assertEqual(reverse_snapshot["seq"], 1)
        self.assertAlmostEqual(reverse_snapshot["point"]["ele"], 100.0)
        self.assertAlmostEqual(reverse_snapshot["point"]["speed_mps"], 2.5, places=3)

        rmc_only = LiveGpsUdpReceiver()
        rmc_only._process_datagram(rmc)
        rmc_only._flush_pending(force=True)
        self.assertEqual(rmc_only.get_snapshot()["seq"], 1)

    def test_orphan_gga_and_rmc_without_course_do_not_publish_valid_bearing(self):
        sample = GpsSample("GPX", 1, 0, 32.75, 35.24, speed_mps=2, bearing_deg=180)
        when = datetime(2026, 12, 20, 12, 34, 56, tzinfo=timezone.utc)
        receiver = LiveGpsUdpReceiver()
        receiver._process_datagram(format_rmc(sample, when))
        receiver._flush_pending(force=True)
        self.assertTrue(receiver.get_snapshot()["point"]["bearing_valid"])
        receiver._process_datagram(format_gga(sample, when))
        receiver._flush_pending(force=True)
        point = receiver.get_snapshot()["point"]
        self.assertFalse(point["bearing_valid"])
        self.assertFalse(point["speed_available"])
        bridge = UdpGpsBridge(receiver)
        self.assertFalse(bridge.poll_samples(1)[0].bearing_valid)
        self.assertFalse(bridge.last_sample.speed_available)
        no_course = "$GPRMC,123456,A,3245.0000,N,03514.4000,E,2,,201226,,,"
        receiver._process_datagram(no_course)
        receiver._flush_pending(force=True)
        self.assertFalse(receiver.get_snapshot()["point"]["bearing_valid"])

    def test_timestamp_uses_gpx_time_or_sample_elapsed_time(self):
        sample = GpsSample(source="GPX", seq=1, timestamp_sec=3.0, lat=0.0, lon=0.0)
        fallback = datetime(2026, 12, 20, tzinfo=timezone.utc)
        gpx_time = datetime(2026, 12, 19, 10, tzinfo=timezone.utc)

        self.assertEqual(_sample_when({"time": gpx_time}, sample, fallback), gpx_time)
        self.assertEqual(
            _sample_when({"time": None}, sample, fallback),
            fallback + timedelta(seconds=3.0),
        )

    def test_gpx_loader_preserves_missing_altitude_for_gga(self):
        gpx = """<?xml version="1.0"?>
<gpx version="1.1" creator="test" xmlns="http://www.topografix.com/GPX/1/1">
  <trk><trkseg>
    <trkpt lat="32.75" lon="35.24"><time>2026-12-20T12:34:56Z</time></trkpt>
  </trkseg></trk>
</gpx>"""
        with TemporaryDirectory() as directory:
            path = Path(directory) / "no-elevation.gpx"
            path.write_text(gpx, encoding="utf-8")
            point = load_track_points(path)[0]

        sample = GpsSample(
            source="GPX", seq=1, timestamp_sec=0.0, lat=point["lat"], lon=point["lon"],
            alt_m=point["ele"],
        )
        gga = format_gga(
            sample,
            point["time"],
            altitude_available=point["has_altitude"],
        ).decode("ascii").strip()
        self.assertFalse(point["has_altitude"])
        self.assertEqual(gga.split("*", 1)[0].split(",")[9], "")

    def test_rmc_rejects_out_of_range_coordinates(self):
        sample = GpsSample(source="GPX", seq=1, timestamp_sec=0, lat=91, lon=0)
        with self.assertRaises(ValueError):
            format_rmc(sample)

    def test_rmc_rejects_invalid_speed_and_bearing(self):
        with self.assertRaises(ValueError):
            format_rmc(GpsSample(
                source="GPX", seq=1, timestamp_sec=0, lat=0, lon=0, speed_mps=-1,
            ))
        with self.assertRaises(ValueError):
            format_rmc(GpsSample(
                source="GPX", seq=1, timestamp_sec=0, lat=0, lon=0, bearing_deg=float("nan"),
            ))

    @staticmethod
    def _checksum(sentence: str) -> str:
        body = sentence[1:sentence.index("*")]
        checksum = 0
        for character in body:
            checksum ^= ord(character)
        return f"{checksum:02X}"


if __name__ == "__main__":
    unittest.main()
