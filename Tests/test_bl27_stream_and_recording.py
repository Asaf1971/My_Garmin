"""BL-27 integration tests for GPS streams, navigation loss, and GPX recording."""

import math
import itertools
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path


_PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(_PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(_PROJECT_ROOT))

from amoled_Pysim import nav_core
from amoled_Pysim.comm_and_io import (
    GpsSample,
    GpsStreamMux,
    GpxRecorder,
    GpxStreamBridge,
    NavGpsStatus,
    NavTickInput,
    UdpGpsBridge,
)


class FakeUdpReceiver:
    def __init__(self, snapshot):
        self.snapshot = snapshot

    def get_snapshot(self):
        return self.snapshot


def sample_fields(sample):
    return (
        sample.seq,
        sample.timestamp_sec,
        sample.lat,
        sample.lon,
        sample.alt_m,
        sample.speed_mps,
        sample.bearing_deg,
        sample.valid,
    )


_recording_times = itertools.count(1797770096)


def solution_point(solution):
    return {
        "lat": solution.lat,
        "lon": solution.lon,
        "ele": 125.0,
        "time": next(_recording_times),
    }


class BL27StreamIntegrationTests(unittest.TestCase):
    def test_gpx_and_udp_muxes_produce_equivalent_samples_and_solutions(self):
        points = [
            {
                "lat": 47.0,
                "lon": 8.0,
                "ele": 125.0,
                "speed_mps": 4.5,
                "bearing_deg": 92.0,
            },
            {
                "lat": 47.0001,
                "lon": 8.0002,
                "ele": 127.0,
                "speed_mps": 5.0,
                "bearing_deg": 95.0,
            },
        ]
        gpx_bridge = GpxStreamBridge(points, tick_seconds=1.0, loop=False)
        gpx_bridge.start(reset=True)
        gpx_mux = GpsStreamMux(gpx_bridge=gpx_bridge)

        receiver = FakeUdpReceiver({"point": points[0], "seq": 1})
        udp_bridge = UdpGpsBridge(receiver)
        udp_mux = GpsStreamMux(udp_bridge=udp_bridge)
        udp_mux.set_live_gps(True)

        gpx_engine = nav_core.NavigationEngine(last_known_pos=(46.999, 7.999))
        udp_engine = nav_core.NavigationEngine(last_known_pos=(46.999, 7.999))
        gpx_samples = []
        udp_samples = []

        for index, (dt_sec, sim_time_sec) in enumerate(((0.25, 0.25), (0.75, 1.0))):
            if index:
                receiver.snapshot = {"point": points[index], "seq": index + 1}

            gpx_tick = gpx_mux.build_tick_input(
                dt_sec=dt_sec,
                sim_time_sec=sim_time_sec,
            )
            udp_tick = udp_mux.build_tick_input(
                dt_sec=dt_sec,
                sim_time_sec=sim_time_sec,
            )
            self.assertIsInstance(gpx_tick, NavTickInput)
            self.assertIsInstance(udp_tick, NavTickInput)
            self.assertEqual(len(gpx_tick.gps_samples), 1)
            self.assertEqual(len(udp_tick.gps_samples), 1)

            gpx_sample = gpx_tick.gps_samples[0]
            udp_sample = udp_tick.gps_samples[0]
            self.assertIsInstance(gpx_sample, GpsSample)
            self.assertIsInstance(udp_sample, GpsSample)
            self.assertEqual(gpx_sample.source, "GPX")
            self.assertEqual(udp_sample.source, "UDP")
            self.assertEqual(sample_fields(gpx_sample), sample_fields(udp_sample))

            gpx_samples.append(gpx_sample)
            udp_samples.append(udp_sample)
            self.assertEqual(
                gpx_engine.step(gpx_tick),
                udp_engine.step(udp_tick),
            )

        self.assertEqual([sample.seq for sample in gpx_samples], [1, 2])
        self.assertEqual([sample.seq for sample in udp_samples], [1, 2])
        self.assertTrue(all(a.seq < b.seq for a, b in zip(gpx_samples, gpx_samples[1:])))
        self.assertTrue(all(a.seq < b.seq for a, b in zip(udp_samples, udp_samples[1:])))
        self.assertEqual(gpx_bridge.rejected_samples, 0)
        self.assertEqual(udp_bridge.rejected_samples, 0)

    def test_malformed_stream_samples_are_rejected_without_stalling_ticks(self):
        engine = nav_core.NavigationEngine(last_known_pos=(47.0, 8.0))
        valid_tick = NavTickInput(
            dt_sec=0.5,
            sim_time_sec=0.5,
            gps_samples=(
                GpsSample(
                    source="UDP",
                    seq=1,
                    timestamp_sec=0.5,
                    lat=47.0,
                    lon=8.0,
                    speed_mps=2.0,
                ),
            ),
        )
        self.assertEqual(engine.step(valid_tick).gps_lost_sec, 0.0)

        gpx_bridge = GpxStreamBridge(
            [{"lat": math.nan, "lon": 8.0}],
            tick_seconds=1.0,
        )
        gpx_bridge.start(reset=True)
        gpx_mux = GpsStreamMux(gpx_bridge=gpx_bridge)
        gpx_tick = gpx_mux.build_tick_input(dt_sec=0.25, sim_time_sec=0.75)
        self.assertEqual(gpx_tick.gps_samples, ())
        self.assertEqual(gpx_bridge.rejected_samples, 1)
        gpx_loss = engine.step(gpx_tick)
        self.assertEqual(gpx_loss.gps_status, NavGpsStatus.IMU)
        self.assertEqual(gpx_loss.gps_lost_sec, 0.25)

        receiver = FakeUdpReceiver({
            "point": {"lat": 91.0, "lon": 8.0},
            "seq": 2,
        })
        udp_bridge = UdpGpsBridge(receiver)
        udp_mux = GpsStreamMux(udp_bridge=udp_bridge)
        udp_mux.set_live_gps(True)
        udp_tick = udp_mux.build_tick_input(dt_sec=0.25, sim_time_sec=1.0)
        self.assertEqual(udp_tick.gps_samples, ())
        self.assertEqual(udp_bridge.rejected_samples, 1)
        udp_loss = engine.step(udp_tick)
        self.assertEqual(udp_loss.gps_lost_sec, 0.5)

        malformed_tick = NavTickInput(
            dt_sec=0.5,
            sim_time_sec=1.5,
            gps_samples=(
                GpsSample(
                    source="UDP",
                    seq=3,
                    timestamp_sec=1.5,
                    lat=47.0,
                    lon=8.0,
                    valid=False,
                ),
            ),
        )
        malformed_loss = engine.step(malformed_tick)
        self.assertEqual(engine.rejected_samples_total, 1)
        self.assertEqual(malformed_loss.gps_status, NavGpsStatus.IMU)
        self.assertEqual(malformed_loss.gps_lost_sec, 1.0)
        self.assertGreater(malformed_loss.distance_km, udp_loss.distance_km)

        recovered = NavTickInput(
            dt_sec=0.5,
            sim_time_sec=2.0,
            gps_samples=(
                GpsSample(
                    source="UDP",
                    seq=4,
                    timestamp_sec=2.0,
                    lat=47.0001,
                    lon=8.0,
                ),
            ),
        )
        self.assertEqual(engine.step(recovered).gps_lost_sec, 0.0)


class BL27GpsLossAndRecordingTests(unittest.TestCase):
    def test_gps_loss_boundaries_continue_navigation_and_recording(self):
        engine = nav_core.NavigationEngine(
            last_known_pos=(47.0, 8.0),
            heading_alpha=0.5,
        )
        with tempfile.TemporaryDirectory() as temp_dir:
            recorder = GpxRecorder(temp_dir)
            output_path = recorder.start_new()
            self.assertIsNotNone(output_path)

            gps_solution = engine.step(
                NavTickInput(
                    dt_sec=1.0,
                    sim_time_sec=1.0,
                    gps_samples=(
                        GpsSample(
                            source="GPX",
                            seq=1,
                            timestamp_sec=1.0,
                            lat=47.0,
                            lon=8.0,
                            alt_m=125.0,
                            speed_mps=5.0,
                            bearing_deg=90.0,
                        ),
                    ),
                )
            )
            self.assertEqual(gps_solution.gps_status, NavGpsStatus.GPS)
            self.assertEqual(gps_solution.gps_lost_sec, 0.0)
            recorder.record_point(solution_point(gps_solution))
            self.assertEqual(recorder.points_written, 1)

            imu_solution = engine.step(
                NavTickInput(dt_sec=299.9, sim_time_sec=300.9)
            )
            self.assertEqual(imu_solution.gps_status, NavGpsStatus.IMU)
            self.assertAlmostEqual(imu_solution.gps_lost_sec, 299.9)
            recorder.record_point(solution_point(imu_solution))
            self.assertEqual(recorder.points_written, 2)

            boundary_solution = engine.step(
                NavTickInput(dt_sec=0.1, sim_time_sec=301.0)
            )
            self.assertEqual(boundary_solution.gps_status, NavGpsStatus.IMU)
            self.assertEqual(boundary_solution.gps_lost_sec, 300.0)
            recorder.record_point(solution_point(boundary_solution))
            self.assertEqual(recorder.points_written, 3)

            fail_solution = engine.step(
                NavTickInput(dt_sec=0.1, sim_time_sec=301.1)
            )
            self.assertEqual(fail_solution.gps_status, NavGpsStatus.NAV_FAIL)
            self.assertAlmostEqual(fail_solution.gps_lost_sec, 300.1)
            recorder.record_point(solution_point(fail_solution))
            self.assertEqual(recorder.points_written, 4)
            self.assertTrue(recorder.active)

            paused_solution = engine.step(
                NavTickInput(dt_sec=0.1, sim_time_sec=301.2)
            )
            self.assertEqual(paused_solution.gps_status, NavGpsStatus.NAV_FAIL)
            recorder.set_paused(True)
            recorder.record_point(solution_point(paused_solution))
            self.assertEqual(recorder.points_written, 4)
            recorder.set_paused(False)

            continued_solution = engine.step(
                NavTickInput(dt_sec=1.0, sim_time_sec=302.2)
            )
            self.assertEqual(continued_solution.gps_status, NavGpsStatus.NAV_FAIL)
            self.assertGreater(continued_solution.distance_km, fail_solution.distance_km)
            recorder.record_point(solution_point(continued_solution))
            self.assertEqual(recorder.points_written, 5)
            self.assertTrue(recorder.active)

            recorder.close()
            self.assertFalse(recorder.active)
            recorder.record_point(solution_point(continued_solution))
            self.assertEqual(recorder.points_written, 5)

            xml_root = ET.parse(output_path).getroot()
            track_points = xml_root.findall(
                ".//{http://www.topografix.com/GPX/1/1}trkpt"
            )
            self.assertEqual(len(track_points), 5)
            for track_point in track_points:
                self.assertTrue(math.isfinite(float(track_point.attrib["lat"])))
                self.assertTrue(math.isfinite(float(track_point.attrib["lon"])))


if __name__ == "__main__":
    unittest.main()
