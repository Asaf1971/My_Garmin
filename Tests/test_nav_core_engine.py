"""Unit tests for deterministic navigation engine contracts."""

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path


_PROJECT_ROOT = Path(__file__).resolve().parents[1]
if str(_PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(_PROJECT_ROOT))

from amoled_Pysim import comm_and_io as comm, nav_core
from amoled_Pysim.comm_and_io import (
    GpsSample,
    MapOrientation,
    NavGpsStatus,
    NavTickInput,
)
from amoled_Pysim.state_machine import (
    NavSubState,
    NavigationStateMachine,
    SystemState,
)


def gps_sample(
    *,
    seq=1,
    timestamp_sec=1.0,
    lat=47.0,
    lon=8.0,
    alt_m=100.0,
    speed_mps=5.0,
    bearing_deg=90.0,
    valid=True,
    source="GPX",
):
    return GpsSample(
        source=source,
        seq=seq,
        timestamp_sec=timestamp_sec,
        lat=lat,
        lon=lon,
        alt_m=alt_m,
        speed_mps=speed_mps,
        bearing_deg=bearing_deg,
        valid=valid,
    )


def tick(dt_sec, sim_time_sec, gps_samples=(), zoom_level=14):
    return NavTickInput(
        dt_sec=dt_sec,
        sim_time_sec=sim_time_sec,
        gps_samples=tuple(gps_samples),
        zoom_level=zoom_level,
    )


class NavigationEngineMapOrientationTests(unittest.TestCase):
    def test_map_orientation_toggles_cleanly_and_handles_toggle_event(self):
        engine = nav_core.NavigationEngine(last_known_pos=(47.0, 8.0))
        self.assertEqual(engine.map_orientation, MapOrientation.HEAD_UP)

        self.assertEqual(
            engine.toggle_map_orientation(),
            MapOrientation.NORTH_UP,
        )
        self.assertEqual(engine.map_orientation, MapOrientation.NORTH_UP)

        self.assertTrue(engine.handle_ui_event("TOGGLE_MAP_ORIENTATION"))
        self.assertEqual(engine.map_orientation, MapOrientation.HEAD_UP)

        engine.handle_ui_event("GPS_FIX")
        self.assertEqual(engine.map_orientation, MapOrientation.HEAD_UP)

    def test_circular_heading_smoothing_wraps_at_zero_and_three_sixty(self):
        forward = nav_core.smooth_angle_deg(359.0, 1.0, alpha=0.5)
        reverse = nav_core.smooth_angle_deg(1.0, 359.0, alpha=0.5)
        self.assertAlmostEqual(forward, 0.0)
        self.assertAlmostEqual(reverse, 0.0)

        self.assertAlmostEqual(
            nav_core.damp_heading_deg(359.0, 359.5),
            359.0,
        )

    def test_head_up_heading_damping_rejects_small_jitter(self):
        engine = nav_core.NavigationEngine(
            last_known_pos=(47.0, 8.0),
            heading_alpha=0.5,
        )
        engine.set_last_known_pos(47.0, 8.0)
        engine._heading_deg = 90.0

        jitter = engine.step(tick(1.0, 2.0, (gps_sample(seq=2, bearing_deg=90.5),)))
        self.assertAlmostEqual(jitter.heading_deg, 90.0)

    def test_heading_holds_without_moving_valid_bearing(self):
        for orientation in (MapOrientation.HEAD_UP, MapOrientation.NORTH_UP):
            with self.subTest(orientation=orientation):
                engine = nav_core.NavigationEngine(last_known_pos=(47.0, 8.0), heading_alpha=0.5)

                def step(sample):
                    return engine.step(NavTickInput(
                        dt_sec=1.0, sim_time_sec=float(sample.seq),
                        gps_samples=(sample,), map_orientation=orientation,
                    )).heading_deg

                first = step(gps_sample(seq=1, bearing_deg=180, speed_mps=1))
                self.assertNotEqual(first, 0)
                for seq, speed, valid in ((2, 0, True), (3, 2.99 / 3.6, True),
                                           (4, 5, False)):
                    sample = GpsSample("UDP", seq, float(seq), 47, 8,
                                       speed_mps=speed, bearing_deg=0, bearing_valid=valid)
                    self.assertAlmostEqual(step(sample), first)
                next_heading = step(gps_sample(seq=5, bearing_deg=180, speed_mps=3 / 3.6))
                self.assertNotEqual(next_heading, first)


class NavigationEngineGpsLossTests(unittest.TestCase):
    def test_valid_fixes_reset_loss_and_dropout_transitions_keep_navigation_active(self):
        origin = (47.0, 8.0)
        engine = nav_core.NavigationEngine(
            last_known_pos=origin,
            heading_alpha=0.5,
        )
        engine.set_last_known_pos(*origin, alt_m=100.0)

        no_fix = engine.step(tick(1.0, 1.0))
        self.assertEqual(no_fix.gps_status, NavGpsStatus.IMU)
        self.assertEqual(no_fix.gps_lost_sec, 1.0)

        lat1, lon1 = nav_core.meters_to_latlon(*origin, 100.0, 0.0)
        first_fix = gps_sample(
            seq=1,
            timestamp_sec=2.0,
            lat=lat1,
            lon=lon1,
            alt_m=110.0,
        )
        gps_solution = engine.step(tick(1.0, 2.0, (first_fix,)))
        self.assertEqual(gps_solution.gps_status, NavGpsStatus.GPS)
        self.assertEqual(gps_solution.gps_lost_sec, 0.0)
        self.assertGreater(gps_solution.distance_km, 0.0)
        self.assertEqual(gps_solution.speed_kmh, 18.0)
        self.assertAlmostEqual(gps_solution.heading_deg, 45.0)
        self.assertEqual(gps_solution.elev_gain_m, 10.0)

        recording = NavigationStateMachine()
        self.assertTrue(recording.transition_to(SystemState.MAIN_MENU))
        self.assertTrue(recording.transition_to(SystemState.NAV_RECORDING))
        recording.toggle_record_or_pause(current_point_idx=1)
        recording.handle_event("GPS_FIX", {"point_idx": 2})
        distance_at_fix = gps_solution.distance_km

        invalid_fix = gps_sample(
            seq=2,
            timestamp_sec=3.0,
            lat=lat1,
            lon=lon1,
            alt_m=110.0,
            valid=False,
        )
        imu_solution = engine.step(tick(300.0, 302.0, (invalid_fix,)))
        self.assertEqual(imu_solution.gps_status, NavGpsStatus.IMU)
        self.assertEqual(imu_solution.gps_lost_sec, 300.0)
        self.assertGreater(imu_solution.distance_km, distance_at_fix)
        self.assertEqual(engine.rejected_samples_total, 1)

        fail_solution = engine.step(tick(0.1, 302.1))
        self.assertEqual(fail_solution.gps_status, NavGpsStatus.NAV_FAIL)
        self.assertAlmostEqual(fail_solution.gps_lost_sec, 300.1)
        self.assertGreater(fail_solution.distance_km, imu_solution.distance_km)
        self.assertIsInstance(fail_solution, nav_core.NavSolution)
        self.assertEqual(recording.nav_substate, NavSubState.RECORDING)
        self.assertEqual(recording.recorded_points, [1, 2])


class NavigationEngineStepTests(unittest.TestCase):
    def test_missing_speed_grace_and_elevation(self):
        engine = nav_core.NavigationEngine(extrapolate_without_gps=False)
        def sample(seq, speed=0, altitude=0, has_speed=True, has_altitude=True):
            return GpsSample("UDP", seq, seq, 47, 8, speed_mps=speed, alt_m=altitude,
                             speed_available=has_speed, altitude_available=has_altitude)
        def step(dt, sample_value=None, no_fix=False):
            return engine.step(NavTickInput(
                dt_sec=dt, sim_time_sec=1, gps_samples=() if sample_value is None else (sample_value,),
                gps_fix_lost=no_fix,
            ))

        first = step(1, sample(1, speed=5, has_altitude=False))
        self.assertIsNone(first.elevation_m)
        self.assertEqual(first.speed_kmh, 18)
        with_alt = step(.25, sample(2, altitude=100, has_speed=False))
        self.assertEqual((with_alt.speed_kmh, with_alt.elevation_m, with_alt.elev_gain_m), (18, 100, 0))
        missing = step(.25, sample(3, has_speed=False, has_altitude=False))
        self.assertEqual((missing.speed_kmh, missing.elevation_m), (18, 100))
        boundary = step(2.5, sample(4, altitude=105, has_speed=False))
        self.assertEqual((boundary.speed_kmh, boundary.elevation_m, boundary.elev_gain_m), (18, 105, 5))
        self.assertEqual(step(.01).speed_kmh, 0)
        step(1, sample(5, speed=5))
        self.assertEqual(step(.25, no_fix=True).speed_kmh, 0)
        self.assertEqual(step(.25, sample(6, has_speed=False)).speed_kmh, 0)
        step(1, sample(7, speed=5))
        self.assertEqual(step(1, sample(8, speed=0)).speed_kmh, 0)

    def test_invalid_ticks_preserve_the_last_valid_solution(self):
        engine = nav_core.NavigationEngine(last_known_pos=(47.0, 8.0))
        valid = engine.step(tick(1.0, 1.0, (gps_sample(),)))

        invalid_ticks = (
            tick(0.0, 2.0),
            tick(-1.0, 2.0),
            tick(math.nan, 2.0),
            tick(math.inf, 2.0),
            tick(1.0, math.nan),
            tick(1.0, math.inf),
            NavTickInput(
                dt_sec=1.0,
                sim_time_sec=2.0,
                pan_offset_px=(math.nan, 0.0),
            ),
            NavTickInput(
                dt_sec=1.0,
                sim_time_sec=2.0,
                pan_offset_px=(0.0, -math.inf),
            ),
        )
        for invalid_tick in invalid_ticks:
            with self.subTest(tick=invalid_tick):
                result = engine.step(invalid_tick)
                self.assertIs(result, valid)
                self.assertEqual(engine.last_solution, valid)
                self.assertEqual(engine.gps_lost_sec, 0.0)
                self.assertTrue(engine.last_error)

    def test_steps_are_repeatable_and_update_navigation_metrics_and_tile_cache(self):
        origin = (47.0, 8.0)
        first_lat, first_lon = nav_core.meters_to_latlon(*origin, 100.0, 0.0)
        second_lat, second_lon = nav_core.meters_to_latlon(first_lat, first_lon, 50.0, 0.0)
        samples = (
            gps_sample(
                seq=1,
                timestamp_sec=1.0,
                lat=first_lat,
                lon=first_lon,
                alt_m=110.0,
                speed_mps=5.0,
                bearing_deg=90.0,
            ),
            gps_sample(
                seq=2,
                timestamp_sec=2.0,
                lat=second_lat,
                lon=second_lon,
                alt_m=108.0,
                speed_mps=10.0,
                bearing_deg=90.0,
            ),
        )

        def run_sequence():
            engine = nav_core.NavigationEngine(
                last_known_pos=origin,
                heading_alpha=0.5,
            )
            engine.set_last_known_pos(*origin, alt_m=100.0)
            solutions = [
                engine.step(tick(1.0, 1.0, (samples[0],))),
                engine.step(tick(1.0, 2.0, (samples[1],))),
            ]
            return engine, solutions

        first_engine, first_run = run_sequence()
        second_engine, second_run = run_sequence()
        self.assertEqual(first_run, second_run)

        first_fix, second_fix = first_run
        self.assertGreater(first_fix.distance_km, 0.09)
        self.assertLess(first_fix.distance_km, 0.11)
        self.assertEqual(first_fix.speed_kmh, 18.0)
        self.assertAlmostEqual(first_fix.heading_deg, 45.0)
        self.assertEqual(first_fix.elev_gain_m, 10.0)
        self.assertGreater(second_fix.distance_km, first_fix.distance_km)
        self.assertEqual(second_fix.speed_kmh, 36.0)
        self.assertAlmostEqual(second_fix.heading_deg, 67.5)
        self.assertEqual(second_fix.elev_gain_m, 10.0)
        self.assertLessEqual(len(first_engine.tile_cache.tiles), 5)
        self.assertLessEqual(len(first_engine.last_solution.active_tiles), 5)
        self.assertLessEqual(first_engine.tile_cache.max_tiles, 5)


class NavigationEngineFallbackTests(unittest.TestCase):
    def test_default_position_uses_wide_zoom_before_any_valid_gps_fix(self):
        engine = nav_core.NavigationEngine()
        self.assertEqual(
            (engine.last_solution.lat, engine.last_solution.lon),
            (nav_core.DEFAULT_FALLBACK_LAT, nav_core.DEFAULT_FALLBACK_LON),
        )
        self.assertEqual(engine.default_zoom_level, nav_core.DEFAULT_WIDE_ZOOM_LEVEL)

        solution = engine.step(tick(1.0, 1.0, zoom_level=16))
        self.assertEqual(solution.gps_status, NavGpsStatus.IMU)
        self.assertTrue(solution.active_tiles)
        self.assertEqual(
            {nav_core.SIM_TO_OSM_ZOOM[tile[0]] for tile in solution.active_tiles},
            {nav_core.DEFAULT_WIDE_ZOOM_LEVEL},
        )
        self.assertLessEqual(len(engine.tile_cache.tiles), 5)

    def test_last_known_position_can_be_set_and_loaded_without_gps(self):
        engine = nav_core.NavigationEngine()
        set_solution = engine.set_last_known_pos(46.5, 7.5, alt_m=420.0)
        self.assertEqual((set_solution.lat, set_solution.lon), (46.5, 7.5))
        self.assertEqual(set_solution.gps_status, NavGpsStatus.IMU)
        self.assertEqual(set_solution.gps_lost_sec, 0.0)

        with tempfile.TemporaryDirectory() as temp_dir:
            position_path = Path(temp_dir) / "last_known.json"
            position_path.write_text(
                json.dumps({"lat": 45.25, "lon": 6.75, "alt_m": 300.0}),
                encoding="utf-8",
            )
            loaded_engine = nav_core.NavigationEngine()
            lat, lon, alt_m = comm.read_last_known_position(position_path)
            loaded_engine.set_last_known_pos(lat, lon, alt_m)
            self.assertEqual(
                (loaded_engine.last_solution.lat, loaded_engine.last_solution.lon),
                (45.25, 6.75),
            )
            self.assertEqual(loaded_engine.last_solution.gps_status, NavGpsStatus.IMU)

            invalid_path = Path(temp_dir) / "invalid.json"
            invalid_path.write_text('{"lat": 91, "lon": 0}', encoding="utf-8")
            before = loaded_engine.last_solution
            with self.assertRaises(ValueError):
                comm.read_last_known_position(invalid_path)
            self.assertIs(loaded_engine.last_solution, before)


if __name__ == "__main__":
    unittest.main()
