import unittest
import tempfile
import csv
import math
from pathlib import Path

from amoled_Pysim.comm_and_io import (
    DeterministicCommandQueue,
    GpxRecorder,
    GpxTrackLoader,
    SimMessage,
    UdpGpsBridge,
    load_track_points,
    read_charger_connected,
    voltage_to_battery_pct,
)
from amoled_Pysim.esp32_budget_sim import BatteryIoAdapter, Esp32BudgetSimulator
from amoled_Pysim.nav_core import RAMTileCache, meters_to_latlon, select_top5_tiles


class FakeUdpReceiver:
    def __init__(self, snapshot):
        self.snapshot = snapshot
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def get_snapshot(self):
        return self.snapshot


class ModuleSmokeTests(unittest.TestCase):
    def test_voltage_to_battery_pct_handles_bounds_and_linear_segments(self):
        self.assertEqual(voltage_to_battery_pct(1.0), 0.0)
        self.assertEqual(voltage_to_battery_pct(2.0), 0.0)
        self.assertEqual(voltage_to_battery_pct(4.8), 20.0)
        self.assertAlmostEqual(voltage_to_battery_pct(13.0), 54.166666666666664)
        self.assertEqual(voltage_to_battery_pct(24.0), 100.0)
        self.assertEqual(voltage_to_battery_pct(30.0), 100.0)

        self.assertEqual(
            voltage_to_battery_pct(
                11.0,
                v_min=10.0,
                v_twenty_pct=12.0,
                v_max=20.0,
            ),
            10.0,
        )

    def test_read_charger_connected_supports_direct_and_callable_sources(self):
        self.assertFalse(read_charger_connected())
        self.assertFalse(read_charger_connected(False))
        self.assertTrue(read_charger_connected(True))
        self.assertFalse(read_charger_connected(None))
        self.assertTrue(read_charger_connected(1))

        self.assertTrue(read_charger_connected(
            charger_state=False,
            source_fn=lambda: True,
        ))
        self.assertFalse(read_charger_connected(
            charger_state=True,
            source_fn=lambda: None,
        ))

    def test_battery_adapter_clamps_voltage_and_converts_brightness(self):
        self.assertEqual(BatteryIoAdapter._clamp_voltage(-1.0), 2.0)
        self.assertEqual(BatteryIoAdapter._clamp_voltage(30.0), 24.0)
        self.assertEqual(BatteryIoAdapter._pct_to_norm(-10), 0.0)
        self.assertEqual(BatteryIoAdapter._pct_to_norm(150), 1.0)
        self.assertEqual(BatteryIoAdapter._calc_tau_s(-1.0), 100.0)
        self.assertEqual(BatteryIoAdapter._calc_tau_s(0.5), 65.0)
        self.assertEqual(BatteryIoAdapter._calc_tau_s(2.0), 30.0)

        adapter = BatteryIoAdapter(initial_voltage_v=0.0, brightness_pct=-1)
        self.assertEqual(adapter.read_voltage(), 2.0)
        self.assertEqual(adapter.brightness_norm, 0.0)
        self.assertFalse(adapter.charger_connected)

    def test_battery_adapter_applies_external_charger_and_brightness_inputs(self):
        adapter = BatteryIoAdapter(initial_voltage_v=12.0)

        adapter.apply_external_inputs(
            charger_connected=True,
            brightness_pct=40,
            sim_time_s=4.5,
        )

        self.assertTrue(adapter.charger_connected)
        self.assertEqual(adapter.brightness_norm, 0.4)
        self.assertFalse(adapter.set_charger_connected(True))
        self.assertTrue(adapter.set_charger_connected(False))
        self.assertFalse(adapter.charger_connected)

    def test_battery_adapter_brightness_updates_reset_discharge_segment(self):
        adapter = BatteryIoAdapter(initial_voltage_v=20.0, brightness_pct=100)
        adapter._segment_elapsed_s = 5.0
        adapter.set_brightness_pct(100)
        self.assertEqual(adapter._segment_elapsed_s, 5.0)

        adapter.set_brightness_pct(0)
        self.assertEqual(adapter.brightness_norm, 0.0)
        self.assertEqual(adapter._segment_start_v, 20.0)
        self.assertEqual(adapter._segment_elapsed_s, 0.0)
        self.assertEqual(adapter._last_tau_s, 100.0)

        adapter.set_brightness_pct(200)
        self.assertEqual(adapter.brightness_norm, 1.0)
        self.assertEqual(adapter._calc_tau_s(adapter.brightness_norm), 30.0)

    def test_battery_adapter_step_handles_discharge_zero_time_and_charging(self):
        adapter = BatteryIoAdapter(initial_voltage_v=24.0, brightness_pct=100)
        unchanged = adapter.step_and_read(0.0)
        self.assertEqual(unchanged.voltage_v, 24.0)
        self.assertEqual(unchanged.tau_discharge_s, 30.0)
        self.assertEqual(adapter.step_and_read(-5.0).voltage_v, 24.0)

        discharged = adapter.step_and_read(60.0, brightness_pct=0)
        self.assertAlmostEqual(discharged.voltage_v, 24.0 * math.exp(-60.0 / 100.0))
        self.assertEqual(discharged.brightness_norm, 0.0)
        self.assertFalse(discharged.charger_connected)
        battery_pct = voltage_to_battery_pct(discharged.voltage_v)
        self.assertGreater(battery_pct, 0.0)
        self.assertLess(battery_pct, 100.0)

        charging = adapter.step_and_read(12.0, charger_connected=True)
        expected_voltage = discharged.voltage_v + (
            24.0 - discharged.voltage_v
        ) * (1.0 - math.exp(-12.0 / (24.0 / discharged.voltage_v)))
        self.assertAlmostEqual(charging.voltage_v, expected_voltage)
        self.assertTrue(charging.charger_connected)
        self.assertEqual(charging.voltage_v, adapter.read_voltage())

    def test_battery_adapter_step_resets_external_charger_change_and_avoids_zero_division(self):
        adapter = BatteryIoAdapter(initial_voltage_v=2.0, tau_charge=0.0)
        adapter.charger_connected = True
        adapter._segment_elapsed_s = 10.0

        reading = adapter.step_and_read(1.0)

        self.assertEqual(adapter._segment_start_v, 2.0)
        self.assertAlmostEqual(adapter._segment_elapsed_s, 1.0)
        self.assertEqual(reading.voltage_v, 24.0)
        self.assertTrue(math.isfinite(reading.voltage_v))
        self.assertTrue(reading.charger_connected)

        adapter._reset_segment()
        self.assertEqual(adapter._segment_start_v, adapter.voltage_v)
        self.assertEqual(adapter._segment_elapsed_s, 0.0)
        self.assertEqual(adapter._last_tau_s, adapter._calc_tau_s(adapter.brightness_norm))

    def test_select_top5_tiles_includes_center_and_prefers_heading(self):
        lat, lon = meters_to_latlon(0.0, 0.0, 500.0, 500.0)

        _, _, eastbound = select_top5_tiles(
            lat, lon, 90.0, 3, 0.0, 0.0, 1000.0
        )
        _, _, westbound = select_top5_tiles(
            lat, lon, 270.0, 3, 0.0, 0.0, 1000.0
        )

        center = (3, 0, 0)
        self.assertEqual(len(eastbound), 5)
        self.assertEqual(eastbound[0], center)
        self.assertEqual(len(set(eastbound)), 5)
        self.assertEqual(eastbound[1], (3, 1, 0))
        self.assertEqual(westbound[1], (3, -1, 0))

    def test_ram_tile_cache_loads_reuses_and_evicts_tiles(self):
        loaded = []

        def loader(zoom, x, y):
            key = (zoom, x, y)
            loaded.append(key)
            return {"key": key}

        cache = RAMTileCache(loader, max_tiles=2)
        first = (1, 0, 0)
        second = (1, 1, 0)
        third = (1, 2, 0)

        self.assertEqual(cache.update_tiles([first, second]), [
            "LOAD Z1[0,0]",
            "LOAD Z1[1,0]",
        ])
        self.assertEqual(cache.update_tiles([first, second]), [])
        self.assertEqual(cache.update_tiles([second, third]), [
            "EVICT Z1[0,0]",
            "LOAD Z1[2,0]",
        ])
        self.assertEqual(list(cache.tiles), [second, third])
        self.assertEqual(loaded, [first, second, third])
        self.assertEqual(cache.total_loads, 3)
        self.assertEqual(cache.total_evicts, 1)

    def test_command_queue_preserves_order_and_counts_drops(self):
        queue = DeterministicCommandQueue(max_queue_len=1)
        message = SimMessage("GPS_FIX", {"seq": 7}, sim_time_s=2.5)

        self.assertTrue(queue.push(message))
        self.assertFalse(queue.push(SimMessage("GPS_FIX")))
        self.assertEqual(len(queue), 1)
        self.assertEqual(queue.dropped_count, 1)
        self.assertEqual(queue.pop_all(), [message])
        self.assertEqual(queue.pop_all(), [])

    def test_command_queue_accepts_modular_sim_string_api(self):
        queue = DeterministicCommandQueue()

        self.assertTrue(queue.push("RECENTER", {}, timestamp_sec=3.25))

        [message] = queue.pop_all()
        self.assertEqual(message.msg_type, "RECENTER")
        self.assertEqual(message.payload, {})
        self.assertEqual(message.sim_time_s, 3.25)

    def test_gpx_track_loader_and_function_load_track_shape(self):
        gpx_xml = """<?xml version="1.0" encoding="UTF-8"?>
<gpx version="1.1" creator="test">
  <trk><trkseg>
    <trkpt lat="32.7023000" lon="34.9826000"><ele>133.5</ele><time>2026-11-28T05:03:06Z</time></trkpt>
    <trkpt lat="32.7025000" lon="34.9825833"><ele>149.8</ele><time>2026-11-28T05:03:08Z</time></trkpt>
  </trkseg></trk>
</gpx>
"""
        with tempfile.TemporaryDirectory() as temp_dir:
            gpx_path = Path(temp_dir) / "track.gpx"
            gpx_path.write_text(gpx_xml, encoding="utf-8")

            loader = GpxTrackLoader(gpx_path)
            points = loader.load()

            self.assertEqual(points, load_track_points(gpx_path))
            self.assertIs(loader.points, points)
            self.assertEqual(len(points), 2)
            self.assertEqual(points[0]["lat"], 32.7023)
            self.assertEqual(points[0]["lon"], 34.9826)
            self.assertEqual(points[0]["ele"], 133.5)
            self.assertGreaterEqual(points[1]["speed_mps"], 0.0)
            self.assertGreaterEqual(points[1]["bearing_deg"], 0.0)
            self.assertLess(points[1]["bearing_deg"], 360.0)

    def test_gpx_track_loader_rejects_empty_track(self):
        gpx_xml = """<?xml version="1.0"?>
<gpx version="1.1"><trk><trkseg /></trk></gpx>
"""
        with tempfile.TemporaryDirectory() as temp_dir:
            gpx_path = Path(temp_dir) / "empty.gpx"
            gpx_path.write_text(gpx_xml, encoding="utf-8")

            with self.assertRaises(ValueError):
                load_track_points(gpx_path)

    def test_gpx_recorder_starts_records_pauses_and_closes(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            recorder = GpxRecorder(temp_dir)
            path = recorder.start_new()

            self.assertTrue(recorder.active)
            recorder.record_point({
                "lat": 32.7023,
                "lon": 34.9826,
                "ele": 133.5,
                "time": "2026-12-20T12:34:56Z",
            })
            self.assertEqual(recorder.points_written, 1)
            recorder.set_paused(True)
            recorder.record_point({
                "lat": 32.7025,
                "lon": 34.98258,
            })
            self.assertEqual(recorder.points_written, 1)

            recorder.close()
            self.assertFalse(recorder.active)
            self.assertTrue(path.exists())
            self.assertIn("<trkpt", path.read_text(encoding="utf-8"))

    def test_udp_gps_bridge_forwards_each_new_sequence_once(self):
        point = {"lat": 31.0, "lon": 35.0}
        receiver = FakeUdpReceiver({
            "point": point,
            "seq": 4,
            "age_sec": 0.25,
        })
        queue = DeterministicCommandQueue()
        bridge = UdpGpsBridge(receiver, queue)

        bridge.start()
        first_snapshot = bridge.poll(sim_time_s=12.0)
        second_snapshot = bridge.poll(sim_time_s=13.0)
        bridge.stop()

        self.assertTrue(receiver.started)
        self.assertTrue(receiver.stopped)
        self.assertEqual(first_snapshot["seq"], 4)
        self.assertEqual(second_snapshot["seq"], 4)
        self.assertEqual(bridge.packets_forwarded, 1)
        [message] = queue.pop_all()
        self.assertEqual(message.msg_type, "GPS_FIX")
        self.assertEqual(
            {
                key: value
                for key, value in message.payload.items()
                if key != "gps_sample"
            },
            {"point": point, "seq": 4, "age_sec": 0.25},
        )
        self.assertIs(message.payload["gps_sample"], bridge.last_sample)
        self.assertEqual(message.sim_time_s, 12.0)

    def test_budget_simulator_reports_overruns_and_limits(self):
        simulator = Esp32BudgetSimulator(
            tick_budget_ms=10.0,
            compute_scale=2.0,
            io_scale=3.0,
            max_recorded_points=5,
        )

        report = simulator.evaluate_tick(
            compute_ms=4.0,
            io_ms=1.0,
            cache_len=3,
            max_cache_tiles=2,
            recorded_points_len=6,
            queue_len=4,
            max_queue_len=3,
        )

        self.assertEqual(report.estimated_esp32_ms, 11.0)
        self.assertTrue(report.over_budget)
        self.assertEqual(simulator.over_budget_ticks, 1)
        self.assertIs(simulator.last_report, report)
        self.assertEqual(
            [warning.split(":", 1)[0] for warning in report.warnings],
            ["TICK_OVERRUN", "CACHE_LIMIT", "GPX_BUFFER", "QUEUE_LIMIT"],
        )

    def test_run_substep_returns_function_result_and_elapsed_time(self):
        simulator = Esp32BudgetSimulator()

        result, elapsed_ms = simulator.run_substep(
            lambda value, suffix="": value + suffix,
            "smoke",
            suffix=" test",
        )

        self.assertEqual(result, "smoke test")
        self.assertGreaterEqual(elapsed_ms, 0.0)

    def test_budget_substep_estimates_separate_io_and_compute_scales(self):
        simulator = Esp32BudgetSimulator(
            tick_budget_ms=33.0,
            compute_scale=8.0,
            io_scale=12.0,
        )

        estimate = simulator.estimate_substep_esp32_ms({
            "udp_poll": 0.5,
            "nav_calc": 1.0,
            "cache_update": 0.25,
            "gpx_sync": 1.0,
            "render": 0.5,
            "unknown": 100.0,
        })

        self.assertEqual(estimate["udp_poll"], 6.0)
        self.assertEqual(estimate["nav_calc"], 8.0)
        self.assertEqual(estimate["cache_update"], 3.0)
        self.assertEqual(estimate["gpx_sync"], 12.0)
        self.assertEqual(estimate["render"], 4.0)
        self.assertNotIn("unknown", estimate)
        self.assertEqual(
            simulator.estimate_substep_esp32_ms({
                "udp_poll": -2.0,
                "nav_calc": -1.0,
            })["udp_poll"],
            0.0,
        )

    def test_budget_substep_evaluation_and_summary_aggregate_metrics(self):
        simulator = Esp32BudgetSimulator(
            tick_budget_ms=20.0,
            compute_scale=8.0,
            io_scale=12.0,
            max_recorded_points=10,
        )

        first = simulator.evaluate_tick(
            compute_ms=1.0,
            io_ms=1.0,
            cache_len=1,
            max_cache_tiles=2,
            recorded_points_len=3,
            queue_len=1,
            max_queue_len=2,
            substep_measured_ms={
                "udp_poll": 0.5,
                "nav_calc": 1.0,
                "render": 0.5,
            },
            cache_hits=2,
            cache_misses=1,
            tiles_loaded=2,
            tiles_evicted=1,
        )
        second = simulator.evaluate_tick(
            compute_ms=2.0,
            io_ms=2.0,
            cache_len=4,
            max_cache_tiles=3,
            recorded_points_len=12,
            queue_len=5,
            max_queue_len=4,
            substep_measured_ms={
                "udp_poll": 1.0,
                "nav_calc": 2.0,
                "render": 1.0,
            },
            cache_hits=0,
            cache_misses=2,
            tiles_loaded=3,
            tiles_evicted=2,
        )

        self.assertEqual(first.estimated_esp32_ms, 18.0)
        self.assertFalse(first.over_budget)
        self.assertEqual(second.estimated_esp32_ms, 36.0)
        self.assertTrue(second.over_budget)
        self.assertEqual(
            first.substep_esp32_ms,
            {
                "udp_poll": 6.0,
                "nav_calc": 8.0,
                "cache_update": 0.0,
                "gpx_sync": 0.0,
                "render": 4.0,
            },
        )

        summary = simulator.build_summary()
        self.assertEqual(summary.total_ticks, 2)
        self.assertEqual(summary.over_budget_ticks, 1)
        self.assertEqual(summary.over_budget_pct, 50.0)
        self.assertEqual(summary.avg_esp32_ms, 27.0)
        self.assertEqual(summary.max_esp32_ms, 36.0)
        self.assertEqual(summary.total_cache_hits, 2)
        self.assertEqual(summary.total_cache_misses, 3)
        self.assertAlmostEqual(summary.cache_hit_rate_pct, 40.0)
        self.assertEqual(summary.total_tiles_loaded, 5)
        self.assertEqual(summary.total_tiles_evicted, 3)
        self.assertEqual(summary.total_warnings, 4)
        self.assertIn("ticks=2", summary.format_text())
        self.assertIn("Avg Substeps (ESP32 est)", summary.format_text())

    def test_empty_budget_summary_and_csv_row_output(self):
        empty = Esp32BudgetSimulator()
        summary = empty.build_summary()
        self.assertEqual(summary.total_ticks, 0)
        self.assertEqual(summary.avg_esp32_ms, 0.0)
        self.assertEqual(summary.cache_hit_rate_pct, 0.0)
        empty.close()

        with tempfile.TemporaryDirectory() as temp_dir:
            csv_path = Path(temp_dir) / "budget.csv"
            with Esp32BudgetSimulator(
                tick_budget_ms=25.0,
                compute_scale=2.0,
                io_scale=3.0,
                csv_log_path=csv_path,
                flush_every=1,
            ) as simulator:
                report = simulator.evaluate_tick(
                    compute_ms=4.0,
                    io_ms=1.0,
                    cache_len=1,
                    max_cache_tiles=2,
                    recorded_points_len=2,
                    queue_len=1,
                    max_queue_len=2,
                    substep_measured_ms={
                        "udp_poll": 1.0,
                        "nav_calc": 2.0,
                        "render": 1.0,
                    },
                    tick=7,
                    elapsed_sim_s=6.25,
                    state="NAV_RECORDING",
                    sub_state="RECORDING",
                    cache_hits=3,
                    cache_misses=1,
                    tiles_loaded=2,
                    tiles_evicted=0,
                )

            with csv_path.open("r", newline="", encoding="utf-8") as csv_file:
                rows = list(csv.DictReader(csv_file))

            self.assertEqual(len(rows), 1)
            row = rows[0]
            self.assertEqual(row["tick"], "7")
            self.assertEqual(row["elapsed_sim_s"], "6.250")
            self.assertEqual(row["state"], "NAV_RECORDING")
            self.assertEqual(row["sub_state"], "RECORDING")
            self.assertEqual(row["udp_poll_ms"], "3.000")
            self.assertEqual(row["nav_calc_ms"], "4.000")
            self.assertEqual(row["render_ms"], "2.000")
            self.assertEqual(row["estimated_esp32_ms"], "9.000")
            self.assertEqual(row["slack_ms"], "16.000")
            self.assertEqual(row["over_budget"], "0")
            self.assertEqual(row["cache_hits"], "3")
            self.assertEqual(row["cache_misses"], "1")
            self.assertFalse(report.over_budget)

if __name__ == "__main__":
    unittest.main()
