import unittest

from amoled_Pysim.comm_and_io import (
    DeterministicCommandQueue,
    SimMessage,
    UdpGpsBridge,
)
from amoled_Pysim.esp32_budget_sim import Esp32BudgetSimulator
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
            message.payload,
            {"point": point, "seq": 4, "age_sec": 0.25},
        )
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


if __name__ == "__main__":
    unittest.main()
