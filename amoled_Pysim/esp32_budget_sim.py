from dataclasses import dataclass, field
import time


@dataclass
class TickBudgetReport:
    measured_compute_ms: float
    measured_io_ms: float
    estimated_esp32_ms: float
    budget_ms: float
    over_budget: bool
    warnings: list[str] = field(default_factory=list)


class Esp32BudgetSimulator:
    def __init__(
        self,
        tick_budget_ms: float = 33.0,
        compute_scale: float = 8.0,
        io_scale: float = 12.0,
        max_recorded_points: int = 10000,
    ):
        self.tick_budget_ms = tick_budget_ms
        self.compute_scale = compute_scale
        self.io_scale = io_scale
        self.max_recorded_points = max_recorded_points
        self.over_budget_ticks = 0
        self.last_report: TickBudgetReport | None = None

    def run_substep(self, fn, *args, **kwargs):
        t0 = time.perf_counter()
        result = fn(*args, **kwargs)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return result, elapsed_ms

    def evaluate_tick(
        self,
        compute_ms: float,
        io_ms: float,
        cache_len: int,
        max_cache_tiles: int,
        recorded_points_len: int,
        queue_len: int,
        max_queue_len: int,
    ) -> TickBudgetReport:
        est_ms = (compute_ms * self.compute_scale) + (io_ms * self.io_scale)
        warnings: list[str] = []

        if est_ms > self.tick_budget_ms:
            self.over_budget_ticks += 1
            warnings.append(f"TICK_OVERRUN: est={est_ms:.2f}ms > budget={self.tick_budget_ms:.2f}ms")
        if cache_len > max_cache_tiles:
            warnings.append(f"CACHE_LIMIT: count={cache_len} > max={max_cache_tiles}")
        if recorded_points_len > self.max_recorded_points:
            warnings.append(f"GPX_BUFFER: pts={recorded_points_len} > max={self.max_recorded_points}")
        if queue_len > max_queue_len:
            warnings.append(f"QUEUE_LIMIT: q={queue_len} > max={max_queue_len}")

        report = TickBudgetReport(
            measured_compute_ms=compute_ms,
            measured_io_ms=io_ms,
            estimated_esp32_ms=est_ms,
            budget_ms=self.tick_budget_ms,
            over_budget=est_ms > self.tick_budget_ms,
            warnings=warnings,
        )
        self.last_report = report
        return report
