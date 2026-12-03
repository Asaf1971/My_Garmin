from dataclasses import dataclass, field
import csv
from pathlib import Path
import time
import math
from typing import TextIO
try:
    from .comm_and_io import SimMessage, DeterministicCommandQueue
except ImportError:
    from comm_and_io import SimMessage, DeterministicCommandQueue

@dataclass
class BatteryReading:
    voltage_v: float
    #battery_pct: float
    charger_connected: bool
    brightness_norm: float
    tau_discharge_s: float


class BatteryIoAdapter:
    """
    קריאת מתח סוללה מדומה (2.0V..24.0V -> 0..100%) וקריאת מצב מטען מחובר (ON/OFF)
    ב-comm_and_io.py. לוגיקת הכניסה והיציאה מ-LOW_POWER יושבת ב-NavigationStateMachine.
    """

    V_MIN: float = 2.0
    V_MAX: float = 24.0
    TAU_MAX_BRIGHT_S: float = 30  # בהירות מקסימלית (1.0)
    TAU_MIN_BRIGHT_S: float = 100.0  # בהירות מינימלית (0.0)

    def __init__(
        self,
        initial_voltage_v: float = 24.0,
        brightness_pct: int = 100,
        charger_connected: bool = False,
        tau_charge: float = 1.0,
        command_queue: DeterministicCommandQueue | None = None,
    ) -> None:
        self.tau_charge = float(tau_charge)
        self.command_queue = command_queue
        self.charger_connected = bool(charger_connected)
        self.brightness_norm = self._pct_to_norm(brightness_pct)

        self.voltage_v = self._clamp_voltage(initial_voltage_v)
        self._segment_start_v = self.voltage_v
        self._segment_elapsed_s = 0.0
        self._last_tau_s = self._calc_tau_s(self.brightness_norm)
        self._last_charger_state = self.charger_connected

    @classmethod
    def _clamp_voltage(cls, v: float) -> float:
        return max(cls.V_MIN, min(cls.V_MAX, float(v)))

    @classmethod
    def _pct_to_norm(cls, brightness_pct: float) -> float:
        return max(0.0, min(1.0, float(brightness_pct) / 100.0))

    @classmethod
    def _calc_tau_s(cls, brightness_norm: float) -> float:
        b = max(0.0, min(1.0, float(brightness_norm)))
        return cls.TAU_MIN_BRIGHT_S + b * (cls.TAU_MAX_BRIGHT_S - cls.TAU_MIN_BRIGHT_S)

    def _reset_segment(self) -> None:
        self._segment_start_v = self.voltage_v
        self._segment_elapsed_s = 0.0
        self._last_tau_s = self._calc_tau_s(self.brightness_norm)

    def set_charger_connected(self, connected: bool) -> bool:
        """מעדכן את מצב המטען במודל המתח ומאפס מקטע חישוב בעת שינוי."""
        new_state = bool(connected)
        changed = new_state != self.charger_connected
        if changed:
            self.charger_connected = new_state
            self._last_charger_state = new_state
            self._reset_segment()
        return changed

    def read_voltage(self) -> float:
        """קריאת מתח הסוללה הנוכחי בוולטים (מוגבל ל-[V_MIN, V_MAX])."""
        return self.voltage_v

    def set_brightness_pct(self, brightness_pct: int) -> None:
        """מעדכן את רמת הבהירות שמשפיעה על tau בפריקה."""
        norm = self._pct_to_norm(brightness_pct)
        if abs(norm - self.brightness_norm) > 1e-9:
            self.brightness_norm = norm
            self._reset_segment()

    def apply_external_inputs(
        self,
        charger_connected: bool | None = None,
        brightness_pct: int | None = None,
        sim_time_s: float = 0.0,
    ) -> None:
        if brightness_pct is not None:
            self.set_brightness_pct(brightness_pct)
        if charger_connected is not None:
            self.set_charger_connected(bool(charger_connected))

    def step_and_read(
        self,
        dt_s: float,
        brightness_pct: int | None = None,
        charger_connected: bool | None = None,
        sim_time_s: float = 0.0,
    ) -> BatteryReading:
        """מקדם את המתח ב-dt_s שניות לפי מצב מטען ובהירות ומחזיר BatteryReading."""
        self.apply_external_inputs(
            charger_connected=charger_connected,
            brightness_pct=brightness_pct,
            sim_time_s=sim_time_s,
        )

        if self.charger_connected != self._last_charger_state:
            self._last_charger_state = self.charger_connected
            self._reset_segment()

        dt = max(0.0, float(dt_s))
        if dt > 0.0:
            self._segment_elapsed_s += dt
            a0 = self._clamp_voltage(self._segment_start_v)
            if self.charger_connected:
                a100 = self.V_MAX
                denom_a0 = max(self.V_MIN, a0)
                tau_charge_eff = max(1e-6, (a100 / denom_a0) * self.tau_charge)
                v_next = a0 + (a100 - a0) * (
                    1.0 - math.exp(-self._segment_elapsed_s / tau_charge_eff)
                )
            else:
                tau_s = self._calc_tau_s(self.brightness_norm)
                if abs(tau_s - self._last_tau_s) > 1e-9:
                    self._segment_start_v = self.voltage_v
                    self._segment_elapsed_s = dt
                    self._last_tau_s = tau_s
                    a0 = self._clamp_voltage(self._segment_start_v)
                v_next = a0 * math.exp(-self._segment_elapsed_s / tau_s)

            self.voltage_v = self._clamp_voltage(v_next)

        return BatteryReading(
            voltage_v=self.voltage_v,
            #battery_pct=0.0,
            charger_connected=self.charger_connected,
            brightness_norm=self.brightness_norm,
            tau_discharge_s=self._calc_tau_s(self.brightness_norm),
        )




SUBSTEP_KEYS: tuple[str, ...] = (
    "udp_poll",
    "nav_calc",
    "cache_update",
    "gpx_sync",
    "render",
)

IO_SUBSTEPS: set[str] = {"udp_poll", "cache_update", "gpx_sync"}

CSV_COLUMNS: list[str] = [
    "tick",
    "elapsed_sim_s",
    "state",
    "sub_state",
    "udp_poll_ms",
    "nav_calc_ms",
    "cache_update_ms",
    "gpx_sync_ms",
    "render_ms",
    "measured_compute_ms",
    "measured_io_ms",
    "estimated_esp32_ms",
    "budget_ms",
    "slack_ms",
    "over_budget",
    "cache_len",
    "max_cache_tiles",
    "cache_hits",
    "cache_misses",
    "tiles_loaded",
    "tiles_evicted",
    "recorded_points_len",
    "queue_len",
    "warnings",
]


@dataclass
class TickBudgetReport:
    measured_compute_ms: float
    measured_io_ms: float
    estimated_esp32_ms: float
    budget_ms: float
    over_budget: bool
    substep_esp32_ms: dict[str, float] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)


@dataclass
class BudgetRunSummary:
    total_ticks: int
    over_budget_ticks: int
    over_budget_pct: float
    avg_esp32_ms: float
    max_esp32_ms: float
    total_cache_hits: int
    total_cache_misses: int
    cache_hit_rate_pct: float
    total_tiles_loaded: int
    total_tiles_evicted: int
    total_warnings: int
    avg_substep_esp32_ms: dict[str, float] = field(default_factory=dict)

    def format_text(self) -> str:
        substep_parts = ", ".join(
            f"{k}={self.avg_substep_esp32_ms.get(k, 0.0):.2f}ms"
            for k in SUBSTEP_KEYS
        )
        return (
            f"Budget Summary | ticks={self.total_ticks} | "
            f"over_budget={self.over_budget_ticks} ({self.over_budget_pct:.1f}%) | "
            f"avg={self.avg_esp32_ms:.2f}ms | max={self.max_esp32_ms:.2f}ms | "
            f"cache_hit={self.cache_hit_rate_pct:.1f}% "
            f"({self.total_cache_hits}/{self.total_cache_hits + self.total_cache_misses}) | "
            f"load/evict={self.total_tiles_loaded}/{self.total_tiles_evicted} | "
            f"warnings={self.total_warnings}\n"
            f"Avg Substeps (ESP32 est): {substep_parts}"
        )


class BudgetCsvLogger:
    def __init__(self, csv_path: str | Path, flush_every: int = 1):
        self.path = Path(csv_path)
        self.flush_every = max(1, flush_every)
        self._file: TextIO | None = None
        self._writer: csv.writer | None = None
        self._rows_written = 0

    def open(self) -> None:
        if self._file is not None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._file)
        self._writer.writerow(CSV_COLUMNS)
        self._file.flush()

    def write_tick(
        self,
        tick: int,
        elapsed_sim_s: float,
        state: str,
        sub_state: str,
        substep_esp32_ms: dict[str, float],
        report: TickBudgetReport,
        cache_len: int,
        max_cache_tiles: int,
        cache_hits: int,
        cache_misses: int,
        tiles_loaded: int,
        tiles_evicted: int,
        recorded_points_len: int,
        queue_len: int,
    ) -> None:
        if self._writer is None or self._file is None:
            self.open()

        slack_ms = report.budget_ms - report.estimated_esp32_ms
        row = [
            tick,
            f"{elapsed_sim_s:.3f}",
            state,
            sub_state,
            f"{substep_esp32_ms.get('udp_poll', 0.0):.3f}",
            f"{substep_esp32_ms.get('nav_calc', 0.0):.3f}",
            f"{substep_esp32_ms.get('cache_update', 0.0):.3f}",
            f"{substep_esp32_ms.get('gpx_sync', 0.0):.3f}",
            f"{substep_esp32_ms.get('render', 0.0):.3f}",
            f"{report.measured_compute_ms:.3f}",
            f"{report.measured_io_ms:.3f}",
            f"{report.estimated_esp32_ms:.3f}",
            f"{report.budget_ms:.3f}",
            f"{slack_ms:.3f}",
            int(report.over_budget),
            cache_len,
            max_cache_tiles,
            cache_hits,
            cache_misses,
            tiles_loaded,
            tiles_evicted,
            recorded_points_len,
            queue_len,
            " | ".join(report.warnings),
        ]
        self._writer.writerow(row)
        self._rows_written += 1
        if self._rows_written % self.flush_every == 0:
            self._file.flush()

    def close(self) -> None:
        if self._file is not None:
            self._file.flush()
            self._file.close()
            self._file = None
            self._writer = None

    def __enter__(self) -> "BudgetCsvLogger":
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()


class Esp32BudgetSimulator:
    def __init__(
        self,
        tick_budget_ms: float = 33.0,
        compute_scale: float = 8.0,
        io_scale: float = 12.0,
        max_recorded_points: int = 10000,
        csv_log_path: str | Path | None = None,
        flush_every: int = 1,
    ):
        self.tick_budget_ms = tick_budget_ms
        self.compute_scale = compute_scale
        self.io_scale = io_scale
        self.max_recorded_points = max_recorded_points
        self.over_budget_ticks = 0
        self.last_report: TickBudgetReport | None = None

        self.logger: BudgetCsvLogger | None = (
            BudgetCsvLogger(csv_log_path, flush_every=flush_every)
            if csv_log_path is not None
            else None
        )
        if self.logger is not None:
            self.logger.open()

        self._tick_count = 0
        self._total_est_ms = 0.0
        self._max_est_ms = 0.0
        self._total_cache_hits = 0
        self._total_cache_misses = 0
        self._total_tiles_loaded = 0
        self._total_tiles_evicted = 0
        self._total_warnings = 0
        self._substep_totals_ms: dict[str, float] = {k: 0.0 for k in SUBSTEP_KEYS}

    def run_substep(self, fn, *args, **kwargs):
        t0 = time.perf_counter()
        result = fn(*args, **kwargs)
        elapsed_ms = (time.perf_counter() - t0) * 1000.0
        return result, elapsed_ms

    def estimate_substep_esp32_ms(self, substep_measured_ms: dict[str, float]) -> dict[str, float]:
        estimated: dict[str, float] = {}
        for key in SUBSTEP_KEYS:
            raw_ms = max(0.0, float(substep_measured_ms.get(key, 0.0)))
            scale = self.io_scale if key in IO_SUBSTEPS else self.compute_scale
            estimated[key] = raw_ms * scale
        return estimated

    def evaluate_tick(
        self,
        compute_ms: float,
        io_ms: float,
        cache_len: int,
        max_cache_tiles: int,
        recorded_points_len: int,
        queue_len: int,
        max_queue_len: int,
        substep_measured_ms: dict[str, float] | None = None,
        tick: int | None = None,
        elapsed_sim_s: float = 0.0,
        state: str = "UNKNOWN",
        sub_state: str = "",
        cache_hits: int = 0,
        cache_misses: int = 0,
        tiles_loaded: int = 0,
        tiles_evicted: int = 0,
    ) -> TickBudgetReport:
        substep_est_ms = self.estimate_substep_esp32_ms(substep_measured_ms or {})
        if substep_measured_ms:
            est_ms = sum(substep_est_ms.values())
        else:
            est_ms = (compute_ms * self.compute_scale) + (io_ms * self.io_scale)

        over_budget = est_ms > self.tick_budget_ms
        warnings: list[str] = []

        if over_budget:
            self.over_budget_ticks += 1
            warnings.append(
                f"TICK_OVERRUN: est={est_ms:.2f}ms > budget={self.tick_budget_ms:.2f}ms"
            )
        if cache_len > max_cache_tiles:
            warnings.append(f"CACHE_LIMIT: count={cache_len} > max={max_cache_tiles}")
        if recorded_points_len > self.max_recorded_points:
            warnings.append(
                f"GPX_BUFFER: pts={recorded_points_len} > max={self.max_recorded_points}"
            )
        if queue_len > max_queue_len:
            warnings.append(f"QUEUE_LIMIT: q={queue_len} > max={max_queue_len}")

        report = TickBudgetReport(
            measured_compute_ms=compute_ms,
            measured_io_ms=io_ms,
            estimated_esp32_ms=est_ms,
            budget_ms=self.tick_budget_ms,
            over_budget=over_budget,
            substep_esp32_ms=substep_est_ms,
            warnings=warnings,
        )
        self.last_report = report
        self._record_summary_metrics(
            report=report,
            substep_est_ms=substep_est_ms,
            cache_hits=cache_hits,
            cache_misses=cache_misses,
            tiles_loaded=tiles_loaded,
            tiles_evicted=tiles_evicted,
        )

        if self.logger is not None:
            tick_num = tick if tick is not None else self._tick_count
            self.logger.write_tick(
                tick=tick_num,
                elapsed_sim_s=elapsed_sim_s,
                state=state,
                sub_state=sub_state,
                substep_esp32_ms=substep_est_ms,
                report=report,
                cache_len=cache_len,
                max_cache_tiles=max_cache_tiles,
                cache_hits=cache_hits,
                cache_misses=cache_misses,
                tiles_loaded=tiles_loaded,
                tiles_evicted=tiles_evicted,
                recorded_points_len=recorded_points_len,
                queue_len=queue_len,
            )

        return report

    def _record_summary_metrics(
        self,
        report: TickBudgetReport,
        substep_est_ms: dict[str, float],
        cache_hits: int,
        cache_misses: int,
        tiles_loaded: int,
        tiles_evicted: int,
    ) -> None:
        self._tick_count += 1
        self._total_est_ms += report.estimated_esp32_ms
        if report.estimated_esp32_ms > self._max_est_ms:
            self._max_est_ms = report.estimated_esp32_ms

        self._total_cache_hits += max(0, cache_hits)
        self._total_cache_misses += max(0, cache_misses)
        self._total_tiles_loaded += max(0, tiles_loaded)
        self._total_tiles_evicted += max(0, tiles_evicted)
        self._total_warnings += len(report.warnings)

        for key in SUBSTEP_KEYS:
            self._substep_totals_ms[key] += substep_est_ms.get(key, 0.0)

    def build_summary(self) -> BudgetRunSummary:
        if self._tick_count == 0:
            return BudgetRunSummary(
                total_ticks=0,
                over_budget_ticks=0,
                over_budget_pct=0.0,
                avg_esp32_ms=0.0,
                max_esp32_ms=0.0,
                total_cache_hits=0,
                total_cache_misses=0,
                cache_hit_rate_pct=0.0,
                total_tiles_loaded=0,
                total_tiles_evicted=0,
                total_warnings=0,
                avg_substep_esp32_ms={k: 0.0 for k in SUBSTEP_KEYS},
            )

        total_lookups = self._total_cache_hits + self._total_cache_misses
        hit_rate = (
            (self._total_cache_hits / total_lookups) * 100.0 if total_lookups > 0 else 0.0
        )
        over_pct = (self.over_budget_ticks / self._tick_count) * 100.0
        avg_substeps = {
            k: self._substep_totals_ms[k] / self._tick_count for k in SUBSTEP_KEYS
        }

        return BudgetRunSummary(
            total_ticks=self._tick_count,
            over_budget_ticks=self.over_budget_ticks,
            over_budget_pct=over_pct,
            avg_esp32_ms=self._total_est_ms / self._tick_count,
            max_esp32_ms=self._max_est_ms,
            total_cache_hits=self._total_cache_hits,
            total_cache_misses=self._total_cache_misses,
            cache_hit_rate_pct=hit_rate,
            total_tiles_loaded=self._total_tiles_loaded,
            total_tiles_evicted=self._total_tiles_evicted,
            total_warnings=self._total_warnings,
            avg_substep_esp32_ms=avg_substeps,
        )

    def close(self, print_summary: bool = False) -> BudgetRunSummary:
        if self.logger is not None:
            self.logger.close()
        summary = self.build_summary()
        if print_summary:
            print(summary.format_text())
        return summary

    def __enter__(self) -> "Esp32BudgetSimulator":
        if self.logger is not None:
            self.logger.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close(print_summary=False)
