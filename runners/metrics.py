"""Shared SIMULATION trial metrics for Suite 1 and Suite 2."""

from __future__ import annotations

import csv
import json
import math
import os
import statistics
import time
from pathlib import Path
from typing import Any

CSV_FIELDS = [
    "engine_commit",
    "suite",
    "world_id",
    "controller",
    "trial",
    "success",
    "collision_events",
    "collision_steps",
    "completion_time_s",
    "barn_score",
    "controller_solve_ms_mean",
    "controller_solve_ms_p95",
    "controller_solve_ms_max",
    "controller_server_cpu_pct",
    "timeout",
    "environment",
    "recoveries",
    "controller_exceptions",
    "platform_speed_limit_mps",
    "notes",
]


def percentile(values: list[float], pct: float) -> float | None:
    if not values:
        return None
    ordered = sorted(values)
    if len(ordered) == 1:
        return float(ordered[0])
    rank = (len(ordered) - 1) * (pct / 100.0)
    lo = int(math.floor(rank))
    hi = int(math.ceil(rank))
    if lo == hi:
        return float(ordered[lo])
    frac = rank - lo
    return float(ordered[lo] * (1.0 - frac) + ordered[hi] * frac)


def summarize_solve_ms(samples: list[float]) -> dict[str, float | None]:
    clean = [float(v) for v in samples if v is not None and math.isfinite(float(v))]
    if not clean:
        return {"mean": None, "p95": None, "max": None}
    return {
        "mean": float(statistics.fmean(clean)),
        "p95": percentile(clean, 95.0),
        "max": float(max(clean)),
    }


class CpuSampler:
    """Exact controller_server CPU percent from cumulative cpu_times().

    Utilization is ``((user+system)_end - (user+system)_start) / wall_dt * 100``.
    Snapshots are independent of ``spin_once()`` interval length.
    """

    def __init__(self) -> None:
        self._proc = None
        self._t0: float | None = None
        self._cpu0: float | None = None
        self._t1: float | None = None
        self._cpu1: float | None = None
        try:
            import psutil  # type: ignore

            self._psutil = psutil
        except Exception:
            self._psutil = None

    def _find(self):
        if self._psutil is None:
            return None
        for proc in self._psutil.process_iter(["pid", "name", "cmdline"]):
            try:
                cmd = " ".join(proc.info.get("cmdline") or [])
                name = proc.info.get("name") or ""
                if "controller_server" in cmd or name == "controller_server":
                    return proc
            except Exception:
                continue
        return None

    @staticmethod
    def _user_system(proc) -> float:
        times = proc.cpu_times()
        return float(times.user) + float(times.system)

    def sample(self) -> None:
        if self._psutil is None:
            return
        if self._proc is None:
            self._proc = self._find()
            if self._proc is None:
                return
        try:
            cpu = self._user_system(self._proc)
            now = time.perf_counter()
        except Exception:
            # Keep the last good snapshot if the process exits mid-trial.
            self._proc = None
            return
        if self._t0 is None:
            self._t0 = now
            self._cpu0 = cpu
        self._t1 = now
        self._cpu1 = cpu

    def mean(self) -> float | None:
        # Final snapshot while the process is still alive, if possible.
        self.sample()
        if self._t0 is None or self._t1 is None or self._cpu0 is None or self._cpu1 is None:
            return None
        dt = float(self._t1) - float(self._t0)
        if dt <= 0.0:
            return None
        used = float(self._cpu1) - float(self._cpu0)
        return max(0.0, used / dt * 100.0)

class RisingEdgeCounter:
    """Count distinct contact events (rising edges) plus occupied steps."""

    def __init__(self) -> None:
        self.events = 0
        self.steps = 0
        self._active = False

    def update(self, active: bool) -> None:
        if active:
            self.steps += 1
            if not self._active:
                self.events += 1
            self._active = True
        else:
            self._active = False


def write_trial(out_dir: Path, row: dict[str, Any]) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    row = dict(row)
    row.setdefault("environment", "SIMULATION")
    json_path = out_dir / f"{row['suite']}_{row['controller']}_{row['world_id']}_t{row['trial']}.json"
    json_path.write_text(json.dumps(row, indent=2) + "\n", encoding="utf-8")
    csv_path = out_dir / "trials.csv"
    new_file = not csv_path.exists()
    with csv_path.open("a", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
        if new_file:
            writer.writeheader()
        writer.writerow({k: row.get(k, "") for k in CSV_FIELDS})


def engine_commit(bench_root: Path) -> str:
    vendor_yaml = (
        bench_root
        / "vendor"
        / "barn_jackal_v1.5.0"
        / "autotunempc_cpp_controller"
        / "config"
        / "mpc_params.yaml"
    )
    if vendor_yaml.is_file():
        for line in vendor_yaml.read_text(encoding="utf-8").splitlines():
            stripped = line.strip()
            if stripped.startswith("engine_commit:"):
                val = stripped.split(":", 1)[1].strip().strip('"').strip("'")
                if val:
                    return val
    exported = bench_root / "exported" / "ENGINE_COMMIT"
    if exported.is_file():
        return exported.read_text(encoding="utf-8").strip()
    return os.environ.get("ENGINE_COMMIT", "unknown")


def wait_until(predicate, timeout_s: float, period_s: float = 0.2) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(period_s)
    return False
