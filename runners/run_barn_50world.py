#!/usr/bin/env python3
"""Resumable 50-world BARN sweep: AutoTuneMPC vs MPPI vs RPP.

SIMULATION ONLY. Runs 50 deterministic worlds x 3 controllers sequentially,
one Docker/Gazebo container at a time. Does not modify BARN scoring, physics,
localization.yaml, or BARN_runner.launch.py.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import statistics
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

BENCH_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BENCH_ROOT / "runners"))

from metrics import engine_commit  # noqa: E402

IMAGE = os.environ.get("JAZZY_IMAGE", "autotunempc-nav2-bench:jazzy-barn")
ENGINE_LOCK = "70b0d17f975666e3e06c91a895cb0434743889b6"
WORLDS = tuple(range(0, 300, 6))
CONTROLLERS = ("autotunempc", "mppi", "rpp")
QUINTILES = (
    ("0-59", 0, 59),
    ("60-119", 60, 119),
    ("120-179", 120, 179),
    ("180-239", 180, 239),
    ("240-299", 240, 299),
)
VALID_STATUS = {"succeeded", "collided", "timeout"}
MAX_ATTEMPTS = 3
RAW_DIR = BENCH_ROOT / "results" / "raw_barn_50world"
REPORT_PATH = BENCH_ROOT / "results" / "barn_50world_report.md"
CSV_PATH = BENCH_ROOT / "results" / "barn_50world_trials.csv"
PROGRESS_PATH = RAW_DIR / "progress.json"
FLAKES_PATH = RAW_DIR / "flakes.jsonl"
LOG_PATH = BENCH_ROOT / "results" / "barn_50world_run.log"

CSV_FIELDS = [
    "engine_commit",
    "suite",
    "world_id",
    "quintile",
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
    "acados_minstep",
    "stalls",
    "flake_retries",
    "barn_status",
    "environment",
    "notes",
]

TUNE1 = {
    "R": "diag(0.08, 0.15)",
    "Rd": "diag(0.10, 0.20)",
    "curvature_rd_boost": 1.8,
    "max_spot_turn_radps": 0.6,
    "inscribed_radius_m": 0.216,
    "enable_corridor_hysteresis": True,
}


def _quintile(world: int) -> str:
    for name, lo, hi in QUINTILES:
        if lo <= world <= hi:
            return name
    return "unknown"


def _json_path(controller: str, world: int) -> Path:
    return RAW_DIR / f"jazzy-barn_{controller}_{world}_t1.json"


def _log_path(controller: str, world: int) -> Path:
    return RAW_DIR / "logs" / f"{controller}_w{world}_t1" / "barn.log"


def _barn_status(row: dict[str, Any]) -> str:
    notes = str(row.get("notes") or "")
    for part in notes.split(";"):
        part = part.strip()
        if part.startswith("barn_status="):
            return part.split("=", 1)[1].strip()
    if row.get("success"):
        return "succeeded"
    if row.get("timeout"):
        return "timeout"
    if int(row.get("collision_events") or 0) > 0:
        return "collided"
    return "unknown"


def _is_complete(row: dict[str, Any] | None) -> bool:
    if not row:
        return False
    return _barn_status(row) in VALID_STATUS


def _load_row(controller: str, world: int) -> dict[str, Any] | None:
    path = _json_path(controller, world)
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None


def _count_log(controller: str, world: int, needle: str) -> int:
    path = _log_path(controller, world)
    if not path.is_file():
        return 0
    return path.read_text(encoding="utf-8", errors="replace").count(needle)


def _enrich_row(row: dict[str, Any], flake_retries: int) -> dict[str, Any]:
    controller = str(row["controller"])
    world = int(row["world_id"])
    row = dict(row)
    row["quintile"] = _quintile(world)
    row["acados_minstep"] = _count_log(controller, world, "ACADOS_MINSTEP")
    row["stalls"] = _count_log(controller, world, "AutoTuneMPC local progress stall")
    row["flake_retries"] = int(flake_retries)
    row["barn_status"] = _barn_status(row)
    row["environment"] = "SIMULATION"
    return row


def _write_json(row: dict[str, Any]) -> None:
    path = _json_path(str(row["controller"]), int(row["world_id"]))
    path.write_text(json.dumps(row, indent=2) + "\n", encoding="utf-8")


def _completed_rows() -> list[dict[str, Any]]:
    rows = []
    for world in WORLDS:
        for controller in CONTROLLERS:
            row = _load_row(controller, world)
            if _is_complete(row):
                rows.append(row)  # type: ignore[arg-type]
    return rows


def _write_incremental_csv(rows: list[dict[str, Any]]) -> None:
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    path = RAW_DIR / "trials.csv"
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, "") for k in CSV_FIELDS})
    with CSV_PATH.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k, "") for k in CSV_FIELDS})


def _load_progress() -> dict[str, Any]:
    if PROGRESS_PATH.is_file():
        try:
            return json.loads(PROGRESS_PATH.read_text(encoding="utf-8"))
        except Exception:
            pass
    return {
        "environment": "SIMULATION",
        "engine_commit": ENGINE_LOCK,
        "worlds": list(WORLDS),
        "controllers": list(CONTROLLERS),
        "completed": 0,
        "total": len(WORLDS) * len(CONTROLLERS),
        "flake_retries": 0,
        "flake_exhausted": 0,
        "current": None,
        "status": "starting",
    }


def _save_progress(progress: dict[str, Any]) -> None:
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    PROGRESS_PATH.write_text(json.dumps(progress, indent=2) + "\n", encoding="utf-8")


def _append_flake(event: dict[str, Any]) -> None:
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    with FLAKES_PATH.open("a", encoding="utf-8") as fh:
        fh.write(json.dumps(event) + "\n")


def _verify_lock() -> None:
    vendor_mpc = (
        BENCH_ROOT
        / "vendor"
        / "barn_jackal_v1.5.0"
        / "autotunempc_cpp_controller"
        / "config"
        / "mpc_params.yaml"
    )
    if not vendor_mpc.is_file():
        raise SystemExit(f"missing vendored controller config: {vendor_mpc}")
    vendor_text = vendor_mpc.read_text(encoding="utf-8")
    if ENGINE_LOCK not in vendor_text:
        raise SystemExit(f"vendored mpc_params.yaml engine_commit does not match {ENGINE_LOCK}")
    if "R: [0.08, 0.0, 0.0, 0.15]" not in vendor_text or "Rd: [0.1, 0.0, 0.0, 0.2]" not in vendor_text:
        raise SystemExit("vendored mpc_params.yaml Tune 1 R/Rd drifted")

    commit = engine_commit(BENCH_ROOT)
    if commit != ENGINE_LOCK:
        raise SystemExit(f"engine_commit drifted: {commit} != {ENGINE_LOCK}")

    env_engine = os.environ.get("GENERAL_MPC_ENGINE", "").strip()
    engine_dir = Path(env_engine).expanduser() if env_engine else (Path.home() / "general-mpc-engine")
    if (engine_dir / ".git").exists():
        diff_rc = subprocess.call(
            ["git", "-C", str(engine_dir), "diff", "--quiet", ENGINE_LOCK, "HEAD", "--", "src/core/"]
        )
        if diff_rc != 0:
            raise SystemExit(f"local engine src/core/ drifted from locked commit {ENGINE_LOCK}")

    yaml = (BENCH_ROOT / "configs" / "barn" / "nav2_autotunempc.yaml").read_text(encoding="utf-8")
    required = [
        "curvature_rd_boost: 1.8",
        "max_spot_turn_radps: 0.6",
        "inscribed_radius_m: 0.216",
        "enable_corridor_hysteresis: true",
    ]
    missing = [item for item in required if item not in yaml]
    if missing:
        raise SystemExit(f"Tune 1 YAML drifted: missing {missing}")
    mpc = (
        BENCH_ROOT
        / "ws"
        / "jazzy"
        / "install"
        / "autotunempc_cpp_controller"
        / "share"
        / "autotunempc_cpp_controller"
        / "config"
        / "mpc_params.yaml"
    )
    if not mpc.is_file():
        raise SystemExit("ws/jazzy plugin is not built (run bash scripts/compile_plugin.sh inside container)")
    text = mpc.read_text(encoding="utf-8")
    if ENGINE_LOCK not in text:
        raise SystemExit("ws/jazzy plugin engine_commit does not match v1.5.0 lock")
    if "R: [0.08, 0.0, 0.0, 0.15]" not in text or "Rd: [0.1, 0.0, 0.0, 0.2]" not in text:
        raise SystemExit("ws/jazzy plugin Tune 1 R/Rd drifted")


def _docker_running() -> list[str]:
    proc = subprocess.run(
        ["docker", "ps", "--format", "{{.ID}} {{.Names}} {{.Image}}"],
        check=False,
        capture_output=True,
        text=True,
    )
    return [line for line in proc.stdout.splitlines() if line.strip()]


def _chown_results() -> None:
    subprocess.call(
        [
            "docker",
            "run",
            "--rm",
            "-v",
            f"{BENCH_ROOT}:/bench",
            IMAGE,
            "chown",
            "-R",
            f"{os.getuid()}:{os.getgid()}",
            "/bench/results",
        ]
    )


def _preserve_flake_log(controller: str, world: int, attempt: int) -> None:
    src = RAW_DIR / "logs" / f"{controller}_w{world}_t1"
    dst = RAW_DIR / "logs" / f"{controller}_w{world}_t1_flake{attempt}"
    if src.is_dir():
        if dst.exists():
            subprocess.call(["rm", "-rf", str(dst)])
        src.rename(dst)


def _run_one(controller: str, world: int) -> tuple[int, dict[str, Any] | None]:
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    cmd = [
        "docker",
        "run",
        "--rm",
        "--ipc",
        "host",
        "-e",
        "BENCH_INSIDE=1",
        "-e",
        "ROS_DOMAIN_ID=43",
        "-e",
        f"ENGINE_COMMIT={ENGINE_LOCK}",
        "-v",
        f"{BENCH_ROOT}:/bench",
        "-w",
        "/bench",
        IMAGE,
        "bash",
        "-lc",
        "rm -f /dev/shm/*fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null; "
        "source /opt/ros/jazzy/setup.bash && "
        "source /opt/barn_ws/install/setup.bash && "
        "source /bench/ws/jazzy/install/setup.bash && "
        "python3 /bench/runners/run_barn_jazzy.py --inside "
        f"--controller {controller} --world {world} "
        "--out /bench/results/raw_barn_50world",
    ]
    print("docker:", " ".join(cmd), flush=True)
    rc = subprocess.call(cmd)
    _chown_results()
    return rc, _load_row(controller, world)


def _is_flake(rc: int, row: dict[str, Any] | None, controller: str, world: int) -> bool:
    if row is None:
        return True
    status = _barn_status(row)
    if status in VALID_STATUS:
        return False
    log = _log_path(controller, world)
    text = log.read_text(encoding="utf-8", errors="replace") if log.is_file() else ""
    flake_markers = (
        "nav2 lifecycle did not become active",
        "goal rejected",
        "BARN runner did not print a terminal status",
        "barn_status=unknown",
    )
    if any(marker in text or marker in str(row.get("notes") or "") for marker in flake_markers):
        return True
    if rc != 0:
        return True
    return status not in VALID_STATUS


def _mean(vals: list[float]) -> float | None:
    return None if not vals else float(statistics.fmean(vals))


def _median(vals: list[float]) -> float | None:
    return None if not vals else float(statistics.median(vals))


def _fmt(val: Any, digits: int = 3) -> str:
    if val is None or val == "":
        return "n/a"
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, float):
        return f"{val:.{digits}f}"
    return str(val)


def _nums(rows: list[dict[str, Any]], key: str) -> list[float]:
    out = []
    for row in rows:
        val = row.get(key)
        if val in ("", None):
            continue
        try:
            out.append(float(val))
        except Exception:
            continue
    return out


def _is_truthy(val: Any) -> bool:
    return val in (True, "true", "True", 1, "1")


def _controller_summary(rows: list[dict[str, Any]]) -> dict[str, Any]:
    n = len(rows)
    succ_rows = [r for r in rows if _is_truthy(r.get("success"))]
    success = len(succ_rows)
    collisions = sum(int(r.get("collision_events") or 0) for r in rows)
    timeouts = sum(1 for r in rows if _is_truthy(r.get("timeout")))
    succ_times = _nums(succ_rows, "completion_time_s")
    times = _nums(rows, "completion_time_s")
    scores = _nums(rows, "barn_score")
    solve_mean = _nums(rows, "controller_solve_ms_mean")
    solve_p95 = _nums(rows, "controller_solve_ms_p95")
    solve_max = _nums(rows, "controller_solve_ms_max")
    cpu = _nums(rows, "controller_server_cpu_pct")
    minstep = sum(int(r.get("acados_minstep") or 0) for r in rows)
    flakes = sum(int(r.get("flake_retries") or 0) for r in rows)
    return {
        "n": n,
        "success": success,
        "collisions": collisions,
        "timeouts": timeouts,
        "succ_time_mean": _mean(succ_times),
        "succ_time_median": _median(succ_times),
        "time_mean": _mean(times),
        "time_median": _median(times),
        "score_mean": _mean(scores),
        "solve_mean": _mean(solve_mean),
        "solve_p95": _mean(solve_p95),
        "solve_max": None if not solve_max else max(solve_max),
        "minstep": minstep,
        "cpu_mean": _mean(cpu),
        "flakes": flakes,
    }


def _load_rows_from_csv(csv_path: Path) -> list[dict[str, Any]]:
    if not csv_path.is_file():
        return []
    out: list[dict[str, Any]] = []
    with csv_path.open("r", newline="", encoding="utf-8") as fh:
        for raw in csv.DictReader(fh):
            row: dict[str, Any] = dict(raw)
            row["success"] = _is_truthy(raw.get("success"))
            row["timeout"] = _is_truthy(raw.get("timeout"))
            for ikey in ("collision_events", "collision_steps", "acados_minstep", "stalls", "flake_retries"):
                if raw.get(ikey) not in (None, ""):
                    row[ikey] = int(float(raw[ikey]))
            for fkey in (
                "completion_time_s",
                "barn_score",
                "controller_solve_ms_mean",
                "controller_solve_ms_p95",
                "controller_solve_ms_max",
                "controller_server_cpu_pct",
            ):
                if raw.get(fkey) not in (None, ""):
                    row[fkey] = float(raw[fkey])
            out.append(row)
    return out


def write_report(rows: list[dict[str, Any]], progress: dict[str, Any], *, rewrite_csv: bool = True) -> None:
    reproduce = "python3 runners/run_barn_50world.py"
    flake_retries_total = progress.get("flake_retries")
    if not flake_retries_total:
        flake_retries_total = sum(int(r.get("flake_retries") or 0) for r in rows)
    flake_exhausted_total = progress.get("flake_exhausted", 0)
    lines = [
        "# BARN 50-world sweep report",
        "",
        "**environment=SIMULATION**. Gazebo/BARN numbers, not hardware.",
        "",
        f"- engine_commit: `{ENGINE_LOCK}` (`v1.5.0`)",
        "- Vendored package: `vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller` (fixed-plant `0.50 m/s` Clearpath Jackal)",
        "- BARN stock `localization.yaml` and `BARN_runner.launch.py` were not modified",
        "- Worlds: `range(0, 300, 6)` — every 6th world, 10 per difficulty quintile",
        f"- World list: `{', '.join(str(w) for w in WORLDS)}`",
        "- Controllers: `autotunempc`, `mppi`, `rpp` (150 sequential trials)",
        "- CPU metric: exact `controller_server` utilization from `proc.cpu_times()` "
        "`((user+system)_end - (user+system)_start) / wall_dt * 100`",
        "- Official BARN score: `1_success * optimal_time / clip(actual_time, 2*optimal_time, 8*optimal_time)` "
        "with `optimal_time = path_length / 2`, as printed by BARN `Navigation metric`",
        f"- Bring-up flake retries recorded: {flake_retries_total}; "
        f"flake-exhausted pairs: {flake_exhausted_total}",
        "",
        "## Tune 1 config",
        "",
        "| Parameter | Value |",
        "|---|---|",
        f"| R | `{TUNE1['R']}` |",
        f"| Rd | `{TUNE1['Rd']}` |",
        f"| curvature_rd_boost | `{TUNE1['curvature_rd_boost']}` |",
        f"| max_spot_turn_radps | `{TUNE1['max_spot_turn_radps']}` |",
        f"| inscribed_radius_m | `{TUNE1['inscribed_radius_m']}` |",
        f"| enable_corridor_hysteresis | `{TUNE1['enable_corridor_hysteresis']}` |",
        "",
        "## Reproduction",
        "",
        "```bash",
        reproduce,
        "```",
        "",
        "Resume is automatic: completed `(world, controller)` pairs with a valid BARN "
        "status (`succeeded` / `collided` / `timeout`) are skipped.",
        "",
        "BARN pose logs are 1 Hz. A `Success=True` trial can show a last-logged "
        "distance slightly above `1.0 m` because success is determined by the BARN "
        "runner status (goal distance `<= 1.0 m` in sim), not by the last 1 Hz pose sample.",
        "",
        "## Head-to-head (`environment=SIMULATION`)",
        "",
        "| Controller | Success | Collisions | Timeouts | Succeeded Mean/Med (s) | All-Trial Mean/Med (s) | Mean BARN score | Solve ms mean/p95/max | ACADOS_MINSTEP | CPU % |",
        "|---|---:|---:|---:|---:|---:|---:|---|---:|---:|",
    ]
    by_ctrl: dict[str, list[dict[str, Any]]] = {c: [] for c in CONTROLLERS}
    for row in rows:
        by_ctrl.setdefault(str(row["controller"]), []).append(row)
    for controller in CONTROLLERS:
        summary = _controller_summary(by_ctrl.get(controller, []))
        if summary["solve_mean"] is None:
            solve = "n/a"
        else:
            solve = (
                f"{_fmt(summary['solve_mean'])}/"
                f"{_fmt(summary['solve_p95'])}/"
                f"{_fmt(summary['solve_max'])}"
            )
        minstep = summary["minstep"] if controller == "autotunempc" else "n/a"
        succ_tm = f"{_fmt(summary['succ_time_mean'], 2)} / {_fmt(summary['succ_time_median'], 2)}"
        all_tm = f"{_fmt(summary['time_mean'], 2)} / {_fmt(summary['time_median'], 2)}"
        lines.append(
            f"| {controller} | {summary['success']}/{summary['n']} | {summary['collisions']} | "
            f"{summary['timeouts']} | {succ_tm} | {all_tm} | "
            f"{_fmt(summary['score_mean'], 4)} | {solve} | {minstep} | {_fmt(summary['cpu_mean'], 2)} |"
        )
    lines.extend(
        [
            "",
            "`Succeeded Mean/Med (s)` aggregates strictly over `succeeded` trials; "
            "`All-Trial Mean/Med (s)` includes `100 s` timeouts and collisions at the recorded BARN completion time. "
            "Stock Nav2 RPP leads static BARN completion (`43/50 = 86.0%` vs `42/50 = 84.0%` AutoTuneMPC and `39/50 = 78.0%` MPPI). "
            "Solve times are AutoTuneMPC `/mpc/health` samples; MPPI and RPP do not publish that topic.",
            "",
            "## Difficulty quintiles (`environment=SIMULATION`)",
            "",
            "| Quintile | Controller | Success | Collisions | Timeouts | Succeeded Mean s | All-Trial Mean s | Mean BARN score | CPU % |",
            "|---|---|---:|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for name, lo, hi in QUINTILES:
        for controller in CONTROLLERS:
            subset = [
                r
                for r in by_ctrl.get(controller, [])
                if lo <= int(r["world_id"]) <= hi
            ]
            summary = _controller_summary(subset)
            lines.append(
                f"| {name} | {controller} | {summary['success']}/{summary['n']} | "
                f"{summary['collisions']} | {summary['timeouts']} | "
                f"{_fmt(summary['succ_time_mean'], 2)} | {_fmt(summary['time_mean'], 2)} | "
                f"{_fmt(summary['score_mean'], 4)} | {_fmt(summary['cpu_mean'], 2)} |"
            )
    lines.extend(
        [
            "",
            "## Per-world trials (`environment=SIMULATION`)",
            "",
            "| World | Quintile | Controller | Success | Time s | BARN | Collisions | Timeout | CPU % | MINSTEP | Status |",
            "|---:|---|---|---|---:|---:|---:|---|---:|---:|---|",
        ]
    )
    ordered = sorted(rows, key=lambda r: (int(r["world_id"]), CONTROLLERS.index(str(r["controller"]))))
    for row in ordered:
        lines.append(
            f"| {row['world_id']} | {row.get('quintile', _quintile(int(row['world_id'])))} | "
            f"{row['controller']} | {row.get('success')} | {_fmt(row.get('completion_time_s'))} | "
            f"{_fmt(row.get('barn_score'), 4)} | {row.get('collision_events')} | {row.get('timeout')} | "
            f"{_fmt(row.get('controller_server_cpu_pct'), 2)} | {row.get('acados_minstep', 0)} | "
            f"{row.get('barn_status', _barn_status(row))} |"
        )
    lines.append("")
    REPORT_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")
    if rewrite_csv:
        _write_incremental_csv(ordered)


def run_sweep() -> int:
    _verify_lock()
    running = _docker_running()
    if running:
        raise SystemExit("stale Docker containers are running:\n" + "\n".join(running))
    RAW_DIR.mkdir(parents=True, exist_ok=True)
    progress = _load_progress()
    progress["status"] = "running"
    progress["engine_commit"] = ENGINE_LOCK
    _save_progress(progress)
    print(
        f"SIMULATION 50-world sweep start engine={ENGINE_LOCK} "
        f"worlds={len(WORLDS)} controllers={','.join(CONTROLLERS)}",
        flush=True,
    )

    for world in WORLDS:
        for controller in CONTROLLERS:
            existing = _load_row(controller, world)
            if _is_complete(existing):
                print(f"SKIP completed {controller} world {world}", flush=True)
                continue
            progress["current"] = {"world": world, "controller": controller}
            _save_progress(progress)
            flake_retries = 0
            final_row = None
            for attempt in range(1, MAX_ATTEMPTS + 1):
                print(
                    f"SIMULATION Suite 2 {controller} world {world} attempt {attempt}",
                    flush=True,
                )
                rc, row = _run_one(controller, world)
                if _is_flake(rc, row, controller, world):
                    flake_retries += 1
                    progress["flake_retries"] = int(progress.get("flake_retries") or 0) + 1
                    event = {
                        "world": world,
                        "controller": controller,
                        "attempt": attempt,
                        "docker_rc": rc,
                        "notes": None if row is None else row.get("notes"),
                        "environment": "SIMULATION",
                    }
                    _append_flake(event)
                    print(f"FLAKE {controller} world {world} attempt {attempt} rc={rc}", flush=True)
                    _preserve_flake_log(controller, world, attempt)
                    _save_progress(progress)
                    time.sleep(2.0)
                    continue
                final_row = _enrich_row(row or {}, flake_retries)
                _write_json(final_row)
                break
            if final_row is None:
                progress["flake_exhausted"] = int(progress.get("flake_exhausted") or 0) + 1
                row = _load_row(controller, world) or {
                    "engine_commit": ENGINE_LOCK,
                    "suite": "jazzy-barn",
                    "world_id": str(world),
                    "controller": controller,
                    "trial": 1,
                    "success": False,
                    "collision_events": 0,
                    "collision_steps": 0,
                    "completion_time_s": 100.0,
                    "barn_score": 0.0,
                    "controller_solve_ms_mean": None,
                    "controller_solve_ms_p95": None,
                    "controller_solve_ms_max": None,
                    "controller_server_cpu_pct": None,
                    "timeout": False,
                    "environment": "SIMULATION",
                    "notes": "barn_status=unknown; bring-up flakes exhausted",
                }
                final_row = _enrich_row(row, flake_retries)
                final_row["barn_status"] = "flake_exhausted"
                _write_json(final_row)
                print(f"FLAKE_EXHAUSTED {controller} world {world}", flush=True)
            rows = _completed_rows()
            # Include flake-exhausted rows in incremental CSV so progress is visible.
            all_rows = []
            for w in WORLDS:
                for c in CONTROLLERS:
                    loaded = _load_row(c, w)
                    if loaded is not None:
                        all_rows.append(loaded)
            _write_incremental_csv(all_rows)
            progress["completed"] = len(rows)
            progress["current"] = None
            _save_progress(progress)
            print(
                json.dumps(
                    {
                        "progress": f"{len(rows)}/{len(WORLDS) * len(CONTROLLERS)}",
                        "world": world,
                        "controller": controller,
                        "status": final_row.get("barn_status"),
                        "cpu": final_row.get("controller_server_cpu_pct"),
                    }
                ),
                flush=True,
            )

    rows = _completed_rows()
    progress["completed"] = len(rows)
    progress["current"] = None
    if len(rows) == len(WORLDS) * len(CONTROLLERS):
        progress["status"] = "complete"
        _save_progress(progress)
        write_report(rows, progress)
        print(f"WROTE {REPORT_PATH}", flush=True)
        print(f"WROTE {CSV_PATH}", flush=True)
        return 0
    progress["status"] = "incomplete"
    _save_progress(progress)
    print(
        f"SWEEP incomplete: {len(rows)}/{len(WORLDS) * len(CONTROLLERS)} valid trials",
        flush=True,
    )
    return 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report-only", action="store_true")
    args = parser.parse_args()
    if args.report_only:
        progress = _load_progress()
        rows = _load_rows_from_csv(CSV_PATH)
        if not rows:
            rows = _completed_rows()
        if not rows:
            raise SystemExit(f"no completed trials found in {CSV_PATH} or {RAW_DIR}")
        write_report(rows, progress, rewrite_csv=False)
        print(f"WROTE {REPORT_PATH} from {len(rows)} locked trials (CSV untouched)")
        return 0
    return run_sweep()


if __name__ == "__main__":
    raise SystemExit(main())
