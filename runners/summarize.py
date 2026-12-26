#!/usr/bin/env python3
"""Merge raw SIMULATION trial CSVs into a Markdown comparison report."""

from __future__ import annotations

import argparse
import csv
import statistics
from collections import defaultdict
from pathlib import Path

BENCH_ROOT = Path(__file__).resolve().parents[1]


def _f(row: dict, key: str):
    val = row.get(key, "")
    if val in ("", None):
        return None
    if key in {"success", "timeout"}:
        return str(val).lower() in {"1", "true", "yes"}
    try:
        return float(val)
    except Exception:
        return val


def _mean(vals):
    nums = [v for v in vals if isinstance(v, (int, float))]
    return None if not nums else statistics.fmean(nums)


def _fmt(val, digits=3):
    if val is None or val == "":
        return "n/a"
    if isinstance(val, bool):
        return "true" if val else "false"
    if isinstance(val, float):
        return f"{val:.{digits}f}"
    return str(val)


def load_rows(paths: list[Path]) -> list[dict]:
    rows = []
    for path in paths:
        if not path.is_file():
            continue
        with path.open(newline="", encoding="utf-8") as fh:
            rows.extend(csv.DictReader(fh))
    return rows


def suite_table(rows: list[dict], suite: str) -> str:
    grouped = defaultdict(list)
    for row in rows:
        if row.get("suite") == suite:
            grouped[row["controller"]].append(row)
    lines = [
        f"## {suite} comparison (`environment=SIMULATION`)",
        "",
        "| Controller | Trials | Success | Collision events | Collision steps | Time s | BARN score | Solve ms mean/p95/max | controller_server CPU % | Timeouts |",
        "|---|---:|---:|---:|---:|---:|---:|---|---:|---:|",
    ]
    for controller in ("autotunempc", "mppi", "rpp"):
        items = grouped.get(controller, [])
        if not items:
            continue
        n = len(items)
        success = sum(1 for r in items if _f(r, "success"))
        coll_e = _mean([_f(r, "collision_events") for r in items])
        coll_s = _mean([_f(r, "collision_steps") for r in items])
        time_s = _mean([_f(r, "completion_time_s") for r in items])
        barn = _mean([_f(r, "barn_score") for r in items])
        sm = _mean([_f(r, "controller_solve_ms_mean") for r in items])
        sp = _mean([_f(r, "controller_solve_ms_p95") for r in items])
        sx = _mean([_f(r, "controller_solve_ms_max") for r in items])
        cpu = _mean([_f(r, "controller_server_cpu_pct") for r in items])
        timeouts = sum(1 for r in items if _f(r, "timeout"))
        solve = "n/a" if sm is None else f"{_fmt(sm)}/{_fmt(sp)}/{_fmt(sx)}"
        lines.append(
            f"| {controller} | {n} | {success}/{n} | {_fmt(coll_e, 2)} | {_fmt(coll_s, 2)} | "
            f"{_fmt(time_s)} | {_fmt(barn, 4)} | {solve} | {_fmt(cpu, 2)} | {timeouts} |"
        )
    lines.append("")
    return "\n".join(lines)


def per_world(rows: list[dict], suite: str) -> str:
    lines = [f"## {suite} per-world breakdown (`environment=SIMULATION`)", ""]
    worlds = sorted({r["world_id"] for r in rows if r.get("suite") == suite})
    for world in worlds:
        lines.append(f"### world `{world}`")
        lines.append("")
        lines.append("| Controller | Trial | Success | Collisions | Steps | Time s | BARN | Solve mean ms | CPU % | Timeout |")
        lines.append("|---|---:|---|---:|---:|---:|---:|---:|---:|---|")
        subset = [r for r in rows if r.get("suite") == suite and r.get("world_id") == world]
        for row in subset:
            lines.append(
                "| {controller} | {trial} | {success} | {collision_events} | {collision_steps} | "
                "{completion_time_s} | {barn_score} | {controller_solve_ms_mean} | "
                "{controller_server_cpu_pct} | {timeout} |".format(**{k: row.get(k, "") for k in row})
            )
        lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", action="append", choices=("humble", "barn", "all"), default=None)
    parser.add_argument("--out", type=Path, default=BENCH_ROOT / "results" / "smoke_report.md")
    args = parser.parse_args()
    suites = args.suite or ["all"]
    paths = []
    if "all" in suites or "humble" in suites:
        paths.append(BENCH_ROOT / "results" / "raw" / "humble" / "trials.csv")
    if "all" in suites or "barn" in suites:
        paths.append(BENCH_ROOT / "results" / "raw" / "barn" / "trials.csv")
    rows = load_rows(paths)
    engine = rows[0]["engine_commit"] if rows else "unknown"
    chunks = [
        "# AutoTuneMPC Nav2 benchmark report",
        "",
        "**environment=SIMULATION**. These numbers are Gazebo/Ignition/BARN trials, not hardware results.",
        "",
        f"- engine_commit: `{engine}`",
        f"- trials: {len(rows)}",
        "- MPPI/RPP baselines: untouched stock Nav2 parameters from the protocol",
        "",
    ]
    if any(r.get("suite") == "humble-nav2" for r in rows):
        chunks.append(suite_table(rows, "humble-nav2"))
        chunks.append(per_world(rows, "humble-nav2"))
    if any(r.get("suite") == "jazzy-barn" for r in rows):
        chunks.append(suite_table(rows, "jazzy-barn"))
        chunks.append(per_world(rows, "jazzy-barn"))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text("\n".join(chunks) + "\n", encoding="utf-8")
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
