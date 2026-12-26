#!/usr/bin/env python3
"""Generate publication PNGs and synchronized 2x2 split-screen MP4 for Phase B.

Outputs:
  1. fig1_pareto_success_vs_cpu.png — Success Rate (Wilson 95% CI) vs Total CPU %
  2. fig2_outcomes_and_clearance.png — 2-panel Outcome Stack + Clearance Distribution
  3. fig3_strobe_and_signals.png — Time-colored Footprint Strobe + v/w/d_dyn/TTC strip
  4. demo_split_2x2.mp4 — Synchronized 2x2 split-screen MP4 from trace.json files
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import statistics
import subprocess
import tempfile
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.colors as mcolors
from matplotlib.lines import Line2D
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np

BENCH_ROOT = Path(__file__).resolve().parents[1]

ARM_ORDER = [
    "autotunempc_cbf_tracker",
    "autotunempc_scan_only",
    "mppi",
    "rpp",
    "autotunempc_cbf_gt",
]
ARM_LABELS = {
    "autotunempc_cbf_tracker": "AutoTuneMPC + Tracker (T2)",
    "autotunempc_scan_only": "AutoTuneMPC Scan-Only (T1)",
    "mppi": "Stock MPPI (T1)",
    "rpp": "Stock RPP (T1)",
    "autotunempc_cbf_gt": "AutoTuneMPC + GT Oracle (T3)",
}
ARM_COLORS = {
    "autotunempc_cbf_tracker": "#1b9e77",
    "autotunempc_scan_only": "#386cb0",
    "mppi": "#d95f02",
    "rpp": "#7570b3",
    "autotunempc_cbf_gt": "#e7298a",
}


def wilson_ci(k: int, n: int, z: float = 1.959964) -> tuple[float, float]:
    if n <= 0:
        return 0.0, 0.0
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / denom
    return max(0.0, center - half), min(1.0, center + half)


def _load_trials(in_dir: Path) -> list[dict[str, Any]]:
    rows = []
    for p in sorted(in_dir.glob("*.json")):
        if p.name.endswith("_summary.json") or p.name.endswith("_trace.json"):
            continue
        row = json.loads(p.read_text(encoding="utf-8"))
        if row.get("controller") in ARM_LABELS:
            rows.append(row)
    return rows


def _draw_walls(ax, walls: list[dict]) -> None:
    for w in walls:
        rect = patches.Rectangle(
            (w["cx"] - 0.5 * w["sx"], w["cy"] - 0.5 * w["sy"]),
            w["sx"],
            w["sy"],
            facecolor="#4b5563",
            edgecolor="#1f2937",
            linewidth=0.6,
            zorder=2,
        )
        ax.add_patch(rect)


def _jackal_poly(rx: float, ry: float, ryaw: float, hx: float = 0.254, hy: float = 0.2159) -> np.ndarray:
    c, s = math.cos(ryaw), math.sin(ryaw)
    local = np.array([[hx, hy], [hx, -hy], [-hx, -hy], [-hx, hy]], dtype=float)
    rot = np.array([[c, -s], [s, c]], dtype=float)
    return local @ rot.T + np.array([rx, ry])


def plot_fig1_pareto(rows: list[dict[str, Any]], out_path: Path) -> None:
    fig, ax = plt.subplots(figsize=(8.8, 5.6), dpi=220)
    # Quadrant-separated callouts sized for 10 pt font with zero overlaps.
    callout_cfg = {
        "autotunempc_cbf_tracker": ((20, -22), "left"),
        "autotunempc_cbf_gt": ((-14, 20), "right"),
        "mppi": ((20, 22), "left"),
        "autotunempc_scan_only": ((-22, 22), "right"),
        "rpp": ((-16, -24), "right"),
    }
    placed_pts: list[tuple[str, float, float, float, float, float]] = []
    pts_by_arm: dict[str, tuple[float, float]] = {}

    for arm in ARM_ORDER:
        sub = [r for r in rows if r["controller"] == arm]
        if not sub:
            continue
        k = sum(1 for r in sub if r.get("success"))
        n = len(sub)
        rate = 100.0 * k / n
        lo, hi = wilson_ci(k, n)
        cpus = [float(r["cpu_total_pct"]) for r in sub if r.get("cpu_total_pct") is not None]
        if not cpus:
            continue
        cpu_m = statistics.fmean(cpus)
        cpu_sd = statistics.stdev(cpus) if len(cpus) > 1 else 0.0
        is_oracle = arm == "autotunempc_cbf_gt"
        ax.errorbar(
            cpu_m,
            rate,
            xerr=cpu_sd,
            yerr=[[rate - 100.0 * lo], [100.0 * hi - rate]],
            fmt="D" if is_oracle else "o",
            markersize=9.5,
            markerfacecolor="none" if is_oracle else ARM_COLORS[arm],
            markeredgecolor=ARM_COLORS[arm],
            markeredgewidth=2.1,
            ecolor=ARM_COLORS[arm],
            elinewidth=1.45,
            capsize=4,
            label=ARM_LABELS[arm],
            zorder=4,
        )
        placed_pts.append((arm, cpu_m, rate, cpu_sd, 100.0 * lo, 100.0 * hi))
        pts_by_arm[arm] = (cpu_m, rate)

    # Subtle dashed Pareto frontier connecting the real-sensor arms:
    # Stock RPP -> AutoTuneMPC Scan-Only -> AutoTuneMPC + Tracker
    frontier_arms = ["rpp", "autotunempc_scan_only", "autotunempc_cbf_tracker"]
    if all(a in pts_by_arm for a in frontier_arms):
        f_xs = [pts_by_arm[a][0] for a in frontier_arms]
        f_ys = [pts_by_arm[a][1] for a in frontier_arms]
        ax.plot(
            f_xs,
            f_ys,
            linestyle="--",
            linewidth=1.5,
            color="#334155",
            alpha=0.55,
            label="Real-sensor Pareto frontier",
            zorder=3,
        )

    for arm, cpu_m, rate, _cpu_sd, _lo, _hi in placed_pts:
        (dx_pt, dy_pt), ha = callout_cfg.get(arm, ((18, 12), "left"))
        label_txt = (
            f"{rate:.1f}% @ {cpu_m:.1f}% (Sim GT Oracle)"
            if arm == "autotunempc_cbf_gt"
            else f"{rate:.1f}% @ {cpu_m:.1f}%"
        )
        ax.annotate(
            label_txt,
            (cpu_m, rate),
            xytext=(dx_pt, dy_pt),
            textcoords="offset points",
            ha=ha,
            va="center",
            fontsize=10,
            color=ARM_COLORS[arm],
            fontweight="bold",
            bbox=dict(
                boxstyle="round,pad=0.25",
                facecolor="white",
                edgecolor=ARM_COLORS[arm],
                alpha=0.94,
                linewidth=0.95,
            ),
            arrowprops=dict(arrowstyle="-", color=ARM_COLORS[arm], alpha=0.65, lw=1.0, shrinkA=2, shrinkB=6),
            zorder=6,
        )

    ax.set_xlabel("Total CPU Utilization — controller_server + tracker (% ± 1 SD across 50 trials)", fontsize=10.5)
    ax.set_ylabel("Success Rate (% ± Wilson 95% CI)", fontsize=10.5)
    ax.set_title("Dynamic-Obstacle Pareto Frontier: Success Rate vs. Total CPU (Jazzy Jackal 0.50 m/s)", fontsize=11)
    ax.set_yticks([0, 20, 40, 60, 80, 100])
    ax.set_ylim(-16, 115)
    ax.set_xlim(11.9, 23.0)
    ax.tick_params(labelsize=10)
    ax.grid(True, linestyle="--", alpha=0.35)
    ax.legend(loc="lower right", fontsize=10, frameon=True, framealpha=0.95)
    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_fig2_outcomes_and_clearance(rows: list[dict[str, Any]], out_path: Path) -> None:
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.5, 5.6), dpi=220)
    arms = [a for a in ARM_ORDER if any(r["controller"] == a for r in rows)]
    x = np.arange(len(arms))

    succ_cnt, coll_cnt, to_cnt = [], [], []
    succ_pct, coll_pct, to_pct = [], [], []
    for arm in arms:
        sub = [r for r in rows if r["controller"] == arm]
        n = max(1, len(sub))
        sc = sum(1 for r in sub if r["status"] == "succeeded")
        cc = sum(1 for r in sub if r["status"] == "collided")
        tc = sum(1 for r in sub if r["status"] not in ("succeeded", "collided"))
        succ_cnt.append(sc)
        coll_cnt.append(cc)
        to_cnt.append(tc)
        succ_pct.append(100.0 * sc / n)
        coll_pct.append(100.0 * cc / n)
        to_pct.append(100.0 * tc / n)

    ax1.bar(x, succ_pct, width=0.66, label="Succeeded", color="#1b9e77", zorder=2)
    ax1.bar(x, coll_pct, width=0.66, bottom=succ_pct, label="Collided", color="#d95f02", zorder=2)
    ax1.bar(
        x,
        to_pct,
        width=0.66,
        bottom=np.array(succ_pct) + np.array(coll_pct),
        label="Timeout / Aborted",
        color="#9ca3af",
        zorder=2,
    )

    # Direct counts and percentages inside stacked bars
    for xi, sc, sp, cc, cp in zip(x, succ_cnt, succ_pct, coll_cnt, coll_pct):
        if sp >= 12.0:
            ax1.text(
                xi,
                0.5 * sp,
                f"{sc} ({sp:.0f}%)",
                ha="center",
                va="center",
                fontsize=9.0,
                fontweight="bold",
                color="white",
                zorder=4,
            )
        if cp >= 12.0:
            ax1.text(
                xi,
                sp + 0.5 * cp,
                f"{cc}",
                ha="center",
                va="center",
                fontsize=9.5,
                fontweight="bold",
                color="white",
                zorder=4,
            )

    if "autotunempc_cbf_gt" in arms:
        div_x = arms.index("autotunempc_cbf_gt") - 0.5
        ax1.axvline(div_x, color="#111827", linestyle=":", linewidth=1.35, zorder=3)
        ax1.text(
            div_x - 0.12,
            105.5,
            "Real Sensors | Sim Oracle",
            ha="center",
            va="center",
            fontsize=9.5,
            fontweight="bold",
            color="#1f2937",
            bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor="#6b7280", alpha=0.95, linewidth=0.85),
            zorder=5,
        )
        ax2.axvline(div_x, color="#111827", linestyle=":", linewidth=1.15, alpha=0.7, zorder=2)

    short_labels = {
        "autotunempc_cbf_tracker": "AutoTuneMPC\n+ Tracker\n(T2)",
        "autotunempc_scan_only": "AutoTuneMPC\nScan-Only\n(T1)",
        "mppi": "Stock MPPI\n(T1)",
        "rpp": "Stock RPP\n(T1)",
        "autotunempc_cbf_gt": "AutoTuneMPC\n+ GT Oracle\n(T3)",
    }
    ax1.set_xticks(x)
    ax1.set_xticklabels([short_labels[a] for a in arms], fontsize=9.5)
    ax1.set_yticks([0, 20, 40, 60, 80, 100])
    ax1.tick_params(axis="y", labelsize=9.5)
    ax1.set_ylabel("Trial Outcome (%)", fontsize=10.5)
    ax1.set_xlim(-0.55, 4.65)
    ax1.set_ylim(0, 123)
    ax1.set_title("Outcome Breakdown (Tier 1/2 vs. Segregated Tier 3)", fontsize=10.5)
    ax1.legend(loc="upper center", ncol=3, fontsize=9.5, frameon=True)
    ax1.grid(axis="y", linestyle="--", alpha=0.35)

    clr_data = []
    for arm in arms:
        vals = [
            float(r["min_clearance_dyn_m"])
            for r in rows
            if r["controller"] == arm and r.get("min_clearance_dyn_m") is not None
        ]
        clr_data.append(vals if vals else [0.0])

    bp = ax2.boxplot(clr_data, positions=x, widths=0.45, patch_artist=True, showfliers=False)
    for patch, arm in zip(bp["boxes"], arms):
        patch.set_facecolor(ARM_COLORS[arm])
        patch.set_alpha(0.35)
    for xi, vals, arm in zip(x, clr_data, arms):
        jitter = np.linspace(-0.12, 0.12, len(vals)) if len(vals) > 1 else np.array([0.0])
        ax2.scatter(xi + jitter, vals, s=18, color=ARM_COLORS[arm], alpha=0.82, zorder=3)

    ax2.axhline(0.0, color="#dc2626", linestyle="--", linewidth=1.15, label="Collision (0 m)")
    ax2.annotate(
        "Fail-fast termination at first contact (d_dyn ≤ 0 m)",
        xy=(2.0, -0.008),
        xytext=(1.95, -0.068),
        ha="center",
        va="center",
        fontsize=9.5,
        fontweight="bold",
        color="#991b1b",
        bbox=dict(boxstyle="round,pad=0.22", facecolor="#fef2f2", edgecolor="#dc2626", linewidth=0.85),
        arrowprops=dict(arrowstyle="->", color="#dc2626", lw=0.95),
        zorder=5,
    )
    ax2.set_xticks(x)
    ax2.set_xticklabels([short_labels[a] for a in arms], fontsize=9.5)
    ax2.tick_params(axis="y", labelsize=9.5)
    ax2.set_ylim(-0.105, 0.70)
    ax2.set_ylabel("Min Oriented-Box Clearance to Dynamic Obs (m)", fontsize=10)
    ax2.set_title("Minimum Dynamic Clearance Distribution", fontsize=10.5)
    ax2.grid(axis="y", linestyle="--", alpha=0.35)
    ax2.legend(loc="upper right", fontsize=9.5, frameon=True)

    fig.tight_layout()
    fig.savefig(out_path)
    plt.close(fig)


def plot_fig3_strobe_and_signals(trace_path: Path, out_path: Path) -> None:
    tr = json.loads(trace_path.read_text(encoding="utf-8"))
    samples = tr["samples"]
    if not samples:
        return

    fig = plt.figure(figsize=(11.8, 7.0), dpi=220)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.35, 1.0], hspace=0.36, wspace=0.24)
    ax_xy = fig.add_subplot(gs[0, :])
    ax_vw = fig.add_subplot(gs[1, 0])
    ax_dt = fig.add_subplot(gs[1, 1])

    _draw_walls(ax_xy, tr["walls"])
    xs = [s["rx"] for s in samples]
    ys = [s["ry"] for s in samples]
    t_end = float(samples[-1]["t"])
    cmap = plt.cm.viridis
    norm = mcolors.Normalize(vmin=0.0, vmax=max(1.0, t_end))

    ax_xy.plot(xs, ys, color="#0f766e", linewidth=1.9, alpha=0.80, zorder=3)

    # Synchronized strobe indices: uniform stride + exact anchor timestamps (6.2s, 8.4s, 14.0s).
    anchor_times = [6.2, 8.4, 14.0]
    anchor_indices = [min(range(len(samples)), key=lambda i: abs(samples[i]["t"] - at)) for at in anchor_times]
    stride = max(1, len(samples) // 15)
    strobe_indices = sorted(
        set(anchor_indices)
        | {
            idx
            for idx in range(0, len(samples), stride)
            if all(abs(samples[idx]["t"] - samples[a_idx]["t"]) > 0.45 for a_idx in anchor_indices)
        }
    )

    for idx in strobe_indices:
        s = samples[idx]
        rgba = cmap(norm(float(s["t"])))
        is_anchor = idx in anchor_indices
        poly = patches.Polygon(
            _jackal_poly(s["rx"], s["ry"], s["ryaw"], tr["jackal_hx"], tr["jackal_hy"]),
            closed=True,
            facecolor=rgba,
            edgecolor="#0f172a",
            alpha=0.86 if is_anchor else 0.64,
            linewidth=1.25 if is_anchor else 0.75,
            zorder=4.5 if is_anchor else 4.0,
        )
        ax_xy.add_patch(poly)
        for obs in s["obstacles"]:
            circ = patches.Circle(
                (obs[0], obs[1]),
                tr["obstacle_radius_m"],
                facecolor=rgba,
                edgecolor="#1e293b",
                linestyle="--" if not is_anchor else "-",
                alpha=0.78 if is_anchor else 0.52,
                linewidth=1.1 if is_anchor else 0.75,
                zorder=3.8 if is_anchor else 3.4,
            )
            ax_xy.add_patch(circ)

    ax_xy.scatter(
        [tr["goal"][0]],
        [tr["goal"][1]],
        marker="*",
        s=175,
        color="#f59e0b",
        edgecolor="#111827",
        linewidth=0.9,
        zorder=6,
    )

    # Synchronized callouts placed in completely open hallway floor regions.
    callout_specs = [
        (6.2, "t=6.2s Yield (v=0)", (1.15, -1.05)),
        (8.4, "t=8.4s Cross #1", (1.65, 1.08)),
        (14.0, "t=14.0s Cross #2", (4.98, 1.08)),
    ]
    for target_t, label_txt, text_xy in callout_specs:
        s_ref = min(samples, key=lambda s: abs(s["t"] - target_t))
        c_hex = mcolors.to_hex(cmap(norm(float(s_ref["t"]))))
        ax_xy.annotate(
            label_txt,
            xy=(s_ref["rx"], s_ref["ry"]),
            xytext=text_xy,
            ha="center",
            va="center",
            fontsize=8.8,
            fontweight="bold",
            color="#0f172a",
            bbox=dict(boxstyle="round,pad=0.22", facecolor="white", edgecolor=c_hex, linewidth=1.35, alpha=0.95),
            arrowprops=dict(arrowstyle="->", color="#0f172a", lw=1.0, shrinkA=2, shrinkB=4),
            zorder=7,
        )

    sm = plt.cm.ScalarMappable(cmap=cmap, norm=norm)
    sm.set_array([])
    cbar = fig.colorbar(sm, ax=ax_xy, pad=0.015, fraction=0.022)
    cbar.set_label("Sim Time (s)", fontsize=9.5)
    cbar.ax.tick_params(labelsize=9)

    legend_handles = [
        Line2D([0], [0], color="#0f766e", lw=2.0, label="Jackal trajectory"),
        patches.Patch(facecolor=cmap(0.60), edgecolor="#0f172a", linewidth=0.9, alpha=0.78, label="Jackal footprint (by Sim Time)"),
        Line2D(
            [0],
            [0],
            marker="o",
            linestyle="none",
            markersize=8.5,
            markerfacecolor=cmap(0.60),
            markeredgecolor="#1e293b",
            markeredgewidth=0.9,
            alpha=0.78,
            label=f"Dynamic obstacles (r={tr['obstacle_radius_m']:.2f} m)",
        ),
        Line2D([0], [0], marker="*", linestyle="none", markersize=11, markerfacecolor="#f59e0b", markeredgecolor="#111827", label="Goal"),
    ]
    ax_xy.set_aspect("equal", adjustable="box")
    ax_xy.set_title(
        f"Time-Synchronized Footprint Strobe — {tr['scenario']} (seed {tr['seed']}, {tr['controller']}, status={tr['status']})",
        fontsize=10.5,
        pad=26,
    )
    ax_xy.legend(
        handles=legend_handles,
        loc="lower center",
        bbox_to_anchor=(0.5, 1.01),
        ncol=4,
        fontsize=8.8,
        frameon=True,
        framealpha=0.95,
    )
    ax_xy.set_xlabel("x (m)", fontsize=9.5)
    ax_xy.set_ylabel("y (m)", fontsize=9.5)
    ax_xy.tick_params(labelsize=9)
    ax_xy.grid(True, linestyle="--", alpha=0.3)

    ts = [s["t"] for s in samples]
    vs = [s["v"] for s in samples]
    ws = [s["w"] for s in samples]
    ax_vw.plot(ts, vs, color="#1b9e77", linewidth=1.7, label="v cmd (m/s)")
    ax_vw.plot(ts, ws, color="#386cb0", linewidth=1.35, alpha=0.88, label="w cmd (rad/s)")
    ax_vw.axhline(0.50, color="#065f46", linestyle=":", linewidth=1.15, label="0.50 m/s speed cap")
    ax_vw.text(16.6, 0.58, "0.50 m/s cap", fontsize=8.5, color="#065f46", fontweight="bold", ha="center")
    ax_vw.set_ylim(-1.42, 1.25)
    ax_vw.set_xlabel("Sim Time (s)", fontsize=9.5)
    ax_vw.set_ylabel("Velocity Command", fontsize=9.5)
    ax_vw.set_title("Commanded Linear & Angular Velocity", fontsize=10)
    ax_vw.tick_params(labelsize=9)
    ax_vw.grid(True, linestyle="--", alpha=0.3)
    ax_vw.legend(loc="lower right", fontsize=8.6, frameon=True)

    d_dyn = [s["d_dyn"] for s in samples]
    ttc_clipped = [min(5.0, float(s["ttc"])) if s["ttc"] is not None else 5.0 for s in samples]
    ttc_active = [s["ttc"] is not None for s in samples]

    ax_ttc = ax_dt.twinx()
    l1 = ax_dt.plot(ts, d_dyn, color="#d95f02", linewidth=1.75, label="d_dyn clearance (m)", zorder=4)
    ax_dt.axhline(0.0, color="#dc2626", linestyle=":", linewidth=1.15, zorder=3)
    ax_dt.text(0.3, 0.08, "0 m collision line", fontsize=8.4, color="#dc2626", fontweight="bold", ha="left")

    band = ax_ttc.fill_between(
        ts,
        0.0,
        5.5,
        where=ttc_active,
        color="#7570b3",
        alpha=0.14,
        label="Active collision-course window",
        zorder=1,
    )
    l2 = ax_ttc.plot(
        ts,
        ttc_clipped,
        color="#7570b3",
        linewidth=1.45,
        linestyle="--",
        label="TTC (s, clipped at 5.0 s when ∞)",
        zorder=3,
    )
    ax_ttc.axhline(1.0, color="#6d28d9", linestyle=":", linewidth=1.05, alpha=0.8, zorder=2)
    ax_ttc.text(0.3, 1.12, "1.0 s TTC ref", fontsize=8.4, color="#5b21b6", fontweight="bold", ha="left")

    # Align y=0 horizontally across both axes (-0.20..3.25 vs -0.333..5.417).
    ax_dt.set_ylim(-0.20, 3.25)
    ax_ttc.set_ylim(-0.3333, 5.4167)
    ax_ttc.set_yticks([0, 1, 2, 3, 4, 5])
    ax_ttc.set_yticklabels(["0", "1", "2", "3", "4", "≥5 (∞)"])

    ax_dt.set_xlabel("Sim Time (s)", fontsize=9.5)
    ax_dt.set_ylabel("Dynamic Clearance d_dyn (m)", fontsize=9.5, color="#b45309")
    ax_ttc.set_ylabel("Exact Ray-Disk TTC (s, clipped at 5 s)", fontsize=9.5, color="#5b21b6")
    ax_dt.tick_params(axis="y", labelcolor="#b45309", labelsize=9)
    ax_dt.tick_params(axis="x", labelsize=9)
    ax_ttc.tick_params(axis="y", labelcolor="#5b21b6", labelsize=9)
    ax_dt.set_title("Dynamic Clearance & Exact Ray-Disk TTC", fontsize=10)
    ax_dt.grid(True, linestyle="--", alpha=0.3)

    comb_handles = l1 + l2 + [band]
    comb_labels = [h.get_label() for h in comb_handles]
    ax_dt.legend(comb_handles, comb_labels, loc="upper right", bbox_to_anchor=(0.985, 0.90), fontsize=8.3, frameon=True, framealpha=0.95)

    fig.savefig(out_path, bbox_inches="tight")
    plt.close(fig)


def render_split_2x2_mp4(
    traces_dir: Path,
    scenario: str,
    seed: int,
    out_mp4: Path,
    fps: int = 20,
    hold_sec: float = 2.0,
    frames_dir: Path | None = None,
    in_dir: Path | None = None,
) -> bool:
    panels = [
        ("autotunempc_cbf_tracker", "AutoTuneMPC + Tracker (Tier 2)"),
        ("autotunempc_scan_only", "AutoTuneMPC Scan-Only (Tier 1)"),
        ("mppi", "Stock Nav2 MPPI (Tier 1)"),
        ("rpp", "Stock Nav2 RPP (Tier 1)"),
    ]
    loaded: list[tuple[str, str, dict[str, Any], str]] = []
    meta_root = in_dir if in_dir is not None else traces_dir.parent
    for arm, title in panels:
        p = traces_dir / f"{arm}_{scenario}_s{seed}_trace.json"
        if not p.is_file():
            return False
        cpu_str = "Trial CPU n/a"
        meta_p = meta_root / f"{arm}_{scenario}_s{seed}.json"
        if meta_p.is_file():
            try:
                meta = json.loads(meta_p.read_text(encoding="utf-8"))
                c_ctrl = meta.get("cpu_controller_pct")
                c_trk = meta.get("cpu_tracker_pct") or 0.0
                c_tot = meta.get("cpu_total_pct")
                if c_ctrl is not None and c_tot is not None:
                    if arm == "autotunempc_cbf_tracker":
                        cpu_str = f"Trial CPU {c_ctrl:.1f}+{c_trk:.1f}={c_tot:.1f}%"
                    else:
                        cpu_str = f"Trial CPU {c_tot:.1f}%"
            except Exception:
                pass
        loaded.append((arm, title, json.loads(p.read_text(encoding="utf-8")), cpu_str))

    t_max = max((tr["samples"][-1]["t"] for _, _, tr, _ in loaded if tr["samples"]), default=10.0)
    # Compute shared axis bounds from walls.
    walls0 = loaded[0][2]["walls"]
    xmin = min(w["cx"] - 0.5 * w["sx"] for w in walls0) - 0.3
    xmax = max(w["cx"] + 0.5 * w["sx"] for w in walls0) + 0.3
    ymin = min(w["cy"] - 0.5 * w["sy"] for w in walls0) - 0.3
    ymax = max(w["cy"] + 0.5 * w["sy"] for w in walls0) + 0.3

    ffmpeg = shutil.which("ffmpeg")
    if ffmpeg is None and frames_dir is None:
        print("ffmpeg not available in PATH; skipping MP4 render (pass --frames-dir to export PNG frames)")
        return False

    keep_frames = frames_dir is not None
    if frames_dir is not None:
        tmp_dir = frames_dir
        tmp_dir.mkdir(parents=True, exist_ok=True)
    else:
        tmp_dir = Path(tempfile.mkdtemp(prefix="mp4_frames_"))
    try:
        n_play_frames = max(1, int(math.ceil(t_max * fps)) + 1)
        n_hold_frames = max(0, int(round(hold_sec * fps)))
        for fi in range(n_play_frames):
            t_cur = fi / fps
            t_disp = min(t_cur, t_max)
            fig, axes = plt.subplots(2, 2, figsize=(11.4, 6.8), dpi=120)
            fig.suptitle(
                f"{scenario} (seed {seed}) — Synchronized 2x2 Replay | t = {t_disp:5.2f} s",
                fontsize=11.5,
                fontweight="bold",
            )
            for ax, (arm, title, tr, cpu_str) in zip(axes.flat, loaded):
                _draw_walls(ax, tr["walls"])
                samps = tr["samples"]
                idx = 0
                for j, smp in enumerate(samps):
                    if smp["t"] <= t_cur:
                        idx = j
                    else:
                        break
                smp = samps[idx]
                trail_x = [q["rx"] for q in samps[: idx + 1]]
                trail_y = [q["ry"] for q in samps[: idx + 1]]
                ax.plot(trail_x, trail_y, color=ARM_COLORS[arm], linewidth=1.6, alpha=0.85, zorder=3)

                ended = t_cur >= samps[-1]["t"]
                status = str(tr.get("status", ""))
                body_color = "#dc2626" if (ended and status == "collided") else ARM_COLORS[arm]
                poly = patches.Polygon(
                    _jackal_poly(smp["rx"], smp["ry"], smp["ryaw"], tr["jackal_hx"], tr["jackal_hy"]),
                    closed=True,
                    facecolor=body_color,
                    edgecolor="#111827",
                    linewidth=1.0,
                    zorder=5,
                )
                ax.add_patch(poly)

                for oi, obs in enumerate(smp["obstacles"]):
                    circ = patches.Circle(
                        (obs[0], obs[1]),
                        tr["obstacle_radius_m"],
                        facecolor="#ef4444" if oi < 2 else "#2563eb",
                        edgecolor="#111827",
                        linewidth=0.8,
                        zorder=4,
                    )
                    ax.add_patch(circ)
                    if math.hypot(obs[2], obs[3]) > 0.05:
                        ax.arrow(
                            obs[0],
                            obs[1],
                            0.5 * obs[2],
                            0.5 * obs[3],
                            head_width=0.10,
                            head_length=0.12,
                            fc="#111827",
                            ec="#111827",
                            zorder=6,
                        )

                ax.scatter([tr["goal"][0]], [tr["goal"][1]], marker="*", s=110, color="#f59e0b", edgecolor="k", zorder=6)
                ax.set_xlim(xmin, xmax)
                ax.set_ylim(ymin, ymax)
                ax.set_aspect("equal", adjustable="box")
                ttc_s = "inf" if smp["ttc"] is None else f"{smp['ttc']:.2f}s"
                ax.set_title(
                    f"{title}  |  {cpu_str}\nd_dyn={smp['d_dyn']:.2f}m  TTC={ttc_s}  v={smp['v']:.2f}m/s",
                    fontsize=8.6,
                )
                ax.grid(True, linestyle="--", alpha=0.25)

                # Crisp status border + bottom-right status pill clear of all walls/alcoves/obstacles.
                if ended:
                    if status == "collided":
                        for sp in ax.spines.values():
                            sp.set_edgecolor("#dc2626")
                            sp.set_linewidth(3.2)
                        ax.text(
                            0.82,
                            0.27,
                            "[COLLIDED]",
                            transform=ax.transAxes,
                            ha="center",
                            va="center",
                            fontsize=10.5,
                            fontweight="bold",
                            color="white",
                            bbox=dict(boxstyle="round,pad=0.30", facecolor="#dc2626", edgecolor="#7f1d1d", alpha=0.88, linewidth=1.3),
                            zorder=10,
                        )
                    elif status == "succeeded":
                        for sp in ax.spines.values():
                            sp.set_edgecolor("#16a34a")
                            sp.set_linewidth(2.6)
                        ax.text(
                            0.82,
                            0.27,
                            "[SUCCEEDED]",
                            transform=ax.transAxes,
                            ha="center",
                            va="center",
                            fontsize=10.5,
                            fontweight="bold",
                            color="white",
                            bbox=dict(boxstyle="round,pad=0.30", facecolor="#16a34a", edgecolor="#14532d", alpha=0.90, linewidth=1.2),
                            zorder=10,
                        )
                    else:
                        for sp in ax.spines.values():
                            sp.set_edgecolor("#d97706")
                            sp.set_linewidth(2.4)
                        ax.text(
                            0.82,
                            0.27,
                            f"[{status.upper() or 'ENDED'}]",
                            transform=ax.transAxes,
                            ha="center",
                            va="center",
                            fontsize=10.0,
                            fontweight="bold",
                            color="white",
                            bbox=dict(boxstyle="round,pad=0.28", facecolor="#d97706", edgecolor="#78350f", alpha=0.86, linewidth=1.2),
                            zorder=10,
                        )

            fig.tight_layout(rect=[0, 0, 1, 0.94])
            fig.savefig(tmp_dir / f"frame_{fi:04d}.png")
            plt.close(fig)

        # Append 2.0 s (40-frame) freeze-frame hold on the final frame.
        last_frame = tmp_dir / f"frame_{n_play_frames - 1:04d}.png"
        for hi in range(n_hold_frames):
            shutil.copyfile(last_frame, tmp_dir / f"frame_{n_play_frames + hi:04d}.png")

        if ffmpeg is None:
            print(f"Exported {n_play_frames + n_hold_frames} PNG frames to {tmp_dir}; encode with host ffmpeg.")
            return False

        out_mp4.parent.mkdir(parents=True, exist_ok=True)
        subprocess.check_call(
            [
                ffmpeg,
                "-y",
                "-framerate",
                str(fps),
                "-i",
                str(tmp_dir / "frame_%04d.png"),
                "-vf",
                "pad=ceil(iw/2)*2:ceil(ih/2)*2",
                "-c:v",
                "libx264",
                "-pix_fmt",
                "yuv420p",
                "-crf",
                "20",
                str(out_mp4),
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        return True
    finally:
        if not keep_frames:
            shutil.rmtree(tmp_dir, ignore_errors=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--in-dir", type=Path, default=BENCH_ROOT / "results" / "dynamic_jazzy_release")
    parser.add_argument("--out-dir", type=Path, default=BENCH_ROOT / "results" / "dynamic_jazzy_release" / "figures")
    parser.add_argument("--scenario", default="perpendicular_crossing")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--fps", type=int, default=20)
    parser.add_argument("--hold-sec", type=float, default=2.0)
    parser.add_argument("--skip-mp4", action="store_true", help="Re-render PNG figures only without re-encoding MP4")
    parser.add_argument("--frames-dir", type=Path, default=None, help="Optional directory to persist rendered 2x2 MP4 PNG frames")
    args = parser.parse_args()

    rows = _load_trials(args.in_dir)
    if not rows:
        raise SystemExit(f"No trial JSONs found in {args.in_dir}")
    args.out_dir.mkdir(parents=True, exist_ok=True)

    plot_fig1_pareto(rows, args.out_dir / "fig1_pareto_success_vs_cpu.png")
    plot_fig2_outcomes_and_clearance(rows, args.out_dir / "fig2_outcomes_and_clearance.png")

    traces_dir = args.in_dir / "traces"
    strobe_trace = traces_dir / f"autotunempc_cbf_tracker_{args.scenario}_s{args.seed}_trace.json"
    if not strobe_trace.is_file():
        avail = sorted(traces_dir.glob("*_trace.json"))
        strobe_trace = avail[0] if avail else strobe_trace
    if strobe_trace.is_file():
        plot_fig3_strobe_and_signals(strobe_trace, args.out_dir / "fig3_strobe_and_signals.png")

    mp4_ok = False
    if not args.skip_mp4:
        mp4_ok = render_split_2x2_mp4(
            traces_dir,
            args.scenario,
            args.seed,
            args.out_dir / "demo_split_2x2.mp4",
            fps=args.fps,
            hold_sec=args.hold_sec,
            frames_dir=args.frames_dir,
            in_dir=args.in_dir,
        )
    print(
        json.dumps(
            {
                "out_dir": str(args.out_dir),
                "trials_loaded": len(rows),
                "mp4_rendered": mp4_ok,
                "frames_dir": str(args.frames_dir) if args.frames_dir else None,
            },
            indent=2,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
