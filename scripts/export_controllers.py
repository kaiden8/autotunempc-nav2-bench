#!/usr/bin/env python3
"""Maintainer-only helper to export fresh AutoTuneMPC Nav2 packages from an engine checkout.

NOTE (MAINTAINER-ONLY):
  Standalone benchmark users do NOT need or run this script. The locked v1.5.0
  (`70b0d17f975666e3e06c91a895cb0434743889b6`) Clearpath Jackal C++20 Nav2 plugin
  is already vendored under `vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller`
  and compiles directly via `bash scripts/compile_plugin.sh`.

  Maintainers regenerating exports from a private engine checkout must explicitly
  set `GENERAL_MPC_ENGINE=/path/to/general-mpc-engine`.
"""

from __future__ import annotations

import argparse
import io
import json
import os
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np

BENCH_ROOT = Path(__file__).resolve().parents[1]


def _resolve_engine_root() -> Path:
    raw = os.environ.get("GENERAL_MPC_ENGINE", "").strip()
    if not raw:
        raise SystemExit(
            "GENERAL_MPC_ENGINE environment variable is required to run maintainer-only "
            "export_controllers.py.\nStandalone benchmark users should compile the vendored "
            "package directly with: bash scripts/compile_plugin.sh"
        )
    return Path(raw).expanduser().resolve()


def _git_sha(repo: Path) -> str:
    proc = subprocess.run(
        ["git", "-C", str(repo), "rev-parse", "HEAD"],
        check=True,
        capture_output=True,
        text=True,
    )
    return proc.stdout.strip()


def _ensure_engine_on_path(engine_root: Path) -> None:
    src_dir = engine_root / "src"
    if not src_dir.is_dir():
        raise SystemExit(f"engine src not found: {src_dir}")
    src = str(src_dir)
    if src not in sys.path:
        sys.path.insert(0, src)


def _suite1_model():
    from core.dynamics import BoundSet, UnicycleAccelModel
    from core.hardware_presets import HARDWARE_PRESETS

    spec = HARDWARE_PRESETS["turtlebot4"]
    sys = spec["system"]
    bounds = BoundSet(
        state_min=np.asarray(sys["x_min"], dtype=float),
        state_max=np.asarray(sys["x_max"], dtype=float),
        input_min=np.asarray(sys["u_min"], dtype=float),
        input_max=np.asarray(sys["u_max"], dtype=float),
        slew_min=np.asarray(sys["du_min"], dtype=float),
        slew_max=np.asarray(sys["du_max"], dtype=float),
    )
    model = UnicycleAccelModel(dt=float(sys["parameters"]["dt"]), horizon=int(sys["N"]), bounds=bounds)
    model.plant_name = "unicycle_accel"
    weights = spec["default_weights"]
    bench = spec["benchmark"]
    return model, weights, bench, spec


def _suite2_model():
    """Jackal ICR skid-steer with BARN footprint radius and 0.5 m/s Nav2 speed cap."""
    from core.dynamics import BoundSet, IcrSkidSteerModel
    from core.hardware_presets import HARDWARE_PRESETS

    spec = HARDWARE_PRESETS["clearpath_jackal"]
    # BARN Nav2 example and protocol both cap commanded speed at 0.5 m/s.
    vmax = 0.5
    wmax = 1.9
    bounds = BoundSet(
        state_min=np.array([-30.0, -30.0, -6.2831853], dtype=float),
        state_max=np.array([30.0, 30.0, 6.2831853], dtype=float),
        input_min=np.array([-0.35, -wmax], dtype=float),
        input_max=np.array([vmax, wmax], dtype=float),
        slew_min=np.array([-0.35, -0.55], dtype=float),
        slew_max=np.array([0.35, 0.55], dtype=float),
    )
    model = IcrSkidSteerModel(
        dt=0.05,
        slip=float(spec["system"]["parameters"]["slip"]),
        horizon=30,
        bounds=bounds,
    )
    model.plant_name = "icr_skid_steer"
    # BARN skid-steer smoothness: raise yaw-rate and yaw-slew costs vs stock Jackal.
    weights = {
        "Q": spec["default_weights"]["Q"],
        "R": [[0.08, 0.0], [0.0, 0.15]],
        "Rd": [[0.10, 0.0], [0.0, 0.20]],
        "Qf": spec["default_weights"]["Qf"],
    }
    bench = spec["benchmark"]
    return model, weights, bench, spec


def _export_one(out_dir: Path, model, weights, bench, extra_meta: dict) -> dict:
    from core.export_cpp import render_ros2_cpp_package

    archive = render_ros2_cpp_package(
        model,
        stage_weight=np.asarray(weights["Q"], dtype=float),
        input_weight=np.asarray(weights["R"], dtype=float),
        slew_weight=np.asarray(weights["Rd"], dtype=float),
        terminal_weight=np.asarray(weights["Qf"], dtype=float),
        x0=np.asarray(bench["x0"][: model.n_state], dtype=float),
        x_ref=np.asarray(
            list(bench["x_ref"][: model.n_state])
            + [0.0] * max(0, model.n_state - len(bench["x_ref"])),
            dtype=float,
        )[: model.n_state],
        u_prev=np.zeros(model.n_input, dtype=float),
        d_hat=np.zeros(model.n_disturbance, dtype=float),
        nonlinear=model.discrete_abc() is None,
        plant_label=type(model).__name__,
        corridor_half_width=float(bench.get("corridor_half_width", 1.5)),
        obstacles=list(bench.get("obstacles") or []),
        nav2_plugin=True,
        acados_source_dir=os.environ.get("ACADOS_SOURCE_DIR") or None,
        robot_radius_m=float(extra_meta["robot_radius_m"]),
    )
    if out_dir.exists():
        shutil.rmtree(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(io.BytesIO(archive)) as zf:
        zf.extractall(out_dir)
    pkg = out_dir / "autotunempc_cpp_controller"
    if not pkg.is_dir():
        # Some exports unpack directly into out_dir.
        pkg = out_dir
    meta = {
        "engine_commit": extra_meta["engine_commit"],
        "suite": extra_meta["suite"],
        "robot": extra_meta["robot"],
        "plant": extra_meta["plant"],
        "robot_radius_m": extra_meta["robot_radius_m"],
        "speed_cap_mps": extra_meta["speed_cap_mps"],
        "environment": "SIMULATION",
        "package_dir": str(pkg),
    }
    (out_dir / "export_meta.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")
    return meta


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("humble", "barn", "all"), default="all")
    parser.add_argument("--out", type=Path, default=BENCH_ROOT / "exported")
    args = parser.parse_args()

    engine_root = _resolve_engine_root()
    _ensure_engine_on_path(engine_root)
    sha = _git_sha(engine_root)
    dirty = subprocess.run(
        ["git", "-C", str(engine_root), "status", "--porcelain"],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    if dirty:
        print(f"WARNING: engine working tree is dirty; exporting files from disk at HEAD {sha}", file=sys.stderr)

    args.out.mkdir(parents=True, exist_ok=True)
    (args.out / "ENGINE_COMMIT").write_text(sha + "\n", encoding="utf-8")

    exported = []
    if args.suite in {"humble", "all"}:
        model, weights, bench, spec = _suite1_model()
        meta = _export_one(
            args.out / "humble_turtlebot",
            model,
            weights,
            bench,
            {
                "engine_commit": sha,
                "suite": "humble-nav2",
                "robot": "turtlebot4",
                "plant": "unicycle_accel",
                "robot_radius_m": float(spec["footprint"]["radius_m"]),
                "speed_cap_mps": float(spec["physical_specs"]["max_linear_speed_mps"]),
            },
        )
        exported.append(meta)
        print(json.dumps(meta, indent=2))

    if args.suite in {"barn", "all"}:
        model, weights, bench, spec = _suite2_model()
        # Circumscribed radius of BARN rectangle [±0.254, ±0.2159].
        barn_radius = float(np.hypot(0.254, 0.2159))
        meta = _export_one(
            args.out / "barn_jackal",
            model,
            weights,
            bench,
            {
                "engine_commit": sha,
                "suite": "jazzy-barn",
                "robot": "clearpath_jackal",
                "plant": "icr_skid_steer",
                "robot_radius_m": barn_radius,
                "speed_cap_mps": 0.5,
            },
        )
        exported.append(meta)
        print(json.dumps(meta, indent=2))

    summary = {"engine_commit": sha, "environment": "SIMULATION", "exports": exported}
    (args.out / "export_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(f"engine_commit={sha}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
