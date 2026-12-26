#!/usr/bin/env python3
"""Headless Suite 2 runner: BARN Challenge on ROS 2 Jazzy.

SIMULATION ONLY. Wires bench Nav2 YAMLs into BARN_runner via setup_path
without modifying BARN scoring or physics.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

BENCH_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BENCH_ROOT / "runners"))

from metrics import (  # noqa: E402
    CpuSampler,
    RisingEdgeCounter,
    engine_commit,
    summarize_solve_ms,
    write_trial,
)

IMAGE = os.environ.get("JAZZY_IMAGE", "autotunempc-nav2-bench:jazzy-barn")
CONTROLLERS = ("autotunempc", "mppi", "rpp")
CONFIG = {
    "autotunempc": BENCH_ROOT / "configs" / "barn" / "nav2_autotunempc.yaml",
    "mppi": BENCH_ROOT / "configs" / "barn" / "nav2_mppi.yaml",
    "rpp": BENCH_ROOT / "configs" / "barn" / "nav2_rpp.yaml",
}
SMOKE_WORLDS = (0, 60, 120, 180, 240)
TIMEOUT_S = 100.0
PLATFORM_SPEED_LIMIT = 0.5


def _in_container() -> bool:
    return Path("/.dockerenv").exists() or os.environ.get("BENCH_INSIDE") == "1"


def _docker_reexec(argv: list[str]) -> int:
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
        f"ENGINE_COMMIT={engine_commit(BENCH_ROOT)}",
        "-v",
        f"{BENCH_ROOT}:/bench",
        "-w",
        "/bench",
        IMAGE,
        "bash",
        "-lc",
        "source /opt/ros/jazzy/setup.bash && "
        "source /opt/barn_ws/install/setup.bash && "
        "if [ -f /bench/ws/jazzy/install/setup.bash ]; then source /bench/ws/jazzy/install/setup.bash; fi && "
        "python3 /bench/runners/run_barn_jazzy.py --inside "
        + " ".join(argv),
    ]
    print("docker:", " ".join(cmd), flush=True)
    return subprocess.call(cmd)


def _ensure_plugin_built() -> None:
    ws = BENCH_ROOT / "ws" / "jazzy"
    marker = ws / "install" / "autotunempc_cpp_controller" / "share" / "autotunempc_cpp_controller"
    if marker.exists():
        return
    pkg_dir = BENCH_ROOT / "vendor" / "barn_jackal_v1.5.0"
    if not pkg_dir.exists():
        pkg_dir = BENCH_ROOT / "exported" / "barn_jackal"
    if not pkg_dir.exists():
        raise SystemExit("missing vendor/barn_jackal_v1.5.0; cannot build autotunempc_cpp_controller")
    subprocess.check_call(
        ["bash", str(BENCH_ROOT / "scripts" / "compile_plugin.sh"), str(pkg_dir), str(ws)]
    )


def _prepare_setup(controller: str) -> Path:
    setup = Path(tempfile.mkdtemp(prefix=f"barn_{controller}_"))
    upstream_robot = Path("/opt/barn_ws/src/The-Barn-Challenge-Ros2/jackal_helper/config/robot.yaml")
    robot_src = upstream_robot if upstream_robot.is_file() else (BENCH_ROOT / "configs" / "barn" / "robot.yaml")
    shutil.copy2(robot_src, setup / "robot.yaml")
    shutil.copy2(CONFIG[controller], setup / "nav2.yaml")
    return setup


def _killpg(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except Exception:
        proc.terminate()
    try:
        proc.wait(timeout=10)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            proc.kill()


def _run_trial(controller: str, world_idx: int, trial: int, out_dir: Path) -> dict:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Bool, String

    subprocess.call(["pkill", "-9", "-f", "gz sim"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    subprocess.call(["pkill", "-9", "-f", "controller_server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for shm in Path("/dev/shm").glob("*fastrtps*"):
        try:
            shm.unlink()
        except Exception:
            pass
    time.sleep(1.0)
    setup = _prepare_setup(controller)
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = env.get("ROS_DOMAIN_ID", "43")
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
    env["GZ_SIM_HEADLESS_RENDERING"] = "1"
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["QT_QPA_PLATFORM"] = "offscreen"
    log_dir = out_dir / "logs" / f"{controller}_w{world_idx}_t{trial}"
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / "barn.log"
    out_file = f"{controller}_w{world_idx}_t{trial}.txt"
    cmd = [
        "ros2",
        "launch",
        str(BENCH_ROOT / "launch" / "barn_controller.launch.py"),
        f"world_idx:={world_idx}",
        f"setup_path:={setup}",
        "gui:=false",
        f"timeout:={int(TIMEOUT_S)}",
        f"out_file:={out_file}",
    ]
    overlay = BENCH_ROOT / "ws" / "jazzy" / "install" / "setup.bash"
    source = "source /opt/ros/jazzy/setup.bash && source /opt/barn_ws/install/setup.bash"
    if overlay.is_file():
        source += f" && source {overlay}"
    wrapped = ["bash", "-lc", source + " && exec xvfb-run -a " + " ".join(cmd)]
    fh = log_path.open("w", encoding="utf-8")
    proc = subprocess.Popen(
        wrapped,
        stdout=fh,
        stderr=subprocess.STDOUT,
        env=env,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    node = Node("suite2_metrics")
    collisions = RisingEdgeCounter()
    solve_samples: list[float] = []

    def on_touch(msg: Bool) -> None:
        collisions.update(bool(msg.data))

    def on_health(msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        if "solve_ms" in payload:
            solve_samples.append(float(payload["solve_ms"]))

    node.create_subscription(Bool, "/robot/touched", on_touch, 10)
    node.create_subscription(String, "/mpc/health", on_health, 10)

    cpu = CpuSampler()
    t0 = time.time()
    # Launch + Nav2 bringup + 100 s trial + shutdown margin.
    # BARN itself times out at 100 s of sim time; headless Gazebo can run << 1.0 RTF.
    hard_limit = 900.0
    while proc.poll() is None and (time.time() - t0) < hard_limit:
        rclpy.spin_once(node, timeout_sec=0.1)
        cpu.sample()
    if proc.poll() is None:
        _killpg(proc)
    elapsed_wall = time.time() - t0
    cpu.sample()
    node.destroy_node()
    rclpy.shutdown()
    fh.close()
    shutil.rmtree(setup, ignore_errors=True)

    text = log_path.read_text(encoding="utf-8", errors="replace")
    status = "unknown"
    score = 0.0
    completion = TIMEOUT_S
    timeout = False
    success = False
    m_status = re.search(r"Navigation (succeeded|collided|timeout) with time ([0-9.]+)", text)
    m_score = re.search(r"Navigation metric: ([0-9.]+)", text)
    if m_status:
        status = m_status.group(1)
        completion = float(m_status.group(2))
        timeout = status == "timeout"
        success = status == "succeeded"
    if m_score:
        score = float(m_score.group(1))
    if collisions.events == 0 and status == "collided":
        collisions.events = 1
        collisions.steps = max(collisions.steps, 1)

    notes = []
    if status == "unknown":
        notes.append("BARN runner did not print a terminal status")
        timeout = elapsed_wall >= hard_limit
    notes.append(f"barn_status={status}")

    solve = summarize_solve_ms(solve_samples)
    row = {
        "engine_commit": engine_commit(BENCH_ROOT),
        "suite": "jazzy-barn",
        "world_id": str(world_idx),
        "controller": controller,
        "trial": trial,
        "success": bool(success),
        "collision_events": int(collisions.events),
        "collision_steps": int(collisions.steps),
        "completion_time_s": round(completion, 3),
        "barn_score": round(score, 4),
        "controller_solve_ms_mean": None if solve["mean"] is None else round(solve["mean"], 3),
        "controller_solve_ms_p95": None if solve["p95"] is None else round(solve["p95"], 3),
        "controller_solve_ms_max": None if solve["max"] is None else round(solve["max"], 3),
        "controller_server_cpu_pct": None if cpu.mean() is None else round(cpu.mean(), 2),
        "timeout": bool(timeout),
        "environment": "SIMULATION",
        "recoveries": 0,
        "controller_exceptions": 0,
        "platform_speed_limit_mps": PLATFORM_SPEED_LIMIT,
        "notes": "; ".join(notes),
    }
    write_trial(out_dir, row)
    print(json.dumps(row), flush=True)
    return row


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inside", action="store_true")
    parser.add_argument("--smoke", action="store_true")
    parser.add_argument("--worlds", default="0,60,120,180,240")
    parser.add_argument("--controllers", default="autotunempc,mppi,rpp")
    parser.add_argument("--controller", default="")
    parser.add_argument("--world", type=int, default=-1)
    parser.add_argument("--out", type=Path, default=BENCH_ROOT / "results" / "raw" / "barn")
    args = parser.parse_args()

    worlds = list(SMOKE_WORLDS) if args.smoke else [int(x) for x in args.worlds.split(",") if x]
    controllers = [c.strip() for c in args.controllers.split(",") if c.strip()]

    if not args.inside and not _in_container():
        args.out.mkdir(parents=True, exist_ok=True)
        csv_path = args.out / "trials.csv"
        if csv_path.exists():
            csv_path.unlink()
        rc = 0
        for controller in controllers:
            for world_idx in worlds:
                print(f"SIMULATION Suite 2 {controller} world {world_idx}", flush=True)
                forwarded = [
                    "--controller",
                    controller,
                    "--world",
                    str(world_idx),
                    "--out",
                    "/bench/results/raw/barn",
                ]
                rc = max(rc, _docker_reexec(forwarded))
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
        return rc

    _ensure_plugin_built()
    args.out.mkdir(parents=True, exist_ok=True)
    if args.controller and args.world >= 0:
        print(f"SIMULATION Suite 2 {args.controller} world {args.world}", flush=True)
        _run_trial(args.controller, args.world, 1, args.out)
        return 0

    csv_path = args.out / "trials.csv"
    if csv_path.exists():
        csv_path.unlink()
    rows = []
    for controller in controllers:
        for world_idx in worlds:
            print(f"SIMULATION Suite 2 {controller} world {world_idx}", flush=True)
            rows.append(_run_trial(controller, world_idx, 1, args.out))
    (args.out / "summary.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
