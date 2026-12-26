#!/usr/bin/env python3
"""Headless Suite 1 runner: TurtleBot 4 + Nav2 on ROS 2 Humble.

SIMULATION ONLY. Executes identical waypoint trials for AutoTuneMPC,
untouched MPPI, and untouched RPP.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

BENCH_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BENCH_ROOT / "runners"))

from metrics import (  # noqa: E402
    CpuSampler,
    RisingEdgeCounter,
    engine_commit,
    summarize_solve_ms,
    wait_until,
    write_trial,
)

IMAGE = os.environ.get("HUMBLE_IMAGE", "autotunempc-nav2-bench:humble")
CONTROLLERS = ("autotunempc", "mppi", "rpp")
CONFIG = {
    "autotunempc": BENCH_ROOT / "configs" / "humble" / "nav2_autotunempc.yaml",
    "mppi": BENCH_ROOT / "configs" / "humble" / "nav2_mppi.yaml",
    "rpp": BENCH_ROOT / "configs" / "humble" / "nav2_rpp.yaml",
}
# Identical warehouse waypoint set for every controller.
# Short identical warehouse loop. Headless Fortress + lidar typically runs well below 1.0 RTF.
# Identical waypoint set for every controller. A short warehouse hop keeps
# headless Fortress trials inside the smoke budget when RTF << 1.
WAYPOINTS = (
    (0.70, 0.00, 0.0),
)
WORLD_ID = "warehouse"
TIMEOUT_S = 240.0
PLATFORM_SPEED_LIMIT = 0.26  # TB4 stock velocity_smoother max_velocity[0]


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
        "ROS_DOMAIN_ID=42",
        "-e",
        f"ENGINE_COMMIT={engine_commit(BENCH_ROOT)}",
        "-v",
        f"{BENCH_ROOT}:/bench",
        "-w",
        "/bench",
        IMAGE,
        "bash",
        "-lc",
        "source /opt/ros/humble/setup.bash && "
        "if [ -f /bench/ws/humble/install/setup.bash ]; then source /bench/ws/humble/install/setup.bash; fi && "
        "python3 /bench/runners/run_humble_nav2.py --inside "
        + " ".join(argv),
    ]
    print("docker:", " ".join(cmd), flush=True)
    return subprocess.call(cmd)


def _source_overlay_env() -> dict[str, str]:
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = env.get("ROS_DOMAIN_ID", "42")
    env["IGN_GAZEBO_HEADLESS"] = "1"
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["QT_QPA_PLATFORM"] = "offscreen"
    return env


def _overlay_prefix() -> str:
    overlay = BENCH_ROOT / "ws" / "humble" / "install" / "setup.bash"
    parts = ["source /opt/ros/humble/setup.bash"]
    if overlay.is_file():
        parts.append(f"source {overlay}")
    return " && ".join(parts)


def _popen(cmd: list[str], log_path: Path, env: dict[str, str]) -> subprocess.Popen:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    fh = log_path.open("w", encoding="utf-8")
    wrapped = ["bash", "-lc", _overlay_prefix() + " && exec xvfb-run -a " + " ".join(cmd)]
    return subprocess.Popen(
        wrapped,
        stdout=fh,
        stderr=subprocess.STDOUT,
        env=env,
        preexec_fn=os.setsid,
    )


def _kill(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
    except Exception:
        proc.terminate()
    try:
        proc.wait(timeout=8)
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            proc.kill()


def _cleanup_ros_graph() -> None:
    patterns = (
        "ign gazebo",
        "gz sim",
        "ruby /usr/bin/ign",
        "controller_server",
        "planner_server",
        "bt_navigator",
        "velocity_smoother",
        "lifecycle_manager",
        "amcl",
        "map_server",
        "robot_state_publisher",
        "turtlebot4",
        "ros_gz_bridge",
        "parameter_bridge",
        "Xvfb",
        "xvfb-run",
        "ign gazebo",
        "gzserver",
    )
    for pat in patterns:
        subprocess.call(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    wait_until(lambda: subprocess.call(["pgrep", "-f", "ign gazebo"], stdout=subprocess.DEVNULL) != 0, 10.0)
    for shm in Path("/dev/shm").glob("*fastrtps*"):
        try:
            shm.unlink()
        except Exception:
            pass
    time.sleep(3.0)


def _ensure_plugin_built() -> None:
    ws = BENCH_ROOT / "ws" / "humble"
    marker = ws / "install" / "autotunempc_cpp_controller" / "share" / "autotunempc_cpp_controller"
    if marker.exists():
        return
    export_dir = BENCH_ROOT / "exported" / "humble_turtlebot"
    if not export_dir.exists():
        raise SystemExit("missing exported/humble_turtlebot; run scripts/export_controllers.py")
    subprocess.check_call(
        ["bash", str(BENCH_ROOT / "scripts" / "compile_plugin.sh"), str(export_dir), str(ws)]
    )


def _run_trial(controller: str, trial: int, out_dir: Path) -> dict:
    import rclpy
    from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
    from irobot_create_msgs.msg import HazardDetection, HazardDetectionVector
    from nav2_msgs.action import NavigateThroughPoses
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from std_msgs.msg import String

    _cleanup_ros_graph()
    env = _source_overlay_env()
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
    log_dir = out_dir / "logs" / f"{controller}_t{trial}"
    sim = _popen(
        [
            "ros2",
            "launch",
            str(BENCH_ROOT / "launch" / "suite1_headless.launch.py"),
            "world:=warehouse",
        ],
        log_dir / "sim.log",
        env,
    )
    sim_log = log_dir / "sim.log"
    sim_ready = wait_until(
        lambda: sim_log.is_file()
        and "System Successfully configured" in sim_log.read_text(encoding="utf-8", errors="replace"),
        180.0,
    )
    if not sim_ready:
        print("WARN: Ignition gz_ros2_control did not configure", flush=True)
    time.sleep(20.0)
    map_yaml = "/opt/ros/humble/share/turtlebot4_navigation/maps/warehouse.yaml"
    loc = _popen(
        [
            "ros2",
            "launch",
            "nav2_bringup",
            "localization_launch.py",
            "use_sim_time:=true",
            f"map:={map_yaml}",
            f"params_file:={CONFIG[controller]}",
            "autostart:=true",
        ],
        log_dir / "loc.log",
        env,
    )
    nav = _popen(
        [
            "ros2",
            "launch",
            "nav2_bringup",
            "navigation_launch.py",
            "use_sim_time:=true",
            f"params_file:={CONFIG[controller]}",
            "autostart:=true",
        ],
        log_dir / "nav.log",
        env,
    )

    rclpy.init()
    node = Node("suite1_metrics")
    collisions = RisingEdgeCounter()
    solve_samples: list[float] = []
    exceptions = 0
    recoveries = 0

    def on_hazard(msg: HazardDetectionVector) -> None:
        active = any(int(getattr(d, "type", -1)) == int(HazardDetection.BUMP) for d in msg.detections)
        collisions.update(bool(active))

    def on_health(msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        if "solve_ms" in payload:
            solve_samples.append(float(payload["solve_ms"]))

    node.create_subscription(HazardDetectionVector, "/hazard_detection", on_hazard, 10)
    node.create_subscription(String, "/mpc/health", on_health, 10)
    client = ActionClient(node, NavigateThroughPoses, "navigate_through_poses")
    initial_pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

    notes = []
    nav_log = log_dir / "nav.log"
    lifecycle_ready = wait_until(
        lambda: nav_log.is_file() and "Managed nodes are active" in nav_log.read_text(encoding="utf-8", errors="replace"),
        180.0,
    )
    if not lifecycle_ready:
        notes.append("nav2 lifecycle did not become active")
    ready = wait_until(lambda: client.wait_for_server(timeout_sec=0.5), 60.0)
    if not ready:
        notes.append("navigate_through_poses action server not ready")
    else:
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.pose.pose.orientation.w = 1.0
        pose.pose.covariance[0] = 0.25
        pose.pose.covariance[7] = 0.25
        pose.pose.covariance[35] = 0.068
        for _ in range(10):
            pose.header.stamp = node.get_clock().now().to_msg()
            initial_pose_pub.publish(pose)
            rclpy.spin_once(node, timeout_sec=0.1)
        time.sleep(3.0)

    cpu = CpuSampler()
    t0 = time.time()
    success = False
    timeout = False
    if ready:
        goal = NavigateThroughPoses.Goal()
        for x, y, yaw in WAYPOINTS:
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal.poses.append(pose)
        goal_handle = None
        accept_deadline = time.time() + 90.0
        while time.time() < accept_deadline and (time.time() - t0) < TIMEOUT_S:
            send_future = client.send_goal_async(goal)
            while not send_future.done() and time.time() < accept_deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                cpu.sample()
            goal_handle = send_future.result() if send_future.done() else None
            if goal_handle is not None and goal_handle.accepted:
                break
            time.sleep(1.0)
        if goal_handle is None or not goal_handle.accepted:
            notes.append("goal rejected")
        else:
            result_future = goal_handle.get_result_async()
            while not result_future.done() and (time.time() - t0) < TIMEOUT_S:
                rclpy.spin_once(node, timeout_sec=0.1)
                cpu.sample()
            if not result_future.done():
                timeout = True
                notes.append("trial timeout")
            else:
                status = result_future.result().status
                # STATUS_SUCCEEDED == 4
                success = status == 4 and collisions.events == 0
                if status != 4:
                    notes.append(f"nav_status={status}")
    elapsed = time.time() - t0
    if elapsed >= TIMEOUT_S:
        timeout = True
        success = False

    cpu.sample()
    node.destroy_node()
    rclpy.shutdown()
    _kill(nav)
    _kill(loc)
    _kill(sim)
    _cleanup_ros_graph()

    solve = summarize_solve_ms(solve_samples)
    row = {
        "engine_commit": engine_commit(BENCH_ROOT),
        "suite": "humble-nav2",
        "world_id": WORLD_ID,
        "controller": controller,
        "trial": trial,
        "success": bool(success),
        "collision_events": int(collisions.events),
        "collision_steps": int(collisions.steps),
        "completion_time_s": round(elapsed, 3),
        "barn_score": "",
        "controller_solve_ms_mean": None if solve["mean"] is None else round(solve["mean"], 3),
        "controller_solve_ms_p95": None if solve["p95"] is None else round(solve["p95"], 3),
        "controller_solve_ms_max": None if solve["max"] is None else round(solve["max"], 3),
        "controller_server_cpu_pct": None if cpu.mean() is None else round(cpu.mean(), 2),
        "timeout": bool(timeout),
        "environment": "SIMULATION",
        "recoveries": recoveries,
        "controller_exceptions": exceptions,
        "platform_speed_limit_mps": PLATFORM_SPEED_LIMIT,
        "notes": "; ".join(notes),
        "waypoints": WAYPOINTS,
    }
    write_trial(out_dir, row)
    print(json.dumps(row), flush=True)
    return row


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inside", action="store_true")
    parser.add_argument("--smoke", action="store_true", help="3 identical trials x 3 controllers")
    parser.add_argument("--trials", type=int, default=3)
    parser.add_argument("--controllers", default="autotunempc,mppi,rpp")
    parser.add_argument("--controller", default="")
    parser.add_argument("--trial", type=int, default=0)
    parser.add_argument("--out", type=Path, default=BENCH_ROOT / "results" / "raw" / "humble")
    args, unknown = parser.parse_known_args()

    trials = 3 if args.smoke else args.trials
    controllers = [c.strip() for c in args.controllers.split(",") if c.strip()]

    if not args.inside and not _in_container():
        args.out.mkdir(parents=True, exist_ok=True)
        csv_path = args.out / "trials.csv"
        if csv_path.exists():
            csv_path.unlink()
        rows = []
        rc = 0
        for controller in controllers:
            for trial in range(1, trials + 1):
                print(f"SIMULATION Suite 1 {controller} trial {trial}/{trials}", flush=True)
                forwarded = [
                    "--controller",
                    controller,
                    "--trial",
                    str(trial),
                    "--out",
                    "/bench/results/raw/humble",
                ]
                trial_rc = _docker_reexec(forwarded)
                # One retry if the fresh container failed to bring Nav2 up.
                csv_path = args.out / "trials.csv"
                last = ""
                if csv_path.is_file():
                    last = csv_path.read_text(encoding="utf-8").strip().splitlines()[-1]
                if "lifecycle did not become active" in last or "action server not ready" in last or "goal rejected" in last:
                    print(f"retry SIMULATION Suite 1 {controller} trial {trial}", flush=True)
                    trial_rc = _docker_reexec(forwarded)
                rc = max(rc, trial_rc)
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
        if (args.out / "trials.csv").is_file():
            print(f"wrote {args.out / 'trials.csv'}", flush=True)
        return rc

    _ensure_plugin_built()
    overlay = BENCH_ROOT / "ws" / "humble" / "install" / "setup.bash"
    if overlay.is_file():
        os.environ["AMENT_PREFIX_PATH"] = (
            str(BENCH_ROOT / "ws" / "humble" / "install")
            + ":"
            + os.environ.get("AMENT_PREFIX_PATH", "")
        )

    args.out.mkdir(parents=True, exist_ok=True)
    if args.controller and args.trial:
        print(f"SIMULATION Suite 1 {args.controller} trial {args.trial}", flush=True)
        _run_trial(args.controller, args.trial, args.out)
        return 0

    csv_path = args.out / "trials.csv"
    if csv_path.exists():
        csv_path.unlink()
    rows = []
    for controller in controllers:
        for trial in range(1, trials + 1):
            print(f"SIMULATION Suite 1 {controller} trial {trial}/{trials}", flush=True)
            rows.append(_run_trial(controller, trial, args.out))
    (args.out / "summary.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
