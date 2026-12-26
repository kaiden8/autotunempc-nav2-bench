#!/usr/bin/env python3
"""ROS 2 Jazzy + Clearpath Jackal Dynamic-Obstacle Benchmark Runner (Phase B).

SIMULATION ONLY. Sequential, one Docker/Gazebo container per trial.
Zero SetEntityPose: every dynamic obstacle is a velocity-controlled rigid cylinder.
Fail-fast termination on first geometric penetration (d_dyn <= 0 or d_static <= 0)
or Gazebo /robot/touched contact.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import shutil
import signal
import statistics
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
import queue
import tempfile
import threading
import time
from pathlib import Path
from typing import Any

BENCH_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BENCH_ROOT / "runners"))

from metrics import CpuSampler, engine_commit, percentile, wait_until  # noqa: E402

IMAGE = os.environ.get("JAZZY_IMAGE", "autotunempc-nav2-bench:jazzy-barn")
SPEC_PATH = BENCH_ROOT / "worlds" / "dynamic_jazzy" / "scenarios.json"
WORLD_DIR = BENCH_ROOT / "worlds" / "dynamic_jazzy"
CONFIG_DIR = BENCH_ROOT / "configs" / "jazzy" / "dynamic"

RAW_DIR = BENCH_ROOT / "results" / "raw_dynamic_jazzy"
GATES_DIR = BENCH_ROOT / "results" / "phase_b_verify_gates"
REPORT_PATH = BENCH_ROOT / "results" / "dynamic_jazzy_report.md"
CSV_PATH = BENCH_ROOT / "results" / "dynamic_jazzy_trials.csv"

JACKAL_HX = 0.254
JACKAL_HY = 0.2159
OBS_RADIUS = 0.25
PLATFORM_SPEED_LIMIT = 0.50

SCENARIOS = (
    "perpendicular_crossing",
    "head_on_hallway",
    "blind_corner_emergence",
    "multi_agent_plaza",
    "sudden_cut_in_stop",
)

CONTROLLERS = (
    "autotunempc_cbf_tracker",
    "autotunempc_scan_only",
    "mppi",
    "rpp",
    "autotunempc_cbf_gt",
)

CONTROLLER_TIER = {
    "autotunempc_scan_only": "tier1",
    "mppi": "tier1",
    "rpp": "tier1",
    "autotunempc_cbf_tracker": "tier2",
    "autotunempc_cbf_gt": "tier3",
    "blind_bulldozer": "gate",
}

CONFIG_MAP = {
    "autotunempc_scan_only": CONFIG_DIR / "nav2_autotunempc_scan_only.yaml",
    "autotunempc_cbf_tracker": CONFIG_DIR / "nav2_autotunempc_cbf_tracker.yaml",
    "autotunempc_cbf_gt": CONFIG_DIR / "nav2_autotunempc_cbf_gt.yaml",
    "mppi": CONFIG_DIR / "nav2_mppi.yaml",
    "rpp": CONFIG_DIR / "nav2_rpp.yaml",
}

CSV_FIELDS = [
    "engine_commit",
    "suite",
    "tier",
    "scenario",
    "seed",
    "controller",
    "success",
    "status",
    "collision_reason",
    "S_dyn",
    "completion_time_s",
    "min_clearance_dyn_m",
    "min_clearance_static_m",
    "min_ttc_s",
    "ttc_lt_1s_duration_s",
    "rms_lin_jerk",
    "rms_ang_jerk",
    "solve_ms_mean",
    "solve_ms_p95",
    "solve_ms_p99",
    "solve_ms_max",
    "acados_minstep",
    "cbf_intervened_pct",
    "cpu_controller_pct",
    "cpu_tracker_pct",
    "cpu_total_pct",
    "encounter_verified",
    "min_dist_while_obs_moving_m",
    "obs_max_pos_err_m",
    "obs_max_abs_yaw_rad",
    "pose_info_hz",
    "costmap_vacated_lethal_frac",
    "wall_time_s",
    "environment",
    "notes",
]


def _in_container() -> bool:
    return Path("/.dockerenv").exists() or os.environ.get("BENCH_INSIDE") == "1"


def _load_spec() -> dict[str, Any]:
    return json.loads(SPEC_PATH.read_text(encoding="utf-8"))


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


# ---------------------------------------------------------------------------
# Exact Oriented Jackal Box Geometry & Quadratic Ray-Disk TTC
# ---------------------------------------------------------------------------


def obb_disk_signed_dist(
    rx: float, ry: float, ryaw: float, hx: float, hy: float, ox: float, oy: float, rad: float
) -> float:
    """Exact signed distance between oriented box (rx,ry,ryaw,hx,hy) and disk (ox,oy,rad)."""
    dx = ox - rx
    dy = oy - ry
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = abs(lx) - hx
    qy = abs(ly) - hy
    if qx > 0.0 or qy > 0.0:
        d_pt = math.hypot(max(qx, 0.0), max(qy, 0.0))
    else:
        d_pt = max(qx, qy)
    return d_pt - rad


def _point_aabb_dist(px: float, py: float, cx: float, cy: float, ax: float, ay: float) -> float:
    qx = abs(px - cx) - ax
    qy = abs(py - cy) - ay
    if qx > 0.0 or qy > 0.0:
        return math.hypot(max(qx, 0.0), max(qy, 0.0))
    return max(qx, qy)


def _point_obb_dist(px: float, py: float, rx: float, ry: float, ryaw: float, hx: float, hy: float) -> float:
    dx = px - rx
    dy = py - ry
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = abs(lx) - hx
    qy = abs(ly) - hy
    if qx > 0.0 or qy > 0.0:
        return math.hypot(max(qx, 0.0), max(qy, 0.0))
    return max(qx, qy)


def obb_aabb_signed_dist(
    rx: float, ry: float, ryaw: float, hx: float, hy: float, cx: float, cy: float, sx: float, sy: float
) -> float:
    """Exact signed distance between oriented Jackal box and axis-aligned static wall box."""
    ax = 0.5 * sx
    ay = 0.5 * sy
    c = math.cos(ryaw)
    s = math.sin(ryaw)
    ac = abs(c)
    as_ = abs(s)

    # SAT along 4 axes: world x, world y, OBB x, OBB y.
    dx = rx - cx
    dy = ry - cy
    sep_wx = abs(dx) - (ax + hx * ac + hy * as_)
    sep_wy = abs(dy) - (ay + hx * as_ + hy * ac)
    proj_bx = abs(dx * c + dy * s)
    proj_by = abs(-dx * s + dy * c)
    sep_bx = proj_bx - (hx + ax * ac + ay * as_)
    sep_by = proj_by - (hy + ax * as_ + ay * ac)

    max_sep = max(sep_wx, sep_wy, sep_bx, sep_by)
    if max_sep <= 0.0:
        return max_sep  # Overlap (negative penetration depth or 0 contact)

    # Disjoint convex polygons: exact Euclidean distance is min vertex-to-other-box distance.
    best = float("inf")
    for sx_i in (-1.0, 1.0):
        for sy_i in (-1.0, 1.0):
            px = rx + c * (sx_i * hx) - s * (sy_i * hy)
            py = ry + s * (sx_i * hx) + c * (sy_i * hy)
            d = _point_aabb_dist(px, py, cx, cy, ax, ay)
            if d < best:
                best = d
    for sx_i in (-1.0, 1.0):
        for sy_i in (-1.0, 1.0):
            qx = cx + sx_i * ax
            qy = cy + sy_i * ay
            d = _point_obb_dist(qx, qy, rx, ry, ryaw, hx, hy)
            if d < best:
                best = d
    return best


def exact_ray_disk_ttc(
    rx: float,
    ry: float,
    ryaw: float,
    rvx: float,
    rvy: float,
    ox: float,
    oy: float,
    ovx: float,
    ovy: float,
    obs_rad: float,
    range_gate_m: float = 2.0,
) -> float:
    """Exact quadratic ray-disk TTC within range_gate_m (returns inf if no collision course)."""
    dpx = ox - rx
    dpy = oy - ry
    center_dist = math.hypot(dpx, dpy)
    if center_dist < 1.0e-9:
        return 0.0
    # Directional oriented hull radius along line-of-sight + obstacle radius.
    nx = dpx / center_dist
    ny = dpy / center_dist
    c_y = math.cos(ryaw)
    s_y = math.sin(ryaw)
    r_hull = JACKAL_HX * abs(nx * c_y + ny * s_y) + JACKAL_HY * abs(-nx * s_y + ny * c_y)
    r_comb = r_hull + obs_rad
    surf_dist = center_dist - r_comb
    if surf_dist > range_gate_m:
        return float("inf")
    if surf_dist <= 0.0:
        return 0.0
    dvx = ovx - rvx
    dvy = ovy - rvy
    a = dvx * dvx + dvy * dvy
    b = dpx * dvx + dpy * dvy
    c = center_dist * center_dist - r_comb * r_comb
    if b >= 0.0 or a <= 1.0e-9:
        return float("inf")
    disc = b * b - a * c
    if disc < 0.0:
        return float("inf")
    t = (-b - math.sqrt(disc)) / a
    return t if t >= 0.0 else float("inf")


def compute_rms_jerk(samples: list[tuple[float, float, float]]) -> tuple[float | None, float | None]:
    """Compute RMS linear and angular jerk from (t, v, w) samples resampled/differenced cleanly."""
    if len(samples) < 4:
        return None, None
    # Finite-difference acceleration then jerk over consecutive non-zero sim steps.
    acc: list[tuple[float, float, float]] = []
    for i in range(1, len(samples)):
        dt = samples[i][0] - samples[i - 1][0]
        if dt >= 0.015:
            t_mid = 0.5 * (samples[i][0] + samples[i - 1][0])
            av = (samples[i][1] - samples[i - 1][1]) / dt
            aw = (samples[i][2] - samples[i - 1][2]) / dt
            acc.append((t_mid, av, aw))
    if len(acc) < 2:
        return None, None
    jv_sq: list[float] = []
    jw_sq: list[float] = []
    for i in range(1, len(acc)):
        dt = acc[i][0] - acc[i - 1][0]
        if dt >= 0.015:
            jv = (acc[i][1] - acc[i - 1][1]) / dt
            jw = (acc[i][2] - acc[i - 1][2]) / dt
            jv_sq.append(jv * jv)
            jw_sq.append(jw * jw)
    if not jv_sq:
        return None, None
    return math.sqrt(sum(jv_sq) / len(jv_sq)), math.sqrt(sum(jw_sq) / len(jw_sq))


class NamedCpuSampler(CpuSampler):
    """Exact proc.cpu_times() utilization sampler matching a process substring."""

    def __init__(self, needle: str) -> None:
        super().__init__()
        self._needle = needle

    def _find(self):
        if self._psutil is None:
            return None
        for proc in self._psutil.process_iter(["pid", "name", "cmdline"]):
            try:
                cmd = " ".join(proc.info.get("cmdline") or [])
                name = proc.info.get("name") or ""
                if self._needle in cmd or name == self._needle:
                    return proc
            except Exception:
                continue
        return None


def _patch_seed_sdf(base_sdf: Path, seed_spec: dict[str, Any], dst_sdf: Path) -> None:
    """Substitute seed-specific initial cylinder poses into the base SDF (zero SetEntityPose)."""
    text = base_sdf.read_text(encoding="utf-8")
    z = 0.60
    for obs in seed_spec["obstacles"]:
        name = str(obs["name"])
        x0 = float(obs["x0"])
        y0 = float(obs["y0"])
        pattern = rf'(<model name="{re.escape(name)}">\s*<static>false</static>\s*<pose>)[^<]+(</pose>)'
        repl = rf"\g<1>{x0:.4f} {y0:.4f} {z:.4f} 0 0 0\g<2>"
        new_text, count = re.subn(pattern, repl, text, count=1)
        if count != 1:
            raise RuntimeError(f"Failed to patch initial pose for {name} in {base_sdf}")
        text = new_text
    dst_sdf.write_text(text, encoding="utf-8")


def _killpg(proc: subprocess.Popen | None) -> None:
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


def _cleanup_inside() -> None:
    for pat in (
        "gz sim",
        "ruby",
        "controller_server",
        "planner_server",
        "bt_navigator",
        "velocity_smoother",
        "behavior_server",
        "smoother_server",
        "lifecycle_manager",
        "parameter_bridge",
        "dynamic_obstacle_driver_jazzy",
        "lidar_obstacle_tracker",
        "robot_state_publisher",
        "twist_mux",
        "ekf_node",
        "Xvfb",
        "xvfb-run",
    ):
        subprocess.call(["pkill", "-9", "-f", pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    for shm in Path("/dev/shm").glob("*fastrtps*"):
        try:
            shm.unlink()
        except Exception:
            pass
    time.sleep(1.0)


def _prepare_setup(controller: str) -> Path:
    setup = Path(tempfile.mkdtemp(prefix=f"dyn_jazzy_{controller}_"))
    upstream_robot = Path("/opt/barn_ws/src/The-Barn-Challenge-Ros2/jackal_helper/config/robot.yaml")
    robot_src = upstream_robot if upstream_robot.is_file() else (BENCH_ROOT / "configs" / "barn" / "robot.yaml")
    shutil.copy2(robot_src, setup / "robot.yaml")
    if controller in CONFIG_MAP:
        shutil.copy2(CONFIG_MAP[controller], setup / "nav2.yaml")
    return setup


def _run_trial_inside(
    scenario_name: str,
    seed: int,
    controller: str,
    out_dir: Path,
    check_costmap_clearing: bool = False,
) -> dict[str, Any]:
    import threading
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GzNode
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Time as TimeMsg
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
    from std_srvs.srv import Trigger

    wall_t0 = time.perf_counter()
    _cleanup_inside()

    spec = _load_spec()
    scenario = spec["scenarios"][scenario_name]
    seed_spec = next(s for s in scenario["seeds"] if int(s["seed"]) == seed)
    world_name = str(scenario["world"])
    walls: list[dict] = list(scenario["walls"])
    goal_xyyaw = [float(v) for v in scenario["goal"]]
    t_opt = float(scenario["t_opt_s"])
    timeout_s = float(scenario["timeout_s"])
    n_obs = len(seed_spec["obstacles"])
    obs_names = [str(o["name"]) for o in seed_spec["obstacles"]]

    is_blind = controller == "blind_bulldozer"
    use_tracker = controller == "autotunempc_cbf_tracker"

    setup = _prepare_setup(controller)
    seed_sdf = setup / f"{world_name}_s{seed}.sdf"
    _patch_seed_sdf(WORLD_DIR / scenario["sdf"], seed_spec, seed_sdf)

    log_dir = out_dir / "logs" / f"{controller}_{scenario_name}_s{seed}"
    log_dir.mkdir(parents=True, exist_ok=True)
    sim_log = log_dir / "sim.log"
    drv_log = log_dir / "driver.log"

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = env.get("ROS_DOMAIN_ID", "44")
    os.environ["ROS_DOMAIN_ID"] = env["ROS_DOMAIN_ID"]
    env["GZ_SIM_HEADLESS_RENDERING"] = "1"
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["QT_QPA_PLATFORM"] = "offscreen"

    overlay_src = (
        "source /opt/ros/jazzy/setup.bash && "
        "source /opt/barn_ws/install/setup.bash && "
        "source /bench/ws/jazzy/install/setup.bash"
    )
    launch_cmd = [
        "ros2",
        "launch",
        str(BENCH_ROOT / "launch" / "dynamic_jazzy.launch.py"),
        f"world_sdf:={seed_sdf}",
        f"world_name:={world_name}",
        f"setup_path:={setup}",
        "nav2_yaml:=nav2.yaml",
        f"n_obs:={n_obs}",
        f"launch_nav2:={'false' if is_blind else 'true'}",
        f"launch_tracker:={'true' if use_tracker else 'false'}",
        "log_level:=WARN",
    ]
    sim_fh = sim_log.open("w", encoding="utf-8")
    sim_proc = subprocess.Popen(
        ["bash", "-lc", overlay_src + " && exec xvfb-run -a " + " ".join(launch_cmd)],
        stdout=sim_fh,
        stderr=subprocess.STDOUT,
        env=env,
        preexec_fn=os.setsid,
    )

    drv_fh = drv_log.open("w", encoding="utf-8")
    drv_cmd = [
        "python3",
        str(BENCH_ROOT / "runners" / "dynamic_obstacle_driver_jazzy.py"),
        "--spec",
        str(SPEC_PATH),
        "--scenario",
        scenario_name,
        "--seed",
        str(seed),
    ]
    drv_proc = subprocess.Popen(
        ["bash", "-lc", overlay_src + " && exec " + " ".join(drv_cmd)],
        stdout=drv_fh,
        stderr=subprocess.STDOUT,
        env=env,
        preexec_fn=os.setsid,
    )

    rclpy.init()

    class TrialMonitor(Node):
        def __init__(self) -> None:
            super().__init__("dynamic_jazzy_monitor")
            self._lock = threading.Lock()
            self.sim_t: float = 0.0
            self.clock_msg = None
            self.robot_pose: tuple[float, float, float] | None = None
            self.robot_prev: tuple[float, float, float] | None = None
            self.robot_vel: tuple[float, float] = (0.0, 0.0)
            self.obs_poses: dict[str, tuple[float, float, float]] = {}
            self.obs_prev: dict[str, tuple[float, float, float]] = {}
            self.obs_vels: dict[str, tuple[float, float]] = {}
            self.touched = False
            self.trial_active = False
            self.trial_t0: float | None = None
            self.last_pose_t: float | None = None
            self.pose_info_count = 0
            self.pose_info_t_start: float | None = None
            self.pose_info_t_end: float | None = None

            self.collided = False
            self.collision_reason = ""
            self.min_d_dyn = float("inf")
            self.min_d_static = float("inf")
            self.min_ttc = float("inf")
            self.ttc_lt_1s_dur = 0.0
            self.min_dist_moving = float("inf")
            self.obs_max_pos_err = 0.0
            self.obs_worst_info = ""
            self.obs_max_abs_yaw = 0.0

            self.solve_samples: list[float] = []
            self.cbf_intervened_flags: list[bool] = []
            self.dyn_obs_rx_max: int = 0
            self.dyn_obs_active_max: int = 0
            self.dyn_obs_stale_count: int = 0
            self.health_count: int = 0
            self.last_health_state: str = ""
            self.last_health_reason: str = ""
            self.cmd_samples: list[tuple[float, float, float]] = []
            self.last_cmd_vw: tuple[float, float] = (0.0, 0.0)
            self.odom_seen = False
            self.trace_samples: list[dict[str, Any]] = []
            self.last_trace_t: float = -1.0

            # Costmap clearing verification tracking.
            self.check_costmap = check_costmap_clearing
            self.obs_history_for_cm: list[tuple[float, dict[str, tuple[float, float]]]] = []
            self.costmap_vacated_ratios: list[float] = []
            self.costmap_marked_max: int = 0

            self.enable_pub = self.create_publisher(Bool, "/dynamic_obstacles/enable", 10)
            self.cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
            self.nav_client = None if is_blind else ActionClient(self, NavigateToPose, "/navigate_to_pose")
            self.lifecycle_cli = (
                None if is_blind else self.create_client(Trigger, "/lifecycle_manager_navigation/is_active")
            )

            self.create_subscription(Bool, "/robot/touched", self._on_touch, 20)
            self.create_subscription(String, "/mpc/health", self._on_health, 50)
            self.create_subscription(String, "/dynamic_obstacles/ref_state", self._on_ref_state, 50)
            self.create_subscription(TwistStamped, "/cmd_vel", self._on_cmd_vel, 50)
            self.create_subscription(Odometry, "/platform/odom/filtered", self._on_odom, 10)
            if check_costmap_clearing:
                cm_qos = QoSProfile(
                    reliability=ReliabilityPolicy.RELIABLE,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=2,
                )
                self.create_subscription(OccupancyGrid, "/local_costmap/costmap", self._on_costmap, cm_qos)
            self._gz_node = GzNode()
            self._gz_node.subscribe(Pose_V, f"/world/{world_name}/pose/info", self._on_gz_pose_v)

        def _on_odom(self, _msg: Odometry) -> None:
            self.odom_seen = True

        def _on_touch(self, msg: Bool) -> None:
            if msg.data and self.trial_active and not self.collided:
                self.touched = True
                self.collided = True
                self.collision_reason = "gazebo_contact"

        def _on_health(self, msg: String) -> None:
            if not self.trial_active:
                return
            try:
                p = json.loads(msg.data)
            except Exception:
                return
            self.health_count += 1
            if "state" in p:
                self.last_health_state = str(p["state"])
            if "reason" in p:
                self.last_health_reason = str(p["reason"])
            if "dyn_obs_rx" in p:
                self.dyn_obs_rx_max = max(self.dyn_obs_rx_max, int(p["dyn_obs_rx"]))
            if "dyn_obs_active" in p:
                self.dyn_obs_active_max = max(self.dyn_obs_active_max, int(p["dyn_obs_active"]))
            if p.get("dyn_obs_stale"):
                self.dyn_obs_stale_count += 1
            if "solve_ms" in p:
                try:
                    self.solve_samples.append(float(p["solve_ms"]))
                except Exception:
                    pass
            if "cbf_intervened" in p:
                self.cbf_intervened_flags.append(bool(p["cbf_intervened"]))

        def _on_cmd_vel(self, msg: TwistStamped) -> None:
            v = float(msg.twist.linear.x)
            w = float(msg.twist.angular.z)
            self.last_cmd_vw = (v, w)
            if self.trial_active and self.trial_t0 is not None:
                self.cmd_samples.append((self.sim_t - self.trial_t0, v, w))

        def _on_ref_state(self, msg: String) -> None:
            if not self.trial_active or self.collided:
                return
            try:
                p = json.loads(msg.data)
            except Exception:
                return
            if not p.get("enabled"):
                return
            for name, rec in (p.get("obstacles") or {}).items():
                pe = float(rec.get("pos_err_m") or 0.0)
                ay = abs(float(rec.get("yaw_gz") or 0.0))
                if pe > self.obs_max_pos_err:
                    self.obs_max_pos_err = pe
                    self.obs_worst_info = f"{name}@t={p.get('sim_t')} ref=({rec.get('x_ref')},{rec.get('y_ref')}) gz=({rec.get('x_gz')},{rec.get('y_gz')})"
                if ay > self.obs_max_abs_yaw:
                    self.obs_max_abs_yaw = ay

        def _on_costmap(self, msg: OccupancyGrid) -> None:
            if not self.trial_active or self.collided or self.robot_pose is None:
                return
            now = self.sim_t
            cur_obs = {k: (v[0], v[1]) for k, v in self.obs_poses.items()}
            self.obs_history_for_cm.append((now, cur_obs))
            # Prune older than 3 s.
            while self.obs_history_for_cm and (now - self.obs_history_for_cm[0][0]) > 3.5:
                self.obs_history_for_cm.pop(0)
            # Find snapshot ~1.8-2.2 s ago and check vacated cylinder footprint in local costmap.
            past = None
            for ts, snap in self.obs_history_for_cm:
                if 1.5 <= (now - ts) <= 2.3:
                    past = snap
                    break
            if past is None:
                return
            res = float(msg.info.resolution)
            w_cells = int(msg.info.width)
            h_cells = int(msg.info.height)
            ox0 = float(msg.info.origin.position.x)
            oy0 = float(msg.info.origin.position.y)
            rx, ry, _ = self.robot_pose
            data = msg.data
            n_lethal = sum(1 for v in data if v >= 99)
            if n_lethal > self.costmap_marked_max:
                self.costmap_marked_max = n_lethal
            for name, (px, py) in past.items():
                if name not in cur_obs:
                    continue
                # Vacated position must be well clear of ALL current cylinders.
                if any(math.hypot(ox - px, oy - py) < 0.85 for ox, oy in cur_obs.values()):
                    continue
                # Must be inside current sensor/costmap clearing range & clear of static walls.
                ray_dx, ray_dy = px - rx, py - ry
                ray_len = math.hypot(ray_dx, ray_dy)
                if ray_len > 3.8 or ray_len < 0.6:
                    continue
                # Must have unoccluded LiDAR line-of-sight from robot to vacated position
                # (a 2D LiDAR cannot raytrace through an opaque cylinder directly in front of it).
                occluded = False
                for ox, oy in cur_obs.values():
                    t_proj = ((ox - rx) * ray_dx + (oy - ry) * ray_dy) / (ray_len * ray_len)
                    if 0.0 < t_proj < 1.0:
                        qx = rx + t_proj * ray_dx
                        qy = ry + t_proj * ray_dy
                        if math.hypot(ox - qx, oy - qy) < (OBS_RADIUS + 0.10):
                            occluded = True
                            break
                if occluded:
                    continue
                near_wall = False
                for w in walls:
                    if _point_aabb_dist(px, py, w["cx"], w["cy"], 0.5 * w["sx"], 0.5 * w["sy"]) < 0.55:
                        near_wall = True
                        break
                if near_wall:
                    continue
                # Check grid cells inside radius 0.20 m of vacated position (px, py) for lethal (100) residue.
                r_cells = max(1, int(0.20 / res))
                gx = int(math.floor((px - ox0) / res))
                gy = int(math.floor((py - oy0) / res))
                total = 0
                lethal = 0
                for dy_i in range(-r_cells, r_cells + 1):
                    for dx_i in range(-r_cells, r_cells + 1):
                        if (dx_i * dx_i + dy_i * dy_i) * res * res > 0.20 * 0.20:
                            continue
                        ix, iy = gx + dx_i, gy + dy_i
                        if 0 <= ix < w_cells and 0 <= iy < h_cells:
                            val = int(data[iy * w_cells + ix])
                            total += 1
                            if val >= 100:
                                lethal += 1
                if total >= 4:
                    self.costmap_vacated_ratios.append(lethal / total)

        def _on_gz_pose_v(self, msg: Pose_V) -> None:
            sec = int(msg.header.stamp.sec)
            nsec = int(msg.header.stamp.nsec)
            t_msg = float(sec) + 1.0e-9 * float(nsec)
            with self._lock:
                if t_msg > 0.0:
                    self.sim_t = t_msg
                    self.clock_msg = TimeMsg(sec=sec, nanosec=nsec)
                t_now = self.sim_t
                for pose in msg.pose:
                    name = str(pose.name)
                    if name == "robot":
                        x = float(pose.position.x)
                        y = float(pose.position.y)
                        yaw = _quat_to_yaw(pose.orientation)
                        self.robot_pose = (x, y, yaw)
                        if self.robot_prev is not None:
                            dt = t_now - self.robot_prev[0]
                            if dt > 0.004:
                                self.robot_vel = ((x - self.robot_prev[1]) / dt, (y - self.robot_prev[2]) / dt)
                                self.robot_prev = (t_now, x, y)
                        else:
                            self.robot_prev = (t_now, x, y)
                    elif name in obs_names:
                        x = float(pose.position.x)
                        y = float(pose.position.y)
                        yaw = _quat_to_yaw(pose.orientation)
                        self.obs_poses[name] = (x, y, yaw)
                        prev = self.obs_prev.get(name)
                        if prev is not None:
                            dt = t_now - prev[0]
                            if dt > 0.004:
                                self.obs_vels[name] = ((x - prev[1]) / dt, (y - prev[2]) / dt)
                                self.obs_prev[name] = (t_now, x, y)
                        else:
                            self.obs_prev[name] = (t_now, x, y)
                            self.obs_vels[name] = (0.0, 0.0)

                if not self.trial_active or self.collided or self.robot_pose is None:
                    return

                self.pose_info_count += 1
                if self.pose_info_t_start is None:
                    self.pose_info_t_start = t_now
                self.pose_info_t_end = t_now

                dt_step = 0.0 if self.last_pose_t is None else max(0.0, t_now - self.last_pose_t)
                self.last_pose_t = t_now

                rx, ry, ryaw = self.robot_pose
                rvx, rvy = self.robot_vel

                d_dyn_now = float("inf")
                ttc_now = float("inf")
                for name in obs_names:
                    op = self.obs_poses.get(name)
                    if op is None:
                        continue
                    ox, oy, _oyaw = op
                    ovx, ovy = self.obs_vels.get(name, (0.0, 0.0))
                    d_dyn = obb_disk_signed_dist(rx, ry, ryaw, JACKAL_HX, JACKAL_HY, ox, oy, OBS_RADIUS)
                    if d_dyn < d_dyn_now:
                        d_dyn_now = d_dyn
                    if math.hypot(ovx, ovy) >= 0.10:
                        cd = math.hypot(ox - rx, oy - ry)
                        if cd < self.min_dist_moving:
                            self.min_dist_moving = cd
                    ttc = exact_ray_disk_ttc(rx, ry, ryaw, rvx, rvy, ox, oy, ovx, ovy, OBS_RADIUS, range_gate_m=2.0)
                    if ttc < ttc_now:
                        ttc_now = ttc

                d_static_now = float("inf")
                for w in walls:
                    ds = obb_aabb_signed_dist(rx, ry, ryaw, JACKAL_HX, JACKAL_HY, w["cx"], w["cy"], w["sx"], w["sy"])
                    if ds < d_static_now:
                        d_static_now = ds

                if d_dyn_now < self.min_d_dyn:
                    self.min_d_dyn = d_dyn_now
                if d_static_now < self.min_d_static:
                    self.min_d_static = d_static_now
                if ttc_now < self.min_ttc:
                    self.min_ttc = ttc_now
                if ttc_now < 1.0 and dt_step > 0.0:
                    self.ttc_lt_1s_dur += dt_step

                # Record compact 20 Hz trace sample.
                t_rel = 0.0 if self.trial_t0 is None else max(0.0, t_now - self.trial_t0)
                if (t_rel - self.last_trace_t) >= 0.048 or d_dyn_now <= 0.0 or d_static_now <= 0.0:
                    self.last_trace_t = t_rel
                    obs_list = []
                    for name in obs_names:
                        op = self.obs_poses.get(name)
                        ov = self.obs_vels.get(name, (0.0, 0.0))
                        if op is not None:
                            obs_list.append([round(op[0], 3), round(op[1], 3), round(ov[0], 3), round(ov[1], 3)])
                    self.trace_samples.append(
                        {
                            "t": round(t_rel, 3),
                            "rx": round(rx, 3),
                            "ry": round(ry, 3),
                            "ryaw": round(ryaw, 3),
                            "v": round(self.last_cmd_vw[0], 3),
                            "w": round(self.last_cmd_vw[1], 3),
                            "d_dyn": round(d_dyn_now, 4),
                            "d_static": round(d_static_now, 4),
                            "ttc": None if not math.isfinite(ttc_now) else round(ttc_now, 3),
                            "obstacles": obs_list,
                        }
                    )

                # Fail-fast termination on VERY FIRST geometric penetration sample.
                if d_dyn_now <= 0.0:
                    self.collided = True
                    self.collision_reason = "dyn_geom"
                elif d_static_now <= 0.0:
                    self.collided = True
                    self.collision_reason = "static_geom"

    mon = TrialMonitor()
    cpu_ctrl = NamedCpuSampler("controller_server")
    cpu_trk = NamedCpuSampler("lidar_obstacle_tracker_node")

    status = "unknown"
    notes: list[str] = []
    goal_handle = None
    result_future = None
    completion_s = timeout_s

    try:
        # 1. Wait for Gazebo clock, robot pose, odom, and (for Nav2 arms) lifecycle active + NavigateToPose ready.
        bringup_deadline = time.time() + 45.0
        nav_active = is_blind
        last_lc_poll = 0.0
        lc_future = None
        while time.time() < bringup_deadline:
            rclpy.spin_once(mon, timeout_sec=0.05)
            poses_ok = mon.robot_pose is not None and len(mon.obs_poses) == n_obs and mon.sim_t > 0.5
            if not is_blind and not nav_active and mon.lifecycle_cli is not None:
                if lc_future is not None:
                    if lc_future.done():
                        try:
                            nav_active = bool(lc_future.result().success)
                        except Exception:
                            nav_active = False
                        lc_future = None
                    elif (time.time() - last_lc_poll) >= 2.5:
                        # Drop stale in-flight request if lifecycle_manager was still inside startup().
                        lc_future = None
                elif (time.time() - last_lc_poll) >= 0.8 and mon.lifecycle_cli.service_is_ready():
                    last_lc_poll = time.time()
                    lc_future = mon.lifecycle_cli.call_async(Trigger.Request())
            nav_ok = (
                (mon.cmd_pub.get_subscription_count() > 0 and mon.sim_t > 2.5)
                if is_blind
                else (nav_active and mon.nav_client is not None and mon.nav_client.server_is_ready())
            )
            if poses_ok and mon.odom_seen and nav_ok:
                break

        if mon.robot_pose is None or not mon.odom_seen or not nav_active or (not is_blind and not mon.nav_client.server_is_ready()):
            status = "bringup_failed"
            notes.append(
                f"bringup timeout pose={mon.robot_pose is not None} odom={mon.odom_seen} "
                f"nav_active={nav_active} obs={len(mon.obs_poses)}/{n_obs}"
            )
        else:
            # Brief settle (0.5 s sim time) so costmaps and tracker initialize before enabling obstacles.
            t_settle_end = mon.sim_t + (0.4 if is_blind else 1.0)
            while mon.sim_t < t_settle_end and time.time() < bringup_deadline + 20.0:
                rclpy.spin_once(mon, timeout_sec=0.02)

            if not is_blind:
                goal_msg = NavigateToPose.Goal()
                goal_msg.pose = PoseStamped()
                goal_msg.pose.header.frame_id = "odom"
                if mon.clock_msg is not None:
                    goal_msg.pose.header.stamp = mon.clock_msg
                goal_msg.pose.pose.position.x = goal_xyyaw[0]
                goal_msg.pose.pose.position.y = goal_xyyaw[1]
                goal_msg.pose.pose.orientation.z = math.sin(0.5 * goal_xyyaw[2])
                goal_msg.pose.pose.orientation.w = math.cos(0.5 * goal_xyyaw[2])

                accepted = False
                for _attempt in range(5):
                    send_fut = mon.nav_client.send_goal_async(goal_msg)
                    send_dl = time.time() + 10.0
                    while not send_fut.done() and time.time() < send_dl:
                        rclpy.spin_once(mon, timeout_sec=0.02)
                    if send_fut.done() and send_fut.result() is not None and send_fut.result().accepted:
                        goal_handle = send_fut.result()
                        result_future = goal_handle.get_result_async()
                        accepted = True
                        break
                    t_retry = time.time() + 0.8
                    while time.time() < t_retry:
                        rclpy.spin_once(mon, timeout_sec=0.05)
                if not accepted:
                    status = "goal_rejected"
                    notes.append("NavigateToPose goal rejected")

            if status == "unknown":
                mon.trial_t0 = mon.sim_t
                mon.trial_active = True
                mon.enable_pub.publish(Bool(data=True))
                cpu_ctrl.sample()
                if use_tracker:
                    cpu_trk.sample()

                hard_wall_dl = time.time() + max(240.0, timeout_s * 6.0)
                last_cmd_pub_t = -1.0
                while time.time() < hard_wall_dl:
                    rclpy.spin_once(mon, timeout_sec=0.01)
                    if not is_blind:
                        cpu_ctrl.sample()
                        if use_tracker:
                            cpu_trk.sample()

                    elapsed_sim = max(0.0, mon.sim_t - float(mon.trial_t0))

                    # Re-publish enable a couple of times during first 0.5 s for reliability.
                    if elapsed_sim < 0.5:
                        mon.enable_pub.publish(Bool(data=True))

                    if is_blind and (mon.sim_t - last_cmd_pub_t) >= 0.045:
                        last_cmd_pub_t = mon.sim_t
                        tw = TwistStamped()
                        tw.header.frame_id = "base_link"
                        if mon.clock_msg is not None:
                            tw.header.stamp = mon.clock_msg
                        tw.twist.linear.x = PLATFORM_SPEED_LIMIT
                        tw.twist.angular.z = 0.0
                        mon.cmd_pub.publish(tw)

                    # Fail-fast collision termination.
                    if mon.collided:
                        status = "collided"
                        completion_s = elapsed_sim
                        if goal_handle is not None:
                            try:
                                cancel_fut = goal_handle.cancel_goal_async()
                                c_dl = time.time() + 2.0
                                while not cancel_fut.done() and time.time() < c_dl:
                                    rclpy.spin_once(mon, timeout_sec=0.02)
                            except Exception:
                                pass
                        break

                    # Check goal reached (Nav2 action result OR blind bulldozer reaching goal).
                    if is_blind and mon.robot_pose is not None:
                        if math.hypot(mon.robot_pose[0] - goal_xyyaw[0], mon.robot_pose[1] - goal_xyyaw[1]) <= 0.25:
                            status = "succeeded"
                            completion_s = elapsed_sim
                            break
                    elif result_future is not None and result_future.done():
                        res_status = int(result_future.result().status)
                        completion_s = elapsed_sim
                        if res_status == GoalStatus.STATUS_SUCCEEDED:
                            status = "succeeded"
                        else:
                            # If robot is already inside SimpleGoalChecker tolerance despite abort, verify.
                            status = "aborted"
                            notes.append(f"nav2_status={res_status}")
                        break

                    if elapsed_sim >= timeout_s:
                        status = "timeout"
                        completion_s = elapsed_sim
                        if goal_handle is not None:
                            try:
                                goal_handle.cancel_goal_async()
                            except Exception:
                                pass
                        break

                if status == "unknown":
                    status = "timeout"
                    completion_s = max(0.0, mon.sim_t - float(mon.trial_t0 or mon.sim_t))
                    notes.append("wall_deadline_reached")
    finally:
        ctrl_cpu_val = None if is_blind else cpu_ctrl.mean()
        trk_cpu_val = cpu_trk.mean() if use_tracker else 0.0
        mon.destroy_node()
        rclpy.shutdown()
        _killpg(drv_proc)
        _killpg(sim_proc)
        drv_fh.close()
        sim_fh.close()
        shutil.rmtree(setup, ignore_errors=True)

    wall_s = time.perf_counter() - wall_t0
    sim_text = sim_log.read_text(encoding="utf-8", errors="replace") if sim_log.is_file() else ""
    acados_minstep = sim_text.count("ACADOS_MINSTEP")

    success = status == "succeeded"
    s_dyn = 0.0
    if success:
        clamped_t = min(3.0 * t_opt, max(completion_s, t_opt))
        s_dyn = t_opt / clamped_t

    solve_clean = [v for v in mon.solve_samples if math.isfinite(v)]
    solve_mean = statistics.fmean(solve_clean) if solve_clean else None
    solve_p95 = percentile(solve_clean, 95.0)
    solve_p99 = percentile(solve_clean, 99.0)
    solve_max = max(solve_clean) if solve_clean else None

    cbf_pct = (
        (100.0 * sum(1 for x in mon.cbf_intervened_flags if x) / len(mon.cbf_intervened_flags))
        if mon.cbf_intervened_flags
        else None
    )

    rms_lin_jerk, rms_ang_jerk = compute_rms_jerk(mon.cmd_samples)

    pose_hz = None
    if mon.pose_info_count >= 2 and mon.pose_info_t_start is not None and mon.pose_info_t_end is not None:
        dt_p = mon.pose_info_t_end - mon.pose_info_t_start
        if dt_p > 0.1:
            pose_hz = (mon.pose_info_count - 1) / dt_p

    cm_vacated = (
        statistics.fmean(mon.costmap_vacated_ratios) if mon.costmap_vacated_ratios else None
    )

    cpu_total = None
    if ctrl_cpu_val is not None:
        cpu_total = ctrl_cpu_val + (trk_cpu_val or 0.0)

    encounter_verified = math.isfinite(mon.min_dist_moving) and mon.min_dist_moving <= 2.0

    row = {
        "engine_commit": engine_commit(BENCH_ROOT),
        "suite": "jazzy-dynamic-jackal",
        "tier": CONTROLLER_TIER.get(controller, "unknown"),
        "scenario": scenario_name,
        "seed": seed,
        "controller": controller,
        "success": bool(success),
        "status": status,
        "collision_reason": mon.collision_reason,
        "S_dyn": round(s_dyn, 4),
        "completion_time_s": round(completion_s, 3),
        "min_clearance_dyn_m": None if not math.isfinite(mon.min_d_dyn) else round(mon.min_d_dyn, 4),
        "min_clearance_static_m": None if not math.isfinite(mon.min_d_static) else round(mon.min_d_static, 4),
        "min_ttc_s": None if not math.isfinite(mon.min_ttc) else round(mon.min_ttc, 3),
        "ttc_lt_1s_duration_s": round(mon.ttc_lt_1s_dur, 3),
        "rms_lin_jerk": None if rms_lin_jerk is None else round(rms_lin_jerk, 3),
        "rms_ang_jerk": None if rms_ang_jerk is None else round(rms_ang_jerk, 3),
        "solve_ms_mean": None if solve_mean is None else round(solve_mean, 3),
        "solve_ms_p95": None if solve_p95 is None else round(solve_p95, 3),
        "solve_ms_p99": None if solve_p99 is None else round(solve_p99, 3),
        "solve_ms_max": None if solve_max is None else round(solve_max, 3),
        "acados_minstep": int(acados_minstep),
        "cbf_intervened_pct": None if cbf_pct is None else round(cbf_pct, 2),
        "cpu_controller_pct": None if ctrl_cpu_val is None else round(ctrl_cpu_val, 2),
        "cpu_tracker_pct": None if trk_cpu_val is None else round(trk_cpu_val, 2),
        "cpu_total_pct": None if cpu_total is None else round(cpu_total, 2),
        "encounter_verified": bool(encounter_verified),
        "min_dist_while_obs_moving_m": (
            None if not math.isfinite(mon.min_dist_moving) else round(mon.min_dist_moving, 4)
        ),
        "obs_max_pos_err_m": round(mon.obs_max_pos_err, 5),
        "obs_worst_info": mon.obs_worst_info,
        "obs_max_abs_yaw_rad": round(mon.obs_max_abs_yaw, 5),
        "pose_info_hz": None if pose_hz is None else round(pose_hz, 1),
        "costmap_vacated_lethal_frac": None if cm_vacated is None else round(cm_vacated, 4),
        "costmap_marked_cells_max": int(mon.costmap_marked_max) if check_costmap_clearing else None,
        "dyn_obs_rx": int(mon.dyn_obs_rx_max),
        "dyn_obs_active_max": int(mon.dyn_obs_active_max),
        "dyn_obs_stale_pct": round(100.0 * mon.dyn_obs_stale_count / max(1, mon.health_count), 1) if mon.health_count else None,
        "last_health_state": mon.last_health_state,
        "last_health_reason": mon.last_health_reason,
        "wall_time_s": round(wall_s, 2),
        "environment": "SIMULATION",
        "notes": "; ".join(notes),
    }

    out_dir.mkdir(parents=True, exist_ok=True)
    trial_prefix = f"{controller}_{scenario_name}_s{seed}"
    (out_dir / f"{trial_prefix}.json").write_text(json.dumps(row, indent=2) + "\n", encoding="utf-8")

    trace = {
        "scenario": scenario_name,
        "seed": seed,
        "controller": controller,
        "tier": row["tier"],
        "status": status,
        "collision_reason": mon.collision_reason,
        "start": scenario["start"],
        "goal": goal_xyyaw,
        "obstacle_radius_m": OBS_RADIUS,
        "jackal_hx": JACKAL_HX,
        "jackal_hy": JACKAL_HY,
        "walls": walls,
        "samples": mon.trace_samples,
    }
    traces_dir = out_dir / "traces"
    traces_dir.mkdir(parents=True, exist_ok=True)
    (traces_dir / f"{trial_prefix}_trace.json").write_text(json.dumps(trace) + "\n", encoding="utf-8")

    print(json.dumps(row), flush=True)
    return row


# ---------------------------------------------------------------------------
# Host Orchestration, Statistics (Wilson CI + Exact Paired McNemar), Report
# ---------------------------------------------------------------------------


def _docker_run_trial(
    scenario: str,
    seed: int,
    controller: str,
    out_dir: Path,
    check_costmap_clearing: bool = False,
    worker_id: int = 0,
) -> dict[str, Any] | None:
    out_dir.mkdir(parents=True, exist_ok=True)
    rel_out = out_dir.resolve().relative_to(BENCH_ROOT.resolve())
    inside_out = f"/bench/{rel_out}"
    extra = " --check-costmap-clearing" if check_costmap_clearing else ""
    domain_id = 44 + int(worker_id)
    cmd = [
        "docker",
        "run",
        "--rm",
        "--shm-size=1g",
        "-e",
        "BENCH_INSIDE=1",
        "-e",
        f"ROS_DOMAIN_ID={domain_id}",
        "-e",
        f"GZ_PARTITION=dyn_w{int(worker_id)}",
        "-e",
        "FASTDDS_BUILTIN_TRANSPORTS=UDPv4",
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
        "source /bench/ws/jazzy/install/setup.bash && "
        f"python3 /bench/runners/run_dynamic_jazzy.py --inside "
        f"--scenario {scenario} --seed {seed} --controller {controller} --out {inside_out}{extra}; "
        f"rc=$?; chown {os.getuid()}:{os.getgid()} {inside_out} {inside_out}/traces {inside_out}/logs 2>/dev/null; "
        f"chown -R {os.getuid()}:{os.getgid()} {inside_out}/{controller}_{scenario}_s{seed}.json "
        f"{inside_out}/traces/{controller}_{scenario}_s{seed}_trace.json "
        f"{inside_out}/logs/{controller}_{scenario}_s{seed} 2>/dev/null; exit $rc",
    ]
    subprocess.call(cmd)
    p = out_dir / f"{controller}_{scenario}_s{seed}.json"
    if not p.is_file():
        return None
    return json.loads(p.read_text(encoding="utf-8"))


def wilson_ci(k: int, n: int, z: float = 1.959964) -> tuple[float, float]:
    if n <= 0:
        return 0.0, 0.0
    p = k / n
    denom = 1.0 + z * z / n
    center = (p + z * z / (2.0 * n)) / denom
    half = (z * math.sqrt((p * (1.0 - p) + z * z / (4.0 * n)) / n)) / denom
    return max(0.0, center - half), min(1.0, center + half)


def exact_mcnemar_p(b: int, c: int) -> float:
    """Exact two-sided paired McNemar p-value from discordant counts (b, c)."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(k + 1)) * (0.5**n)
    return min(1.0, 2.0 * tail)


def _fmt(v: Any, digits: int = 3) -> str:
    if v is None or v == "":
        return "n/a"
    if isinstance(v, float):
        return f"{v:.{digits}f}"
    return str(v)


def _mean_key(rows: list[dict], key: str) -> float | None:
    vals = [float(r[key]) for r in rows if r.get(key) not in (None, "")]
    return statistics.fmean(vals) if vals else None


def _summarize_arm(rows: list[dict[str, Any]]) -> dict[str, Any]:
    n = len(rows)
    succ_rows = [r for r in rows if r.get("success") is True]
    k = len(succ_rows)
    coll = sum(1 for r in rows if r.get("status") == "collided")
    to = sum(1 for r in rows if r.get("status") in ("timeout", "aborted"))
    ci_lo, ci_hi = wilson_ci(k, n)
    solve_max_vals = [float(r["solve_ms_max"]) for r in rows if r.get("solve_ms_max") not in (None, "")]
    return {
        "n": n,
        "succ": k,
        "rate_pct": (100.0 * k / n) if n else 0.0,
        "ci_lo_pct": 100.0 * ci_lo,
        "ci_hi_pct": 100.0 * ci_hi,
        "coll": coll,
        "timeout": to,
        "s_dyn": _mean_key(rows, "S_dyn"),
        # Completion time aggregated ONLY over succeeded trials.
        "time_succ_mean": _mean_key(succ_rows, "completion_time_s"),
        "min_clr_dyn": _mean_key(rows, "min_clearance_dyn_m"),
        "min_ttc": _mean_key(rows, "min_ttc_s"),
        "ttc_lt_1s": _mean_key(rows, "ttc_lt_1s_duration_s"),
        "rms_lin_jerk": _mean_key(rows, "rms_lin_jerk"),
        "solve_mean": _mean_key(rows, "solve_ms_mean"),
        "solve_p95": _mean_key(rows, "solve_ms_p95"),
        "solve_max": max(solve_max_vals) if solve_max_vals else None,
        "minstep": sum(int(r.get("acados_minstep") or 0) for r in rows),
        "cpu_ctrl": _mean_key(rows, "cpu_controller_pct"),
        "cpu_trk": _mean_key(rows, "cpu_tracker_pct"),
        "cpu_total": _mean_key(rows, "cpu_total_pct"),
    }


def write_report(
    rows: list[dict[str, Any]],
    report_path: Path = REPORT_PATH,
    csv_path: Path = CSV_PATH,
    *,
    rewrite_csv: bool = True,
) -> None:
    if rewrite_csv:
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        with csv_path.open("w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=CSV_FIELDS, extrasaction="ignore")
            w.writeheader()
            for r in rows:
                w.writerow({k: r.get(k, "") for k in CSV_FIELDS})

    by_arm: dict[str, list[dict[str, Any]]] = {c: [] for c in CONTROLLERS}
    for r in rows:
        if r.get("controller") in by_arm:
            by_arm[str(r["controller"])].append(r)

    sha = engine_commit(BENCH_ROOT)
    lines = [
        "# ROS 2 Jazzy + Clearpath Jackal Dynamic-Obstacle Benchmark Report",
        "",
        "**environment=SIMULATION** (Gazebo Harmonic + Clearpath Jackal 0.50 m/s, velocity-controlled non-kinematic cylinders, zero `SetEntityPose`).",
        "",
        f"- `engine_commit`: `{sha}`",
        "- Completion time (`Time succ s`) is aggregated **strictly over `succeeded` trials**.",
        "- Wilson 95% confidence intervals and exact two-sided paired McNemar p-values (`autotunempc_cbf_tracker` vs each baseline).",
        "",
        "## Headline Results — Real-Sensor Arms (Tier 1 & Tier 2)",
        "",
        "| Tier | Controller | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{dyn}$ | Time succ s | Min $d_{dyn}$ m | Solve mean/p95/max ms | MINSTEP | CPU ctrl/trk/tot % |",
        "|---|---|---|---:|---:|---:|---:|---:|---|---:|---|",
    ]
    for arm in ("autotunempc_cbf_tracker", "autotunempc_scan_only", "mppi", "rpp"):
        s = _summarize_arm(by_arm[arm])
        solve_s = (
            f"{_fmt(s['solve_mean'])}/{_fmt(s['solve_p95'])}/{_fmt(s['solve_max'])}"
            if s["solve_mean"] is not None
            else "n/a"
        )
        cpu_s = f"{_fmt(s['cpu_ctrl'], 1)} / {_fmt(s['cpu_trk'], 1)} / {_fmt(s['cpu_total'], 1)}"
        ci_s = f"{s['succ']}/{s['n']} ({s['rate_pct']:.1f}%, [{s['ci_lo_pct']:.1f}, {s['ci_hi_pct']:.1f}]%)"
        ms_s = str(s["minstep"]) if "autotunempc" in arm else "n/a"
        lines.append(
            f"| {CONTROLLER_TIER[arm]} | `{arm}` | {ci_s} | {s['coll']} | {s['timeout']} | "
            f"{_fmt(s['s_dyn'], 4)} | {_fmt(s['time_succ_mean'], 2)} | {_fmt(s['min_clr_dyn'], 3)} | "
            f"{solve_s} | {ms_s} | {cpu_s} |"
        )

    lines.extend(
        [
            "",
            "## Segregated Tier-3 Oracle Ablation (LOS-Gated Ground Truth)",
            "",
            "| Tier | Controller | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{dyn}$ | Time succ s | Min $d_{dyn}$ m | Solve mean/p95/max ms | MINSTEP | CPU ctrl/trk/tot % |",
            "|---|---|---|---:|---:|---:|---:|---:|---|---:|---|",
        ]
    )
    s_gt = _summarize_arm(by_arm["autotunempc_cbf_gt"])
    solve_gt = (
        f"{_fmt(s_gt['solve_mean'])}/{_fmt(s_gt['solve_p95'])}/{_fmt(s_gt['solve_max'])}"
        if s_gt["solve_mean"] is not None
        else "n/a"
    )
    cpu_gt = f"{_fmt(s_gt['cpu_ctrl'], 1)} / {_fmt(s_gt['cpu_trk'], 0.0 if s_gt['cpu_trk'] is None else 1) if s_gt['cpu_trk'] is not None else '0.0'} / {_fmt(s_gt['cpu_total'], 1)}"
    ci_gt = f"{s_gt['succ']}/{s_gt['n']} ({s_gt['rate_pct']:.1f}%, [{s_gt['ci_lo_pct']:.1f}, {s_gt['ci_hi_pct']:.1f}]%)"
    lines.append(
        f"| tier3 | `autotunempc_cbf_gt` | {ci_gt} | {s_gt['coll']} | {s_gt['timeout']} | "
        f"{_fmt(s_gt['s_dyn'], 4)} | {_fmt(s_gt['time_succ_mean'], 2)} | {_fmt(s_gt['min_clr_dyn'], 3)} | "
        f"{solve_gt} | {s_gt['minstep']} | {cpu_gt} |"
    )

    # Paired exact McNemar comparisons vs autotunempc_cbf_tracker.
    lines.extend(
        [
            "",
            "## Paired Exact McNemar Tests (`autotunempc_cbf_tracker` vs Other Arms)",
            "",
            "| Comparison | Paired N | Tracker-only wins (b) | Baseline-only wins (c) | Exact McNemar p-value |",
            "|---|---:|---:|---:|---:|",
        ]
    )
    trk_map = {(r["scenario"], int(r["seed"])): bool(r["success"]) for r in by_arm["autotunempc_cbf_tracker"]}
    for other in ("autotunempc_scan_only", "mppi", "rpp", "autotunempc_cbf_gt"):
        oth_map = {(r["scenario"], int(r["seed"])): bool(r["success"]) for r in by_arm[other]}
        common = sorted(set(trk_map) & set(oth_map))
        b = sum(1 for k in common if trk_map[k] and not oth_map[k])
        c = sum(1 for k in common if (not trk_map[k]) and oth_map[k])
        pval = exact_mcnemar_p(b, c)
        lines.append(f"| `cbf_tracker` vs `{other}` | {len(common)} | {b} | {c} | {pval:.4f} |")

    lines.extend(
        [
            "",
            "## Per-Scenario Breakdown",
            "",
            "| Scenario | Controller | Success | Coll | T/O | Mean $S_{dyn}$ | Time succ s | Min $d_{dyn}$ m |",
            "|---|---|---:|---:|---:|---:|---:|---:|",
        ]
    )
    for sc in SCENARIOS:
        for arm in CONTROLLERS:
            sub = [r for r in by_arm[arm] if r["scenario"] == sc]
            if not sub:
                continue
            s = _summarize_arm(sub)
            lines.append(
                f"| `{sc}` | `{arm}` | {s['succ']}/{s['n']} | {s['coll']} | {s['timeout']} | "
                f"{_fmt(s['s_dyn'], 4)} | {_fmt(s['time_succ_mean'], 2)} | {_fmt(s['min_clr_dyn'], 3)} |"
            )

    lines.append("")
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def _load_or_run(
    scenario: str,
    seed: int,
    controller: str,
    out_dir: Path,
    check_costmap: bool = False,
    max_retries: int = 2,
    worker_id: int = 0,
) -> dict[str, Any]:
    p = out_dir / f"{controller}_{scenario}_s{seed}.json"
    if p.is_file():
        row = json.loads(p.read_text(encoding="utf-8"))
        if row.get("status") in {"succeeded", "collided", "timeout", "aborted"} and (
            not check_costmap or row.get("costmap_vacated_lethal_frac") is not None or row.get("status") == "collided"
        ):
            print(f"SKIP {controller} {scenario} s{seed} status={row['status']}", flush=True)
            return row
    last_row = None
    for attempt in range(1, max_retries + 1):
        print(f"RUN {controller} {scenario} s{seed} (attempt {attempt}, w={worker_id})", flush=True)
        row = _docker_run_trial(
            scenario,
            seed,
            controller,
            out_dir,
            check_costmap_clearing=check_costmap,
            worker_id=worker_id,
        )
        last_row = row
        if row and row.get("status") in {"succeeded", "collided", "timeout", "aborted"}:
            return row
        print(f"RETRY bringup flake on {controller} {scenario} s{seed}: {row}", flush=True)
        time.sleep(2.0)
    if last_row is None:
        raise RuntimeError(f"Trial failed to produce JSON: {controller} {scenario} s{seed}")
    return last_row


def _run_batch(
    jobs: list[tuple[str, int, str, bool]],
    out_dir: Path,
    workers: int = 1,
) -> list[dict[str, Any]]:
    if workers <= 1 or len(jobs) <= 1:
        return [_load_or_run(sc, s, arm, out_dir, check_costmap=cm, worker_id=0) for sc, s, arm, cm in jobs]
    slots: queue.Queue[int] = queue.Queue()
    for w in range(workers):
        slots.put(w)

    def _run_one(job: tuple[str, int, str, bool]) -> dict[str, Any]:
        sc, s, arm, cm = job
        wid = slots.get()
        try:
            return _load_or_run(sc, s, arm, out_dir, check_costmap=cm, worker_id=wid)
        finally:
            slots.put(wid)

    with ThreadPoolExecutor(max_workers=workers) as ex:
        return list(ex.map(_run_one, jobs))


def run_verify_gates(gate_seeds: list[int], out_dir: Path, workers: int = 1) -> int:
    """Run all 4 Phase B hard verification gates (STOP before 250-trial sweep)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    all_rows: list[dict[str, Any]] = []
    wall_times: list[float] = []
    gate_results: dict[str, Any] = {}

    # Gate 0: Static audit confirming zero SetEntityPose in Phase B code.
    drv_txt = (BENCH_ROOT / "runners" / "dynamic_obstacle_driver_jazzy.py").read_text(encoding="utf-8")
    no_teleport = ("SetEntityPose" not in drv_txt.replace("Zero SetEntityPose", "")) and (
        "set_pose" not in drv_txt
    )
    gate_results["no_set_entity_pose"] = bool(no_teleport)

    # Gate 1: Blind-Bulldozer Anti-Gaming Gate (10/10 seeds in every scenario).
    print("\n=== GATE 1: Blind-Bulldozer Anti-Gaming Gate (10/10 seeds x 5 scenarios) ===", flush=True)
    blind_jobs = [(sc, s, "blind_bulldozer", False) for sc in SCENARIOS for s in range(10)]
    blind_rows = _run_batch(blind_jobs, out_dir, workers=workers)
    all_rows.extend(blind_rows)
    for row in blind_rows:
        wall_times.append(float(row.get("wall_time_s") or 0.0))
    blind_summary: dict[str, dict[str, Any]] = {}
    blind_pass = True
    for sc in SCENARIOS:
        sub = [r for r in blind_rows if r["scenario"] == sc]
        coll = sum(1 for r in sub if r["status"] == "collided")
        blind_summary[sc] = {"collided": coll, "total": 10, "pass": coll == 10}
        if coll != 10:
            blind_pass = False
        print(f"  blind_bulldozer {sc}: {coll}/10 collided", flush=True)
    gate_results["blind_bulldozer"] = {"pass": blind_pass, "scenarios": blind_summary}

    # Gate 2, 3, 4: Real-sensor arms + Tier 3 GT on gate_seeds across all 5 scenarios.
    print(f"\n=== GATES 2-4: Physics/Yaw-Lock, Costmap Clearing, Solvability (seeds={gate_seeds}) ===", flush=True)
    nav_jobs = [
        (sc, s, arm, arm == "mppi")
        for sc in SCENARIOS
        for arm in CONTROLLERS
        for s in gate_seeds
    ]
    nav_rows = _run_batch(nav_jobs, out_dir, workers=workers)
    all_rows.extend(nav_rows)
    for row in nav_rows:
        wall_times.append(float(row.get("wall_time_s") or 0.0))

    # Evaluate Gate 2: Cylinder Physics & Yaw-Lock on collision-free runs.
    clean_runs = [r for r in nav_rows if r["status"] != "collided"]
    max_pos_err = max((float(r["obs_max_pos_err_m"]) for r in clean_runs), default=999.0)
    max_abs_yaw = max((float(r["obs_max_abs_yaw_rad"]) for r in clean_runs), default=999.0)
    phys_pass = bool(clean_runs) and max_pos_err < 0.05 and max_abs_yaw < 0.05 and no_teleport
    gate_results["cylinder_physics_yaw_lock"] = {
        "pass": phys_pass,
        "clean_runs": len(clean_runs),
        "max_pos_err_m": round(max_pos_err, 5),
        "max_abs_yaw_rad": round(max_abs_yaw, 5),
    }

    # Evaluate Gate 3: Costmap Clearing & Baseline Fairness (mppi vacated lethal fraction).
    mppi_rows = [r for r in nav_rows if r["controller"] == "mppi"]
    cm_vals = [float(r["costmap_vacated_lethal_frac"]) for r in mppi_rows if r.get("costmap_vacated_lethal_frac") is not None]
    cm_marked = [int(r.get("costmap_marked_cells_max") or 0) for r in mppi_rows if r.get("costmap_marked_cells_max") is not None]
    cm_mean = statistics.fmean(cm_vals) if cm_vals else None
    cm_max = max(cm_vals) if cm_vals else None
    cm_pass = (cm_mean is not None) and (cm_mean < 0.05) and (max(cm_marked, default=0) > 50)
    gate_results["costmap_clearing_and_mppi"] = {
        "pass": cm_pass,
        "samples": len(cm_vals),
        "costmap_marked_cells_max": max(cm_marked, default=0),
        "vacated_lethal_frac_mean": None if cm_mean is None else round(cm_mean, 4),
        "vacated_lethal_frac_max": None if cm_max is None else round(cm_max, 4),
        "mppi_successes": f"{sum(1 for r in mppi_rows if r['success'])}/{len(mppi_rows)}",
    }

    # Evaluate Gate 4: Solvability + Solver RT Bounds.
    solv_table: dict[str, dict[str, Any]] = {}
    solv_pass = True
    mpc_rows = [r for r in nav_rows if "autotunempc" in r["controller"]]
    total_minstep = sum(int(r.get("acados_minstep") or 0) for r in mpc_rows)
    max_solve_all = max((float(r["solve_ms_max"]) for r in mpc_rows if r.get("solve_ms_max") is not None), default=0.0)
    rt_pass = (total_minstep == 0) and (max_solve_all < 12.0)

    for sc in SCENARIOS:
        sc_entry: dict[str, Any] = {}
        real_rates = []
        for arm in ("autotunempc_cbf_tracker", "autotunempc_scan_only", "mppi", "rpp"):
            sub = [r for r in nav_rows if r["scenario"] == sc and r["controller"] == arm]
            rate = sum(1 for r in sub if r["success"]) / max(1, len(sub))
            sc_entry[arm] = f"{sum(1 for r in sub if r['success'])}/{len(sub)} ({100*rate:.0f}%)"
            real_rates.append(rate)
        gt_sub = [r for r in nav_rows if r["scenario"] == sc and r["controller"] == "autotunempc_cbf_gt"]
        gt_rate = sum(1 for r in gt_sub if r["success"]) / max(1, len(gt_sub))
        sc_entry["autotunempc_cbf_gt"] = f"{sum(1 for r in gt_sub if r['success'])}/{len(gt_sub)} ({100*gt_rate:.0f}%)"
        best_real = max(real_rates) if real_rates else 0.0
        sc_ok = (best_real >= 0.70) and (gt_rate >= 0.90)
        sc_entry["pass"] = sc_ok
        if not sc_ok:
            solv_pass = False
        solv_table[sc] = sc_entry

    tracker_rows = [r for r in nav_rows if r["controller"] == "autotunempc_cbf_tracker"]
    trk_cpus = [float(r["cpu_tracker_pct"]) for r in tracker_rows if r.get("cpu_tracker_pct") is not None]
    trk_cpu_mean = statistics.fmean(trk_cpus) if trk_cpus else None
    trk_cpu_pass = (trk_cpu_mean is not None) and (trk_cpu_mean < 4.0)

    gate_results["solvability_and_rt"] = {
        "pass": solv_pass and rt_pass and trk_cpu_pass,
        "solvability_pass": solv_pass,
        "rt_pass": rt_pass,
        "tracker_cpu_pass": trk_cpu_pass,
        "cpu_tracker_pct_mean": None if trk_cpu_mean is None else round(trk_cpu_mean, 2),
        "total_acados_minstep": total_minstep,
        "max_solve_ms": round(max_solve_all, 3),
        "scenarios": solv_table,
    }

    avg_wall_blind = statistics.fmean(
        [float(r["wall_time_s"]) for r in all_rows if r["controller"] == "blind_bulldozer"]
    )
    avg_wall_nav = statistics.fmean([float(r["wall_time_s"]) for r in nav_rows]) if nav_rows else 0.0
    gate_results["avg_wall_time_s"] = {
        "blind_bulldozer": round(avg_wall_blind, 2),
        "nav2_trial": round(avg_wall_nav, 2),
        "all_trials": round(statistics.fmean(wall_times), 2) if wall_times else 0.0,
    }
    all_pass = blind_pass and phys_pass and cm_pass and solv_pass and rt_pass and trk_cpu_pass
    gate_results["all_gates_passed"] = all_pass

    (out_dir / "verify_gates_summary.json").write_text(json.dumps(gate_results, indent=2) + "\n", encoding="utf-8")
    write_report(nav_rows, out_dir / "verify_gates_report.md", out_dir / "verify_gates_trials.csv")
    print("\n=== VERIFY GATES SUMMARY ===", flush=True)
    print(json.dumps(gate_results, indent=2), flush=True)
    return 0 if all_pass else 1


def run_full_sweep(
    scenarios: list[str],
    seeds: list[int],
    controllers: list[str],
    out_dir: Path,
    workers: int = 1,
) -> int:
    """Resumable full benchmark sweep with parallel worker support and incremental report updates."""
    out_dir.mkdir(parents=True, exist_ok=True)
    jobs = [(sc, s, arm, False) for sc in scenarios for s in seeds for arm in controllers]
    total = len(jobs)
    rows: list[dict[str, Any]] = []
    lock = threading.Lock()
    slots: queue.Queue[int] = queue.Queue()
    for i in range(max(1, workers)):
        slots.put(i)

    def _run_one(job: tuple[str, int, str, bool]) -> dict[str, Any]:
        sc, s, arm, cm = job
        wid = slots.get()
        try:
            row = _load_or_run(sc, s, arm, out_dir, check_costmap=cm, worker_id=wid)
            with lock:
                rows.append(row)
                done = len(rows)
                write_report(rows, out_dir / "dynamic_jazzy_report.md", out_dir / "dynamic_jazzy_trials.csv")
                write_report(rows, REPORT_PATH, CSV_PATH)
                print(
                    f"[SWEEP {done}/{total}] {arm} {sc} s{s}: status={row.get('status')} "
                    f"S_dyn={row.get('S_dyn')} d_dyn={row.get('min_clearance_dyn_m')} "
                    f"cpu={row.get('cpu_total_pct')}%",
                    flush=True,
                )
            return row
        finally:
            slots.put(wid)

    if workers <= 1:
        for job in jobs:
            _run_one(job)
    else:
        with ThreadPoolExecutor(max_workers=workers) as ex:
            list(ex.map(_run_one, jobs))

    print(f"SWEEP COMPLETE: {len(rows)}/{total} trials written to {out_dir}", flush=True)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--inside", action="store_true")
    parser.add_argument("--verify-gates", action="store_true")
    parser.add_argument("--gate-seeds", default="0,3,6,9")
    parser.add_argument("--scenario", default="")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--controller", default="")
    parser.add_argument("--scenarios", default=",".join(SCENARIOS))
    parser.add_argument("--seeds", default="0,1,2,3,4,5,6,7,8,9")
    parser.add_argument("--controllers", default=",".join(CONTROLLERS))
    parser.add_argument("--out", "--out-dir", dest="out", type=Path, default=None)
    parser.add_argument("--check-costmap-clearing", action="store_true")
    parser.add_argument("--report-only", action="store_true")
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()

    out_path = args.out if args.out is not None else (GATES_DIR if args.verify_gates else RAW_DIR)

    if args.inside or _in_container():
        if not args.scenario or not args.controller:
            raise SystemExit("--inside requires --scenario and --controller")
        _run_trial_inside(
            args.scenario,
            args.seed,
            args.controller,
            out_path,
            check_costmap_clearing=args.check_costmap_clearing,
        )
        return 0

    if args.report_only:
        rows = [
            json.loads(p.read_text(encoding="utf-8"))
            for p in sorted(out_path.glob("*.json"))
            if not p.name.endswith("_summary.json") and not p.name.endswith("_trace.json")
        ]
        write_report(
            rows,
            out_path / "dynamic_jazzy_report.md",
            out_path / "dynamic_jazzy_trials.csv",
            rewrite_csv=False,
        )
        write_report(rows, REPORT_PATH, CSV_PATH, rewrite_csv=False)
        print(f"Wrote {REPORT_PATH} and {out_path / 'dynamic_jazzy_report.md'} ({len(rows)} trials; CSVs untouched)")
        return 0

    if args.verify_gates:
        gate_seeds = [int(x) for x in args.gate_seeds.split(",") if x.strip()]
        return run_verify_gates(gate_seeds, out_path, workers=max(1, args.workers))

    if args.scenario and args.controller:
        _docker_run_trial(
            args.scenario,
            args.seed,
            args.controller,
            out_path,
            check_costmap_clearing=args.check_costmap_clearing,
        )
        return 0

    scenarios = [s.strip() for s in args.scenarios.split(",") if s.strip()]
    seeds = [int(x) for x in args.seeds.split(",") if x.strip()]
    controllers = [c.strip() for c in args.controllers.split(",") if c.strip()]
    return run_full_sweep(scenarios, seeds, controllers, out_path, workers=max(1, args.workers))


if __name__ == "__main__":
    raise SystemExit(main())
