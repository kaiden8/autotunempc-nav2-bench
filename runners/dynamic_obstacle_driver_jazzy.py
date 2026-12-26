#!/usr/bin/env python3
"""Velocity-controlled Gazebo Harmonic dynamic-obstacle driver for ROS 2 Jazzy.

SIMULATION ONLY. Drives non-kinematic dynamic cylinders strictly via
gz-sim-velocity-control-system (/model/dyn_obs_i/cmd_vel). Zero SetEntityPose.

Harmonic VelocityControl interprets linear.x/y in each cylinder's local body
frame, so this driver reads live (x, y, yaw) from /world/<world>/pose/info,
computes world-frame v_world = v_ref(t) + kp * (p_ref(t) - p_gz), rotates
v_world by R(-yaw) into body frame, and applies yaw-lock
angular.z = clamp(-4.0 * wrap(yaw), -2.0, 2.0).

Also publishes LOS-gated (range <= 5.0 m and raycast-unoccluded against static
walls) /mpc/dynamic_obstacles_gt as sensor_msgs/PointCloud2 (odom frame) and
reference telemetry on /dynamic_obstacles/ref_state.
"""

from __future__ import annotations

import argparse
import json
import math
import struct
import sys
import threading
from collections import deque
from pathlib import Path
from typing import Any

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String

_STRUCT_6F = struct.Struct("<6f")
POINT_STEP = 24
OBS_RADIUS = 0.25


def _wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _segment_intersects_aabb(
    x0: float, y0: float, x1: float, y1: float, cx: float, cy: float, sx: float, sy: float
) -> bool:
    """Slab intersection test between line segment (x0,y0)->(x1,y1) and AABB."""
    xmin = cx - 0.5 * sx
    xmax = cx + 0.5 * sx
    ymin = cy - 0.5 * sy
    ymax = cy + 0.5 * sy
    dx = x1 - x0
    dy = y1 - y0
    tmin = 0.0
    tmax = 1.0
    for p0, d, lo, hi in ((x0, dx, xmin, xmax), (y0, dy, ymin, ymax)):
        if abs(d) < 1.0e-12:
            if p0 < lo or p0 > hi:
                return False
        else:
            t1 = (lo - p0) / d
            t2 = (hi - p0) / d
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return False
    return True


def _los_unoccluded(rx: float, ry: float, ox: float, oy: float, walls: list[dict]) -> bool:
    for w in walls:
        if _segment_intersects_aabb(rx, ry, ox, oy, w["cx"], w["cy"], w["sx"], w["sy"]):
            return False
    return True


def _pack_pc2(obstacles: list[tuple[float, float, float, float, float]], frame_id: str, stamp: TimeMsg) -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(obstacles)
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step = POINT_STEP
    msg.row_step = POINT_STEP * msg.width
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="radius", offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name="vx", offset=16, datatype=PointField.FLOAT32, count=1),
        PointField(name="vy", offset=20, datatype=PointField.FLOAT32, count=1),
    ]
    buf = bytearray(msg.row_step)
    for i, (ox, oy, rad, vx, vy) in enumerate(obstacles):
        _STRUCT_6F.pack_into(buf, i * POINT_STEP, float(ox), float(oy), 0.0, float(rad), float(vx), float(vy))
    msg.data = bytes(buf)
    return msg


def _eval_pingpong_dwell_y(obs: dict, t: float) -> tuple[float, float, float, float]:
    x = float(obs["x0"])
    y_min = float(obs["y_min"])
    y_max = float(obs["y_max"])
    speed = float(obs["speed"])
    dwell = float(obs.get("dwell_s", 0.60))
    phase = float(obs.get("phase_s", 0.0))
    span = y_max - y_min
    leg = span / speed
    half = leg + dwell
    cyc = 2.0 * half
    u = (t + phase) % cyc
    if u < leg:
        return x, y_min + speed * u, 0.0, speed
    if u < half:
        return x, y_max, 0.0, 0.0
    u2 = u - half
    if u2 < leg:
        return x, y_max - speed * u2, 0.0, -speed
    return x, y_min, 0.0, 0.0


def _eval_line_pingpong(obs: dict, t: float) -> tuple[float, float, float, float]:
    p0 = obs["p0"]
    p1 = obs["p1"]
    speed = float(obs["speed"])
    phase = float(obs.get("phase_s", 0.0))
    dx = float(p1[0]) - float(p0[0])
    dy = float(p1[1]) - float(p0[1])
    dist = math.hypot(dx, dy)
    if dist < 1.0e-6:
        return float(p0[0]), float(p0[1]), 0.0, 0.0
    ux, uy = dx / dist, dy / dist
    leg = dist / speed
    cyc = 2.0 * leg
    u = (t + phase) % cyc
    if u <= leg:
        s_frac = u / leg
        sign = 1.0
    else:
        s_frac = 1.0 - (u - leg) / leg
        sign = -1.0
    # Smooth 0.4 s turnaround near endpoints (u near 0 or leg) while keeping constant speed in the middle.
    tau_end = min(0.08, 0.40 / max(leg, 1.0e-3))
    if s_frac < tau_end:
        w = s_frac / tau_end
        s_smooth = 0.5 * tau_end * w * w
        ds_du = (w / leg) * sign
    elif s_frac > 1.0 - tau_end:
        w = (1.0 - s_frac) / tau_end
        s_smooth = 1.0 - 0.5 * tau_end * w * w
        ds_du = (w / leg) * sign
    else:
        # Linear middle region shifted so midpoint s_frac=0.5 maps identically to s_smooth=0.5.
        s_smooth = 0.5 + (s_frac - 0.5) * (1.0 - tau_end) / (1.0 - 2.0 * tau_end)
        ds_du = ((1.0 - tau_end) / (1.0 - 2.0 * tau_end) / leg) * sign
    v_mag = dist * ds_du
    return float(p0[0]) + s_smooth * dx, float(p0[1]) + s_smooth * dy, ux * v_mag, uy * v_mag


def _eval_polyline(waypoints: list[list[float]], speed: float, t_move: float) -> tuple[float, float, float, float]:
    if t_move <= 0.0 or len(waypoints) < 2:
        return float(waypoints[0][0]), float(waypoints[0][1]), 0.0, 0.0
    rem = speed * t_move
    for i in range(len(waypoints) - 1):
        x0, y0 = float(waypoints[i][0]), float(waypoints[i][1])
        x1, y1 = float(waypoints[i + 1][0]), float(waypoints[i + 1][1])
        dx, dy = x1 - x0, y1 - y0
        seg = math.hypot(dx, dy)
        if seg < 1.0e-6:
            continue
        if rem <= seg:
            ux, uy = dx / seg, dy / seg
            return x0 + ux * rem, y0 + uy * rem, ux * speed, uy * speed
        rem -= seg
    return float(waypoints[-1][0]), float(waypoints[-1][1]), 0.0, 0.0


class DynamicObstacleDriverJazzy(Node):
    def __init__(self, scenario: dict[str, Any], seed_spec: dict[str, Any]) -> None:
        super().__init__("dynamic_obstacle_driver_jazzy")
        self._world = str(scenario["world"])
        self._walls: list[dict] = list(scenario["walls"])
        self._obs_radius = float(scenario.get("obstacle_radius_m", OBS_RADIUS))
        self._obs_specs: list[dict[str, Any]] = list(seed_spec["obstacles"])

        self._sim_t = 0.0
        self._clock_msg = TimeMsg()
        self._enabled = False
        self._t0: float | None = None
        self._last_tick_t: float | None = None

        self._lock = threading.Lock()
        self._robot_pose: tuple[float, float, float] | None = None
        self._last_odom: tuple[float, float, float, float] | None = None  # (t_odom, ox, oy, oyaw)
        self._last_odom_tf_t: float = -1.0
        self._t_odom_from_world: tuple[float, float, float, float] | None = None  # (cos, sin, tx, ty)
        self._robot_prev: tuple[float, float, float] | None = None  # (t, x, y)
        self._robot_vel: tuple[float, float] = (0.0, 0.0)
        self._robot_hist: deque[tuple[float, float, float, float, float, float]] = deque(maxlen=400)

        self._obs_poses: dict[str, tuple[float, float, float]] = {}
        self._trigger_t: dict[str, float] = {}
        self._cut_state: dict[str, dict[str, Any]] = {}
        self._sfm_state: dict[str, dict[str, Any]] = {}

        for obs in self._obs_specs:
            name = str(obs["name"])
            x0, y0 = float(obs["x0"]), float(obs["y0"])
            self._obs_poses[name] = (x0, y0, 0.0)
            if obs["mode"] == "sfm_worker":
                wps = obs["waypoints"]
                dx = float(wps[1][0]) - x0
                dy = float(wps[1][1]) - y0
                d = max(1.0e-6, math.hypot(dx, dy))
                spd = float(obs["speed"])
                self._sfm_state[name] = {
                    "x": x0,
                    "y": y0,
                    "vx": spd * dx / d,
                    "vy": spd * dy / d,
                    "goal_idx": 1,
                }
            elif obs["mode"] == "cut_in_stop_exit":
                self._cut_state[name] = {
                    "phase": "idle",
                    "cruise_t0": None,
                    "cut_t0": None,
                    "cut_start_xy": (x0, y0),
                }

        self._cmd_pubs = {
            str(obs["name"]): self.create_publisher(Twist, f"/model/{obs['name']}/cmd_vel", 10)
            for obs in self._obs_specs
        }
        gt_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        self._gt_pub = self.create_publisher(PointCloud2, "/mpc/dynamic_obstacles_gt", gt_qos)
        self._ref_pub = self.create_publisher(String, "/dynamic_obstacles/ref_state", 10)

        self.create_subscription(Bool, "/dynamic_obstacles/enable", self._on_enable, 10)
        self.create_subscription(Odometry, "/platform/odom/filtered", self._on_odom, 20)

        self._gz_node = GzNode()
        if not self._gz_node.subscribe(Pose_V, f"/world/{self._world}/pose/info", self._on_gz_pose_v):
            self.get_logger().error(f"Failed to subscribe to gz /world/{self._world}/pose/info")

        # 50 Hz control + telemetry loop.
        self.create_timer(0.02, self._tick)
        self.get_logger().info(
            f"dynamic_obstacle_driver_jazzy ready world={self._world} seed={seed_spec['seed']} "
            f"n_obs={len(self._obs_specs)}"
        )

    def _update_odom_world_tf_unlocked(self) -> None:
        """Compute exact SE(2) T_{odom<-world} at matching timestamp of latest /platform/odom/filtered."""
        if self._last_odom is None or not self._robot_hist:
            return
        t_o, ox, oy, oyaw = self._last_odom
        if t_o <= self._last_odom_tf_t:
            return
        if t_o > self._robot_hist[-1][0] + 0.002:
            # Wait for next Pose_V sample to bracket t_o accurately (unless no TF yet).
            if self._t_odom_from_world is not None:
                return
            rec = self._robot_hist[-1]
            wx, wy, wyaw = rec[1], rec[2], rec[3]
        elif t_o <= self._robot_hist[0][0]:
            rec = self._robot_hist[0]
            wx, wy, wyaw = rec[1], rec[2], rec[3]
        else:
            # Find bracketing Pose_V samples around t_o.
            hi = self._robot_hist[-1]
            lo = hi
            for rec in reversed(self._robot_hist):
                if rec[0] <= t_o:
                    lo = rec
                    break
                hi = rec
            dt = hi[0] - lo[0]
            if dt > 1.0e-6:
                a = max(0.0, min(1.0, (t_o - lo[0]) / dt))
                wx = lo[1] + a * (hi[1] - lo[1])
                wy = lo[2] + a * (hi[2] - lo[2])
                wyaw = _wrap_angle(lo[3] + a * _wrap_angle(hi[3] - lo[3]))
            else:
                wx, wy, wyaw = lo[1], lo[2], lo[3]
            self._last_odom_tf_t = t_o

        dtheta = _wrap_angle(oyaw - wyaw)
        c, s = math.cos(dtheta), math.sin(dtheta)
        tx = ox - (c * wx - s * wy)
        ty = oy - (s * wx + c * wy)
        self._t_odom_from_world = (c, s, tx, ty)

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        t_o = float(msg.header.stamp.sec) + 1.0e-9 * float(msg.header.stamp.nanosec)
        with self._lock:
            if t_o <= 0.0:
                t_o = self._sim_t
            self._last_odom = (t_o, float(p.x), float(p.y), float(yaw))
            self._update_odom_world_tf_unlocked()

    def _on_enable(self, msg: Bool) -> None:
        with self._lock:
            if msg.data and not self._enabled:
                self._enabled = True
                self._t0 = self._sim_t
                self._last_tick_t = self._sim_t
                self.get_logger().info(f"Dynamic obstacles enabled at sim_t={self._sim_t:.3f}s")

    def _on_gz_pose_v(self, msg: Pose_V) -> None:
        sec = int(msg.header.stamp.sec)
        nsec = int(msg.header.stamp.nsec)
        t_msg = float(sec) + 1.0e-9 * float(nsec)
        with self._lock:
            if t_msg > 0.0:
                self._sim_t = t_msg
                self._clock_msg = TimeMsg(sec=sec, nanosec=nsec)
            t_use = self._sim_t
            for pose in msg.pose:
                name = str(pose.name)
                if name == "robot":
                    x = float(pose.position.x)
                    y = float(pose.position.y)
                    yaw = _quat_to_yaw(pose.orientation)
                    self._robot_pose = (x, y, yaw)
                    if self._robot_prev is not None:
                        dt = t_use - self._robot_prev[0]
                        if dt > 0.005:
                            self._robot_vel = ((x - self._robot_prev[1]) / dt, (y - self._robot_prev[2]) / dt)
                            self._robot_prev = (t_use, x, y)
                    else:
                        self._robot_prev = (t_use, x, y)
                    self._robot_hist.append((t_use, x, y, yaw, self._robot_vel[0], self._robot_vel[1]))
                    self._update_odom_world_tf_unlocked()
                elif name in self._obs_poses:
                    x = float(pose.position.x)
                    y = float(pose.position.y)
                    yaw = _quat_to_yaw(pose.orientation)
                    self._obs_poses[name] = (x, y, yaw)

    def _delayed_robot_state(self, delay_s: float) -> tuple[float, float, float, float] | None:
        with self._lock:
            if not self._robot_hist:
                return None
            target_t = self._sim_t - delay_s
            for rec in reversed(self._robot_hist):
                if rec[0] <= target_t:
                    return rec[1], rec[2], rec[4], rec[5]
            r = self._robot_hist[0]
            return r[1], r[2], r[4], r[5]

    def _eval_cut_in(self, obs: dict, t: float) -> tuple[float, float, float, float]:
        name = str(obs["name"])
        st = self._cut_state[name]
        x0, y0 = float(obs["x0"]), float(obs["y0"])
        rx = None if self._robot_pose is None else self._robot_pose[0]
        cruise_v = float(obs["cruise_speed"])
        x_cruise_trig = float(obs["cruise_trigger_robot_x"])
        x_cut_trig = float(obs["cut_trigger_robot_x"])
        tx, ty = float(obs["cut_target"][0]), float(obs["cut_target"][1])
        cut_dur = float(obs["cut_duration_s"])
        stop_dur = float(obs["stop_duration_s"])
        ex, ey = float(obs["exit_target"][0]), float(obs["exit_target"][1])
        exit_v = float(obs["exit_speed"])

        if st["phase"] == "idle":
            if rx is not None and rx >= x_cruise_trig:
                st["phase"] = "cruise"
                st["cruise_t0"] = t
            else:
                return x0, y0, 0.0, 0.0

        if st["phase"] == "cruise":
            dt_c = max(0.0, t - float(st["cruise_t0"]))
            cx = min(tx - 0.50, x0 + cruise_v * dt_c)
            if rx is not None and rx >= x_cut_trig:
                st["phase"] = "cut_in"
                st["cut_t0"] = t
                st["cut_start_xy"] = (cx, y0)
            else:
                vx = cruise_v if cx < tx - 0.50 else 0.0
                return cx, y0, vx, 0.0

        dt_cut = max(0.0, t - float(st["cut_t0"]))
        sx, sy = st["cut_start_xy"]
        if dt_cut < cut_dur:
            # Smooth minimum-jerk / cosine ease-in-out so cylinder acceleration stays crisp & trackable.
            tau = dt_cut / cut_dur
            s_pos = 0.5 * (1.0 - math.cos(math.pi * tau))
            s_vel = 0.5 * math.pi * math.sin(math.pi * tau) / cut_dur
            return (
                sx + (tx - sx) * s_pos,
                sy + (ty - sy) * s_pos,
                (tx - sx) * s_vel,
                (ty - sy) * s_vel,
            )

        if dt_cut < cut_dur + stop_dur:
            return tx, ty, 0.0, 0.0

        dt_ex = dt_cut - (cut_dur + stop_dur)
        dx, dy = ex - tx, ey - ty
        dist = math.hypot(dx, dy)
        if dist < 1.0e-6:
            return ex, ey, 0.0, 0.0
        travel = exit_v * dt_ex
        if travel >= dist:
            return ex, ey, 0.0, 0.0
        ux, uy = dx / dist, dy / dist
        return tx + ux * travel, ty + uy * travel, ux * exit_v, uy * exit_v

    def _step_sfm(
        self, obs: dict, dt: float, all_refs: dict[str, tuple[float, float, float, float]]
    ) -> tuple[float, float, float, float]:
        name = str(obs["name"])
        st = self._sfm_state[name]
        x, y, vx, vy = float(st["x"]), float(st["y"]), float(st["vx"]), float(st["vy"])
        wps = obs["waypoints"]
        gx, gy = float(wps[st["goal_idx"]][0]), float(wps[st["goal_idx"]][1])
        if math.hypot(gx - x, gy - y) < 0.35:
            st["goal_idx"] = 1 - int(st["goal_idx"])
            gx, gy = float(wps[st["goal_idx"]][0]), float(wps[st["goal_idx"]][1])

        v_pref = float(obs["speed"])
        a_max = float(obs.get("a_max", 0.60))
        fov_half = math.radians(float(obs.get("fov_half_deg", 100.0)))
        delay_s = float(obs.get("reaction_delay_s", 0.40))
        avoid_share = float(obs.get("avoidance_share", 0.30))
        min_d_ij = float(obs.get("inter_agent_min_d", 1.40))
        xmin, xmax, ymin, ymax = [float(v) for v in obs.get("bounds", [-0.3, 8.8, -4.5, 4.5])]

        dgx, dgy = gx - x, gy - y
        dg = max(1.0e-6, math.hypot(dgx, dgy))
        v_des_x = v_pref * dgx / dg
        v_des_y = v_pref * dgy / dg
        ax = (v_des_x - vx) / 0.60
        ay = (v_des_y - vy) / 0.60

        # Bounded-reactive robot social force: ±100 deg FOV, 0.40 s delay, 30% avoidance share.
        rob = self._delayed_robot_state(delay_s)
        if rob is not None:
            rx, ry, _rvx, _rvy = rob
            to_rx, to_ry = rx - x, ry - y
            d_rob = math.hypot(to_rx, to_ry)
            spd_now = math.hypot(vx, vy)
            heading = math.atan2(vy, vx) if spd_now > 0.05 else math.atan2(dgy, dgx)
            bearing = _wrap_angle(math.atan2(to_ry, to_rx) - heading)
            if abs(bearing) <= fov_half and 1.0e-3 < d_rob < 2.60:
                ux, uy = -to_rx / d_rob, -to_ry / d_rob
                # Lateral pass direction + mild radial push, scaled by 0.30 avoidance share.
                mag = avoid_share * 1.40 * math.exp(-(d_rob - 0.65) / 0.70)
                tx, ty = -uy, ux
                if tx * dgx + ty * dgy < 0.0:
                    tx, ty = -tx, -ty
                ax += mag * (0.65 * ux + 0.35 * tx)
                ay += mag * (0.65 * uy + 0.35 * ty)

        # Inter-agent repulsion enforcing d_ij >= 1.40 m against all other cylinders (predictive + radial).
        rep_ax, rep_ay = 0.0, 0.0
        for other_name, (ox, oy, ovx, ovy) in all_refs.items():
            if other_name == name:
                continue
            # Look ahead 0.8 s to steer early within a_max = 0.60 m/s^2.
            dx = x - ox
            dy = y - oy
            dij = math.hypot(dx, dy)
            px = (x + 0.8 * vx) - (ox + 0.8 * ovx)
            py = (y + 0.8 * vy) - (oy + 0.8 * ovy)
            dp = math.hypot(px, py)
            d_eff = min(dij, dp)
            if 1.0e-4 < d_eff < min_d_ij + 1.40:
                ux, uy = (dx / dij, dy / dij) if dij <= dp and dij > 1.0e-4 else (px / max(dp, 1e-4), py / max(dp, 1e-4))
                pen = max(0.0, min_d_ij - d_eff)
                force = 3.0 * pen + 0.75 * math.exp(-(d_eff - min_d_ij) / 0.55)
                rep_ax += force * ux
                rep_ay += force * uy
        if math.hypot(rep_ax, rep_ay) > 0.35:
            # Prioritize inter-agent clearance over goal pull when another cylinder is nearby.
            ax = 0.25 * ax + rep_ax
            ay = 0.25 * ay + rep_ay
        else:
            ax += rep_ax
            ay += rep_ay

        # Soft wall boundary keep-in.
        if x < xmin + 0.45:
            ax += 2.5 * (xmin + 0.45 - x)
        elif x > xmax - 0.45:
            ax -= 2.5 * (x - (xmax - 0.45))
        if y < ymin + 0.45:
            ay += 2.5 * (ymin + 0.45 - y)
        elif y > ymax - 0.45:
            ay -= 2.5 * (y - (ymax - 0.45))

        anorm = math.hypot(ax, ay)
        if anorm > a_max:
            ax *= a_max / anorm
            ay *= a_max / anorm

        vx += ax * dt
        vy += ay * dt
        vnorm = math.hypot(vx, vy)
        v_cap = v_pref + 0.15
        if vnorm > v_cap:
            vx *= v_cap / vnorm
            vy *= v_cap / vnorm
        x_next = x + vx * dt
        y_next = y + vy * dt
        if x_next <= xmin:
            x_next = xmin
            if vx < 0.0:
                vx = 0.0
        elif x_next >= xmax:
            x_next = xmax
            if vx > 0.0:
                vx = 0.0
        if y_next <= ymin:
            y_next = ymin
            if vy < 0.0:
                vy = 0.0
        elif y_next >= ymax:
            y_next = ymax
            if vy > 0.0:
                vy = 0.0
        x, y = x_next, y_next
        st["x"], st["y"], st["vx"], st["vy"] = x, y, vx, vy
        return x, y, vx, vy

    def _compute_ref(
        self, obs: dict, t: float, dt: float, prev_refs: dict[str, tuple[float, float, float, float]]
    ) -> tuple[float, float, float, float]:
        name = str(obs["name"])
        if not self._enabled:
            return float(obs["x0"]), float(obs["y0"]), 0.0, 0.0
        mode = str(obs["mode"])
        if mode == "pingpong_dwell_y":
            return _eval_pingpong_dwell_y(obs, t)
        if mode == "line_pingpong":
            return _eval_line_pingpong(obs, t)
        if mode == "trigger_waypoints":
            trig_x = obs.get("trigger_robot_x")
            delay = float(obs.get("delay_s", 0.0))
            if trig_x is not None:
                rx = None if self._robot_pose is None else self._robot_pose[0]
                if name not in self._trigger_t:
                    if rx is None or rx < float(trig_x):
                        return float(obs["x0"]), float(obs["y0"]), 0.0, 0.0
                    self._trigger_t[name] = t
                t_after = t - self._trigger_t[name] - delay
                return _eval_polyline(obs["waypoints"], float(obs["speed"]), t_after)
            return _eval_polyline(obs["waypoints"], float(obs["speed"]), t - delay)
        if mode == "cut_in_stop_exit":
            return self._eval_cut_in(obs, t)
        if mode == "sfm_worker":
            return self._step_sfm(obs, dt, prev_refs)
        return float(obs["x0"]), float(obs["y0"]), 0.0, 0.0

    def _tick(self) -> None:
        if self._sim_t <= 0.0:
            return
        if self._t0 is None:
            t_rel = 0.0
        else:
            t_rel = max(0.0, self._sim_t - self._t0)
        if self._last_tick_t is None:
            dt = 0.02
        else:
            dt = max(0.0, min(0.10, self._sim_t - self._last_tick_t))
        self._last_tick_t = self._sim_t

        # Compute non-SFM references first so SFM workers see current AMR positions.
        refs: dict[str, tuple[float, float, float, float]] = {}
        for obs in self._obs_specs:
            if obs["mode"] != "sfm_worker":
                refs[str(obs["name"])] = self._compute_ref(obs, t_rel, dt, refs)
        for obs in self._obs_specs:
            if obs["mode"] == "sfm_worker":
                name = str(obs["name"])
                # Include other SFM workers' current state for pairwise repulsion.
                peer_refs = dict(refs)
                for o2 in self._obs_specs:
                    n2 = str(o2["name"])
                    if n2 not in peer_refs and n2 in self._sfm_state:
                        s2 = self._sfm_state[n2]
                        peer_refs[n2] = (s2["x"], s2["y"], s2["vx"], s2["vy"])
                refs[name] = self._compute_ref(obs, t_rel, dt, peer_refs)

        kp = 5.0
        ref_payload: dict[str, Any] = {"sim_t": round(self._sim_t, 4), "enabled": self._enabled, "obstacles": {}}
        gt_visible: list[tuple[float, float, float, float, float]] = []

        with self._lock:
            obs_poses_snap = dict(self._obs_poses)
            robot_pose_snap = self._robot_pose
            tf_o_w = self._t_odom_from_world
            clock_snap = self._clock_msg

        for obs in self._obs_specs:
            name = str(obs["name"])
            px_ref, py_ref, vx_ref, vy_ref = refs[name]
            gx, gy, yaw = obs_poses_snap.get(name, (px_ref, py_ref, 0.0))

            # World-frame velocity with position feedback.
            vx_w = vx_ref + kp * (px_ref - gx)
            vy_w = vy_ref + kp * (py_ref - gy)
            v_ref_mag = math.hypot(vx_ref, vy_ref)
            v_max_obs = max(1.25, v_ref_mag + 0.45)
            v_w_mag = math.hypot(vx_w, vy_w)
            if v_w_mag > v_max_obs:
                scale = v_max_obs / v_w_mag
                vx_w *= scale
                vy_w *= scale

            # Rotate world velocity into cylinder body frame by R(-yaw) + yaw lock.
            cy, sy = math.cos(yaw), math.sin(yaw)
            vx_b = cy * vx_w + sy * vy_w
            vy_b = -sy * vx_w + cy * vy_w
            wz = max(-2.0, min(2.0, -4.0 * _wrap_angle(yaw)))

            cmd = Twist()
            cmd.linear.x = float(vx_b)
            cmd.linear.y = float(vy_b)
            cmd.linear.z = 0.0
            cmd.angular.z = float(wz)
            self._cmd_pubs[name].publish(cmd)

            pos_err = math.hypot(px_ref - gx, py_ref - gy)
            ref_payload["obstacles"][name] = {
                "x_ref": round(px_ref, 4),
                "y_ref": round(py_ref, 4),
                "vx_ref": round(vx_ref, 4),
                "vy_ref": round(vy_ref, 4),
                "x_gz": round(gx, 4),
                "y_gz": round(gy, 4),
                "yaw_gz": round(_wrap_angle(yaw), 5),
                "pos_err_m": round(pos_err, 5),
            }

            # LOS-gated ground-truth obstacle feed (range <= 5.0 m AND unoccluded by static walls),
            # transformed into exact odom frame via time-matched SE(2) T_{odom<-world} so neither
            # skid-steer EKF drift nor odom/Pose_V timestamp skew biases GT obstacle positions.
            if robot_pose_snap is not None:
                rx, ry, _ryaw = robot_pose_snap
                dist = math.hypot(gx - rx, gy - ry)
                if dist <= 5.0 and _los_unoccluded(rx, ry, gx, gy, self._walls):
                    if tf_o_w is not None:
                        co, so, tx, ty = tf_o_w
                        ox_o = co * gx - so * gy + tx
                        oy_o = so * gx + co * gy + ty
                        vx_o = co * vx_ref - so * vy_ref
                        vy_o = so * vx_ref + co * vy_ref
                        gt_visible.append((ox_o, oy_o, self._obs_radius, vx_o, vy_o))
                    else:
                        gt_visible.append((gx, gy, self._obs_radius, vx_ref, vy_ref))

        self._gt_pub.publish(_pack_pc2(gt_visible, "odom", clock_snap))
        ref_msg = String()
        ref_msg.data = json.dumps(ref_payload)
        self._ref_pub.publish(ref_msg)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--seed", type=int, required=True)
    args = parser.parse_args()

    spec = json.loads(args.spec.read_text(encoding="utf-8"))
    scenario = spec["scenarios"][args.scenario]
    seed_spec = next(s for s in scenario["seeds"] if int(s["seed"]) == args.seed)

    rclpy.init()
    node = DynamicObstacleDriverJazzy(scenario, seed_spec)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
