#!/usr/bin/env python3
"""Encounter-driven solid-obstacle driver for the Humble dynamic-obstacle suite.

SIMULATION ONLY. Moves collision-enabled kinematic cylinders with the Gazebo
set_pose service so TB4 gpu_lidar can see them, and publishes simulator
ground-truth disks + velocities on /mpc/dynamic_obstacles.

Robot pose is read from /world/<world>/pose/info so oncoming and ambush
trajectories start from the live TB4 x position rather than a one-shot clock.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import rclpy
from geometry_msgs.msg import Pose
from rclpy.node import Node
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, Float64MultiArray
from tf2_msgs.msg import TFMessage

OBS_Z = 0.45
def _is_robot_frame(name: str) -> bool:
    # pose/info publishes both world-frame "turtlebot4" and model-frame "base_link".
    # Only the model pose is a world-frame robot pose.
    return name == "turtlebot4"


def _pingpong_y(obs: dict, t: float) -> tuple[float, float, float, float]:
    delay = float(obs.get("delay_s") or 0.0)
    x = float(obs["x0"])
    y0 = float(obs["y0"])
    y_min = float(obs.get("y_min", -0.72))
    y_max = float(obs.get("y_max", 0.72))
    speed = max(1.0e-3, float(obs["speed"]))
    if t <= delay:
        return x, y0, 0.0, 0.0
    span = max(1.0e-6, y_max - y_min)
    # Start at y0 and head toward the opposite endpoint.
    going_up = y0 <= 0.5 * (y_min + y_max)
    travel = speed * (t - delay)
    cycle = 2.0 * span
    pos = travel % cycle
    if going_up:
        if pos <= span:
            y = y_min + pos
            vy = speed
        else:
            y = y_max - (pos - span)
            vy = -speed
    else:
        if pos <= span:
            y = y_max - pos
            vy = -speed
        else:
            y = y_min + (pos - span)
            vy = speed
    y = min(y_max, max(y_min, y))
    return x, y, 0.0, vy


def _lerp_once(obs: dict, t_move: float) -> tuple[float, float, float, float]:
    x0, y0 = float(obs["x0"]), float(obs["y0"])
    x1, y1 = float(obs["x1"]), float(obs["y1"])
    speed = max(1.0e-3, float(obs["speed"]))
    dx, dy = x1 - x0, y1 - y0
    dist = math.hypot(dx, dy)
    if t_move <= 0.0 or dist < 1.0e-6:
        return x0, y0, 0.0, 0.0
    travel = speed * t_move
    if travel >= dist:
        return x1, y1, 0.0, 0.0
    ux, uy = dx / dist, dy / dist
    return x0 + ux * travel, y0 + uy * travel, ux * speed, uy * speed


class DynamicObstacleDriver(Node):
    def __init__(self, spec: dict, radius: float, world: str) -> None:
        super().__init__("dynamic_obstacle_driver")
        self._spec = spec
        self._radius = float(radius)
        self._world = world
        self._t0: float | None = None
        self._sim_t = 0.0
        self._enabled = False
        self._lidar_smoke = bool(spec.get("lidar_smoke"))
        self._robot_xy: tuple[float, float] | None = None
        self._trigger_t: dict[str, float] = {}
        self._names = {str(obs["name"]) for obs in spec["obstacles"]}
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.create_subscription(Bool, "/dynamic_obstacles/enable", self._on_enable, 10)
        self.create_subscription(Bool, "/dynamic_obstacles/lidar_smoke", self._on_lidar_smoke, 10)
        self.create_subscription(
            TFMessage,
            f"/world/{self._world}/pose/info",
            self._on_tf,
            10,
        )
        self._gt_pub = self.create_publisher(Float64MultiArray, "/mpc/dynamic_obstacles", 10)
        self._pose_cli = self.create_client(SetEntityPose, f"/world/{self._world}/set_pose")
        self.create_timer(0.05, self._tick)

    def _on_clock(self, msg: Clock) -> None:
        self._sim_t = float(msg.clock.sec) + 1.0e-9 * float(msg.clock.nanosec)

    def _on_enable(self, msg: Bool) -> None:
        if msg.data and not self._enabled:
            self._enabled = True
            self._t0 = self._sim_t

    def _on_lidar_smoke(self, msg: Bool) -> None:
        if msg.data:
            self._lidar_smoke = True
            if not self._enabled:
                self._enabled = True
                self._t0 = self._sim_t

    def _on_tf(self, msg: TFMessage) -> None:
        for tf in msg.transforms:
            name = str(tf.child_frame_id)
            if _is_robot_frame(name):
                self._robot_xy = (
                    float(tf.transform.translation.x),
                    float(tf.transform.translation.y),
                )
                return

    def elapsed(self) -> float:
        if self._t0 is None:
            self._t0 = self._sim_t
        return max(0.0, self._sim_t - self._t0)

    def _set_pose(self, name: str, x: float, y: float) -> None:
        if not self._pose_cli.service_is_ready():
            self._pose_cli.wait_for_service(timeout_sec=0.0)
            if not self._pose_cli.service_is_ready():
                return
        req = SetEntityPose.Request()
        req.entity.name = name
        req.entity.type = Entity.MODEL
        req.pose = Pose()
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(OBS_Z)
        req.pose.orientation.w = 1.0
        self._pose_cli.call_async(req)

    def _state(self, obs: dict, t: float) -> tuple[float, float, float, float]:
        name = str(obs["name"])
        mode = str(obs.get("mode") or "trigger_lerp")
        if self._lidar_smoke and name == "dyn_obs_0":
            smoke = {
                "x0": float(obs.get("x0", 2.5)),
                "y0": float(obs.get("y0", -0.72)),
                "x1": 0.90,
                "y1": 0.0,
                "speed": 0.40,
            }
            return _lerp_once(smoke, t)
        if mode == "pingpong_y":
            return _pingpong_y(obs, t)
        trigger_x = obs.get("trigger_robot_x")
        delay = float(obs.get("delay_s") or 0.0)
        if trigger_x is not None:
            robot_x = None if self._robot_xy is None else self._robot_xy[0]
            if robot_x is None or robot_x < float(trigger_x):
                return float(obs["x0"]), float(obs["y0"]), 0.0, 0.0
            if name not in self._trigger_t:
                self._trigger_t[name] = t
            t_after = t - self._trigger_t[name]
            if t_after < delay:
                return float(obs["x0"]), float(obs["y0"]), 0.0, 0.0
            return _lerp_once(obs, t_after - delay)
        delay_t = max(0.0, t - delay)
        return _lerp_once(obs, delay_t)

    def _tick(self) -> None:
        t = self.elapsed() if self._enabled else 0.0
        payload = Float64MultiArray()
        data = [float(len(self._spec["obstacles"]))]
        for obs in self._spec["obstacles"]:
            name = str(obs["name"])
            x, y, vx, vy = self._state(obs, t)
            self._set_pose(name, x, y)
            data.extend([x, y, self._radius, vx, vy])
        payload.data = data
        try:
            self._gt_pub.publish(payload)
        except Exception:
            return


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--spec", type=Path, required=True)
    parser.add_argument("--radius", type=float, default=0.30)
    parser.add_argument("--world", required=True)
    args = parser.parse_args()
    spec = json.loads(args.spec.read_text(encoding="utf-8"))
    rclpy.init()
    node = DynamicObstacleDriver(spec, args.radius, args.world)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
