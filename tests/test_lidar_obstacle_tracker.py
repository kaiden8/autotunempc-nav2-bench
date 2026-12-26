#!/usr/bin/env python3
"""Unit tests for nodes/lidar_obstacle_tracker.py (NumPy-only, zero scipy)."""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np

BENCH_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BENCH_ROOT / "nodes"))

from lidar_obstacle_tracker import LidarObstacleTrackerCore, hungarian_min_cost  # noqa: E402


def _raycast_scene(
    sensor_xy: tuple[float, float],
    sensor_yaw: float,
    cylinders: list[tuple[float, float, float]],
    walls: list[tuple[float, float, float, float]],
    n_rays: int = 720,
    noise_std: float = 0.008,
    max_range: float = 10.0,
    rng: np.random.Generator | None = None,
) -> tuple[np.ndarray, float, float]:
    """Ray-cast 2D LiDAR against circles (cx, cy, r) and line-segment walls (x1, y1, x2, y2)."""
    angle_min = -math.pi
    angle_inc = 2.0 * math.pi / n_rays
    local_ang = angle_min + np.arange(n_rays) * angle_inc
    world_ang = sensor_yaw + local_ang
    dx = np.cos(world_ang)
    dy = np.sin(world_ang)
    sx, sy = sensor_xy
    ranges = np.full(n_rays, max_range, dtype=np.float64)

    for cx, cy, rad in cylinders:
        ocx = cx - sx
        ocy = cy - sy
        b = ocx * dx + ocy * dy
        c = ocx * ocx + ocy * ocy - rad * rad
        disc = b * b - c
        hit = (disc >= 0.0) & (b > 0.0)
        t = np.where(hit, b - np.sqrt(np.maximum(disc, 0.0)), np.inf)
        ranges = np.minimum(ranges, np.where(t > 0.05, t, np.inf))

    for x1, y1, x2, y2 in walls:
        wx = x2 - x1
        wy = y2 - y1
        denom = dx * wy - dy * wx
        valid = np.abs(denom) > 1.0e-9
        qpx = x1 - sx
        qpy = y1 - sy
        t = np.where(valid, (qpx * wy - qpy * wx) / np.where(valid, denom, 1.0), np.inf)
        u = np.where(valid, (qpx * dy - qpy * dx) / np.where(valid, denom, 1.0), -1.0)
        hit = valid & (t > 0.05) & (u >= 0.0) & (u <= 1.0)
        ranges = np.minimum(ranges, np.where(hit, t, np.inf))

    if rng is not None and noise_std > 0.0:
        hit_mask = ranges < max_range
        ranges[hit_mask] += rng.normal(0.0, noise_std, size=int(np.sum(hit_mask)))

    ranges = np.where(ranges >= max_range - 1.0e-6, np.inf, ranges)
    return ranges, angle_min, angle_inc


def test_hungarian_exact_assignment() -> None:
    cost = np.array(
        [
            [10.0, 2.0, 8.0],
            [1.0, 9.0, 7.0],
            [6.0, 5.0, 1.5],
        ]
    )
    pairs = sorted(hungarian_min_cost(cost))
    assert pairs == [(0, 1), (1, 0), (2, 2)]


def test_moving_cylinder_tracking_accuracy() -> None:
    """Moving cylinder across corridor: < 0.10 m pos error, < 0.12 m/s vel error."""
    tracker = LidarObstacleTrackerCore()
    rng = np.random.default_rng(42)
    walls = [
        (-1.0, -1.5, 10.0, -1.5),
        (-1.0, 1.5, 10.0, 1.5),
    ]
    dt = 0.05
    true_vx, true_vy = -0.35, 0.55
    pos_errors: list[float] = []
    vel_errors: list[float] = []

    for step in range(45):
        t = step * dt
        rx = 0.45 * t
        ry = 0.0
        cx = 3.4 + true_vx * t
        cy = -1.1 + true_vy * t
        ranges, amin, ainc = _raycast_scene(
            (rx + 0.15, ry),
            0.0,
            cylinders=[(cx, cy, 0.25)],
            walls=walls,
            rng=rng,
        )
        obs = tracker.update(
            stamp_s=t,
            ranges=ranges,
            angle_min=amin,
            angle_increment=ainc,
            tf_laser_to_base=(0.15, 0.0, 0.0),
            tf_laser_to_odom=(rx + 0.15, ry, 0.0),
            robot_xy_odom=(rx, ry),
        )
        if step >= 12:
            assert len(obs) == 1, f"expected 1 tracked dynamic cylinder at step {step}, got {obs}"
            ox, oy, rad, vx, vy = obs[0]
            pos_errors.append(math.hypot(ox - cx, oy - cy))
            vel_errors.append(math.hypot(vx - true_vx, vy - true_vy))
            assert 0.15 <= rad <= 0.48

    assert np.mean(pos_errors) < 0.10, f"mean pos error {np.mean(pos_errors):.4f} m >= 0.10 m"
    assert np.mean(vel_errors) < 0.12, f"mean vel error {np.mean(vel_errors):.4f} m/s >= 0.12 m/s"
    assert np.percentile(pos_errors, 95) < 0.12


def test_wall_and_static_pillar_rejection() -> None:
    """Long corridor walls + static pillars must produce zero dynamic tracks."""
    tracker = LidarObstacleTrackerCore()
    rng = np.random.default_rng(7)
    walls = [
        (-1.0, -1.2, 10.0, -1.2),
        (-1.0, 1.2, 10.0, 1.2),
        (6.0, -1.2, 6.0, 1.2),
    ]
    static_pillars = [(2.5, 0.65, 0.22), (3.8, -0.60, 0.25)]
    dt = 0.05
    for step in range(40):
        t = step * dt
        rx = 0.40 * t
        ranges, amin, ainc = _raycast_scene(
            (rx + 0.15, 0.0),
            0.0,
            cylinders=static_pillars,
            walls=walls,
            rng=rng,
        )
        obs = tracker.update(
            stamp_s=t,
            ranges=ranges,
            angle_min=amin,
            angle_increment=ainc,
            tf_laser_to_base=(0.15, 0.0, 0.0),
            tf_laser_to_odom=(rx + 0.15, 0.0, 0.0),
            robot_xy_odom=(rx, 0.0),
        )
        assert obs == [], f"unexpected false dynamic track at step {step}: {obs}"


def test_corner_peek_emergence_stability() -> None:
    """Cylinder emerging from behind an L-corridor inner corner never spikes > 1.2 m/s."""
    tracker = LidarObstacleTrackerCore()
    rng = np.random.default_rng(123)
    # L-corridor inner corner at (3.60, 1.30).
    walls = [
        (-1.0, -1.30, 6.20, -1.30),
        (-1.0, 1.30, 3.60, 1.30),
        (3.60, 1.30, 3.60, 7.00),
        (6.20, -1.30, 6.20, 7.00),
    ]
    dt = 0.05
    max_pub_speed = 0.0
    ever_detected = False
    post_emerge_vel_errs: list[float] = []
    for step in range(60):
        t = step * dt
        rx = 2.1 + 0.45 * t
        ry = 0.0
        # Cylinder moves south at 0.65 m/s from hidden behind corner (4.20, 2.40).
        cx = 4.20
        cy = 2.40 - 0.65 * t
        ranges, amin, ainc = _raycast_scene(
            (rx + 0.15, ry),
            0.0,
            cylinders=[(cx, cy, 0.25)],
            walls=walls,
            rng=rng,
        )
        obs = tracker.update(
            stamp_s=t,
            ranges=ranges,
            angle_min=amin,
            angle_increment=ainc,
            tf_laser_to_base=(0.15, 0.0, 0.0),
            tf_laser_to_odom=(rx + 0.15, ry, 0.0),
            robot_xy_odom=(rx, ry),
        )
        for _ox, _oy, _rad, vx, vy in obs:
            ever_detected = True
            spd = math.hypot(vx, vy)
            max_pub_speed = max(max_pub_speed, spd)
            assert spd <= 1.2001, f"velocity spike {spd:.3f} m/s > 1.2 m/s at step {step}"
            if cy < 0.9:
                post_emerge_vel_errs.append(math.hypot(vx - 0.0, vy - (-0.65)))

    assert ever_detected, "emerging cylinder was never detected"
    assert max_pub_speed <= 1.2001
    assert post_emerge_vel_errs and np.mean(post_emerge_vel_errs) < 0.15


def test_braking_latch_keeps_stopped_agent_published() -> None:
    """Once an agent moves >= 0.22 m/s and brakes to 0 m/s, it stays published."""
    tracker = LidarObstacleTrackerCore()
    rng = np.random.default_rng(99)
    walls = [(-1.0, -1.5, 10.0, -1.5), (-1.0, 1.5, 10.0, 1.5)]
    dt = 0.05
    cx, cy = 2.4, -0.7
    for step in range(50):
        t = step * dt
        if step < 25:
            cx += 0.55 * dt
            cy += 0.50 * dt
        ranges, amin, ainc = _raycast_scene(
            (0.2, 0.0),
            0.0,
            cylinders=[(cx, cy, 0.25)],
            walls=walls,
            rng=rng,
        )
        obs = tracker.update(
            stamp_s=t,
            ranges=ranges,
            angle_min=amin,
            angle_increment=ainc,
            tf_laser_to_base=(0.15, 0.0, 0.0),
            tf_laser_to_odom=(0.2, 0.0, 0.0),
            robot_xy_odom=(0.05, 0.0),
        )
        if step >= 35:
            assert len(obs) == 1, f"stopped cut-in agent disappeared at step {step}"


def test_runtime_under_2ms_per_scan() -> None:
    """Verify tracker runs in < 2.0 ms/scan on a 4-agent 720-ray scene."""
    tracker = LidarObstacleTrackerCore()
    rng = np.random.default_rng(5)
    walls = [(-1.0, -5.0, 10.0, -5.0), (-1.0, 5.0, 10.0, 5.0)]
    scans = []
    for step in range(80):
        t = step * 0.05
        cyls = [
            (2.0 + 0.3 * t, -1.2 + 0.5 * t, 0.25),
            (3.2 - 0.2 * t, 1.4 - 0.5 * t, 0.25),
            (4.0, -0.8 + 0.4 * t, 0.25),
            (1.5 + 0.4 * t, 0.9 - 0.3 * t, 0.25),
        ]
        scans.append((t, *_raycast_scene((0.5, 0.0), 0.0, cyls, walls, n_rays=720, rng=rng)))

    # Warmup
    for t, ranges, amin, ainc in scans[:10]:
        tracker.update(t, ranges, amin, ainc, (0.15, 0.0, 0.0), (0.5, 0.0, 0.0), (0.35, 0.0))

    t0 = time.perf_counter()
    for t, ranges, amin, ainc in scans[10:]:
        tracker.update(t, ranges, amin, ainc, (0.15, 0.0, 0.0), (0.5, 0.0, 0.0), (0.35, 0.0))
    elapsed_ms = (time.perf_counter() - t0) * 1000.0 / (len(scans) - 10)
    assert elapsed_ms < 2.0, f"tracker runtime {elapsed_ms:.3f} ms/scan >= 2.0 ms/scan"


def test_wrap_around_cluster_merge() -> None:
    """Cylinder straddling the ±pi scan seam merges into a single cluster."""
    tracker = LidarObstacleTrackerCore()
    rng = np.random.default_rng(11)
    # Place moving cylinder directly behind robot (-x) straddling ±pi seam.
    for step in range(25):
        t = step * 0.05
        cx = -2.2
        cy = -0.5 + 0.50 * t
        ranges, amin, ainc = _raycast_scene((0.0, 0.0), 0.0, [(cx, cy, 0.25)], [], rng=rng)
        obs = tracker.update(t, ranges, amin, ainc, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0))
        if step == 20:
            assert len(obs) == 1, f"wrap-around cylinder split or missed: {obs}"
            ox, oy, _rad, vx, vy = obs[0]
            assert math.hypot(ox - cx, oy - cy) < 0.08
            assert math.hypot(vx, vy - 0.50) < 0.12

