#!/usr/bin/env python3
# Copyright 2026 AutoTuneMPC Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Standalone NumPy-only 2D LiDAR dynamic-obstacle tracker for ROS 2.

Consumes a 2D LaserScan, clusters compact non-wall objects via Dietmayer
adaptive breakpoints, applies front-arc / Kasa circle center estimation,
tracks objects in ``odom_frame`` with a 4-state CV Kalman filter + exact
pure-NumPy Hungarian assignment, and publishes ``sensor_msgs/PointCloud2``
(x, y, z, radius, vx, vy; FLOAT32; point_step=24) at scan rate.
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field

import numpy as np

POINT_STEP = 24
_STRUCT_6F = struct.Struct("<6f")


def hungarian_min_cost(cost: np.ndarray) -> list[tuple[int, int]]:
    """Exact O(n^3) Kuhn-Munkres / Jonker-Volgenant Hungarian solver (NumPy-only)."""
    n_rows, n_cols = cost.shape
    if n_rows == 0 or n_cols == 0:
        return []
    n = max(n_rows, n_cols)
    big = float(np.max(cost)) + 1.0e6 if cost.size else 1.0e6
    a = np.full((n + 1, n + 1), big, dtype=np.float64)
    a[1 : n_rows + 1, 1 : n_cols + 1] = cost

    u = np.zeros(n + 1, dtype=np.float64)
    v = np.zeros(n + 1, dtype=np.float64)
    p = np.zeros(n + 1, dtype=np.int64)
    way = np.zeros(n + 1, dtype=np.int64)

    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = np.full(n + 1, np.inf, dtype=np.float64)
        used = np.zeros(n + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = int(p[j0])
            delta = np.inf
            j1 = 0
            row_i0 = a[i0]
            for j in range(1, n + 1):
                if not used[j]:
                    cur = row_i0[j] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = int(way[j0])
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    pairs: list[tuple[int, int]] = []
    for j in range(1, n_cols + 1):
        i = int(p[j])
        if 1 <= i <= n_rows:
            pairs.append((i - 1, j - 1))
    return pairs


def _kasa_circle_fit(pts: np.ndarray) -> tuple[float, float, float, float] | None:
    """Algebraic Kasa circle fit; returns (cx, cy, radius, arc_span_rad) or None."""
    if pts.shape[0] < 5:
        return None
    mx = float(np.mean(pts[:, 0]))
    my = float(np.mean(pts[:, 1]))
    x = pts[:, 0] - mx
    y = pts[:, 1] - my
    sxx = float(np.dot(x, x))
    syy = float(np.dot(y, y))
    sxy = float(np.dot(x, y))
    n = float(pts.shape[0])
    m = np.array([[sxx, sxy, 0.0], [sxy, syy, 0.0], [0.0, 0.0, n]], dtype=np.float64)
    r2 = x * x + y * y
    rhs = np.array([float(np.dot(x, r2)), float(np.dot(y, r2)), float(np.sum(r2))], dtype=np.float64)
    det2 = sxx * syy - sxy * sxy
    if det2 <= 1.0e-10:
        return None
    try:
        sol = np.linalg.solve(m, rhs)
    except np.linalg.LinAlgError:
        return None
    lcx = 0.5 * float(sol[0])
    lcy = 0.5 * float(sol[1])
    rad2 = float(sol[2]) + lcx * lcx + lcy * lcy
    if not math.isfinite(rad2) or rad2 <= 1.0e-6:
        return None
    rad = math.sqrt(rad2)
    if rad < 0.11 or rad > 0.48:
        return None
    dists = np.hypot(x - lcx, y - lcy)
    rmse = float(np.sqrt(np.mean((dists - rad) ** 2)))
    if rmse > 0.045:
        return None
    cx = lcx + mx
    cy = lcy + my
    ang = np.unwrap(np.arctan2(pts[:, 1] - cy, pts[:, 0] - cx))
    arc_span = float(np.max(ang) - np.min(ang))
    return cx, cy, rad, arc_span


@dataclass
class ClusterDetection:
    cx: float
    cy: float
    radius: float
    chord: float
    n_pts: int


@dataclass
class Track:
    track_id: int
    x: np.ndarray  # [cx, cy, vx, vy]
    P: np.ndarray  # 4x4 covariance
    radius: float
    birth_x: float = 0.0
    birth_y: float = 0.0
    hits: int = 1
    misses: int = 0
    confirmed: bool = False
    ever_moved: bool = False
    last_chord: float = 0.0
    max_chord: float = 0.0
    update_count: int = 0
    stopped_ticks: int = 0
    history: list[tuple[float, float]] = field(default_factory=list)

    @property
    def speed(self) -> float:
        return float(math.hypot(float(self.x[2]), float(self.x[3])))

    @property
    def displacement_from_birth(self) -> float:
        return float(math.hypot(float(self.x[0]) - self.birth_x, float(self.x[1]) - self.birth_y))


class LidarObstacleTrackerCore:
    """Pure-NumPy 2D LiDAR dynamic-obstacle clusterer + CV-KF tracker."""

    def __init__(
        self,
        range_min: float = 0.25,
        range_max: float = 5.0,
        self_mask_x: float = 0.29,
        self_mask_y: float = 0.25,
        dietmayer_d0: float = 0.10,
        dietmayer_lambda_deg: float = 10.0,
        min_pts: int = 3,
        max_pts: int = 120,
        min_chord: float = 0.08,
        max_chord: float = 0.90,
        confirm_hits: int = 3,
        confirm_min_chord: float = 0.15,
        q_accel: float = 1.5,
        r_meas_std: float = 0.05,
        maha_gate_sq: float = 9.21,
        euclid_gate_m: float = 0.65,
        dyn_speed_thresh: float = 0.12,
        latch_speed_thresh: float = 0.22,
        max_pub_speed: float = 1.2,
        max_misses: int = 5,
        max_tracks: int = 16,
        max_pub: int = 8,
    ) -> None:
        self.range_min = range_min
        self.range_max = range_max
        self.self_mask_x = self_mask_x
        self.self_mask_y = self_mask_y
        self.d0 = dietmayer_d0
        self.lam_rad = math.radians(dietmayer_lambda_deg)
        self.min_pts = min_pts
        self.max_pts = max_pts
        self.min_chord = min_chord
        self.max_chord = max_chord
        self.confirm_hits = confirm_hits
        self.confirm_min_chord = confirm_min_chord
        self.q_accel = q_accel
        self.r_meas_var = r_meas_std * r_meas_std
        self.maha_gate_sq = maha_gate_sq
        self.euclid_gate_m = euclid_gate_m
        self.dyn_speed_thresh = dyn_speed_thresh
        self.latch_speed_thresh = latch_speed_thresh
        self.max_pub_speed = max_pub_speed
        self.max_misses = max_misses
        self.max_tracks = max_tracks
        self.max_pub = max_pub

        self._tracks: list[Track] = []
        self._next_id = 1
        self._last_stamp: float | None = None
        self._last_yaw: float | None = None
        self._p0 = np.diag([0.05**2, 0.05**2, 0.8**2, 0.8**2]).astype(np.float64)

    def reset(self) -> None:
        self._tracks.clear()
        self._last_stamp = None
        self._last_yaw = None

    def extract_clusters(
        self,
        ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
        tf_laser_to_base: tuple[float, float, float],
        tf_laser_to_odom: tuple[float, float, float],
    ) -> list[ClusterDetection]:
        """Filter scan, self-mask in base_frame, Dietmayer cluster, fit centers in odom_frame."""
        r = np.asarray(ranges, dtype=np.float64)
        n_rays = r.shape[0]
        if n_rays == 0 or abs(angle_increment) < 1.0e-9:
            return []

        valid = np.isfinite(r) & (r >= self.range_min) & (r <= self.range_max)
        idx = np.flatnonzero(valid)
        if idx.size < self.min_pts:
            return []

        rv = r[idx]
        ang = angle_min + idx * angle_increment
        xl = rv * np.cos(ang)
        yl = rv * np.sin(ang)

        # Self-mask padded Jackal box in base_frame.
        bx0, by0, byaw = tf_laser_to_base
        cb, sb = math.cos(byaw), math.sin(byaw)
        xb = cb * xl - sb * yl + bx0
        yb = sb * xl + cb * yl + by0
        keep = ~((np.abs(xb) < self.self_mask_x) & (np.abs(yb) < self.self_mask_y))
        idx = idx[keep]
        if idx.size < self.min_pts:
            return []
        rv = rv[keep]
        xl = xl[keep]
        yl = yl[keep]

        # Transform to odom_frame.
        ox0, oy0, oyaw = tf_laser_to_odom
        co, so = math.cos(oyaw), math.sin(oyaw)
        xo = co * xl - so * yl + ox0
        yo = so * xl + co * yl + oy0
        pts_o = np.column_stack((xo, yo))

        # Vectorized Dietmayer adaptive breakpoint clustering.
        didx = np.diff(idx)
        dtheta = didx * abs(angle_increment)
        d_euclid = np.hypot(np.diff(xo), np.diff(yo))
        r_min_pair = np.minimum(rv[:-1], rv[1:])
        valid_ang = (dtheta > 0.0) & (dtheta < 0.85 * self.lam_rad)
        denom = np.where(valid_ang, np.sin(np.maximum(self.lam_rad - dtheta, 1.0e-4)), 1.0)
        d_thresh = np.where(
            valid_ang,
            self.d0 + r_min_pair * np.sin(dtheta) / denom,
            -1.0,
        )
        breaks = np.flatnonzero(d_euclid > d_thresh) + 1
        starts = np.concatenate(([0], breaks))
        ends = np.concatenate((breaks, [idx.size]))
        raw_clusters = [np.arange(s, e) for s, e in zip(starts, ends)]

        # Wrap-around merge for ~360 deg scans.
        scan_span = n_rays * abs(angle_increment)
        if len(raw_clusters) >= 2 and scan_span >= (2.0 * math.pi - 5.0 * abs(angle_increment)):
            wrap_didx = int((n_rays - idx[-1]) + idx[0])
            wrap_dth = wrap_didx * abs(angle_increment)
            if 0.0 < wrap_dth < 0.85 * self.lam_rad:
                wrap_thresh = self.d0 + min(float(rv[-1]), float(rv[0])) * math.sin(wrap_dth) / math.sin(
                    self.lam_rad - wrap_dth
                )
                wrap_dist = float(math.hypot(xo[0] - xo[-1], yo[0] - yo[-1]))
                if wrap_dist <= wrap_thresh:
                    raw_clusters[0] = np.concatenate((raw_clusters[-1], raw_clusters[0]))
                    raw_clusters.pop()

        detections: list[ClusterDetection] = []
        sensor_o = np.array([ox0, oy0], dtype=np.float64)
        for c_idx in raw_clusters:
            n_c = int(c_idx.size)
            if n_c < self.min_pts or n_c > self.max_pts:
                continue
            if float(np.max(rv[c_idx])) > (self.range_max - 0.15) and n_c < 8:
                continue
            c_pts = pts_o[c_idx]
            p_start = c_pts[0]
            p_end = c_pts[-1]
            chord_vec = p_end - p_start
            w = float(math.hypot(float(chord_vec[0]), float(chord_vec[1])))
            if w < self.min_chord or w > self.max_chord:
                continue

            # Reject flat wall clips (high chord, tiny perpendicular sagitta) and concave inner corners.
            mean_p = np.mean(c_pts, axis=0)
            ray_vec = mean_p - sensor_o
            ray_norm = float(math.hypot(float(ray_vec[0]), float(ray_vec[1])))
            if ray_norm < 1.0e-6:
                continue
            u_ray = ray_vec / ray_norm
            if n_c >= 5:
                u_ch = chord_vec / max(w, 1.0e-9)
                rel = c_pts - p_start
                perp = np.abs(rel[:, 0] * (-u_ch[1]) + rel[:, 1] * u_ch[0])
                max_perp = float(np.max(perp))
                if w > 0.16 and max_perp < 0.018:
                    continue
                chord_mid = 0.5 * (p_start + p_end)
                # Real convex cylinder front arc bulges TOWARD the sensor (dot < 0);
                # concave alcove/corridor corners bulge AWAY from the sensor (dot > +0.025).
                if float(np.dot(mean_p - chord_mid, u_ray)) > 0.025:
                    continue

            # Front-arc / Kasa circle center estimation.
            used_kasa = False
            kf = _kasa_circle_fit(c_pts) if n_c >= 5 else None
            if kf is not None:
                kcx, kcy, krad, arc_span = kf
                to_c = np.array([kcx - float(mean_p[0]), kcy - float(mean_p[1])], dtype=np.float64)
                if arc_span > math.radians(30.0) and float(np.dot(to_c, u_ray)) > -0.02:
                    cx = kcx
                    cy = kcy
                    r_hat = float(np.clip(krad, 0.15, 0.40))
                    used_kasa = True

            if not used_kasa:
                # Estimate visible arc central angle from chord + sagitta, with front-arc fallback.
                u_ch = chord_vec / max(w, 1.0e-9)
                rel = c_pts - p_start
                sagitta = float(np.max(np.abs(rel[:, 0] * (-u_ch[1]) + rel[:, 1] * u_ch[0])))
                if sagitta > 0.025 and w > 0.10:
                    dphi = min(math.pi, 4.0 * math.atan(2.0 * sagitta / w))
                    r_hat = float(np.clip(0.58 * w / math.sin(max(0.5 * dphi, 0.20)), 0.15, 0.40))
                    c_hat = mean_p + r_hat * math.cos(0.5 * (math.pi - dphi)) * (math.pi / 4.0) * u_ray
                else:
                    # Grazing / partial arc: half-chord radius + front-arc centroid offset.
                    dtheta = min(math.pi * 0.5, (n_c - 1) * abs(angle_increment))
                    r_hat = float(np.clip(0.5 * w / max(math.cos(0.5 * dtheta), 0.5), 0.15, 0.40))
                    c_hat = mean_p + (math.pi / 4.0) * r_hat * u_ray
                cx = float(c_hat[0])
                cy = float(c_hat[1])

            detections.append(ClusterDetection(cx=cx, cy=cy, radius=r_hat, chord=w, n_pts=n_c))
        return detections

    def update(
        self,
        stamp_s: float,
        ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
        tf_laser_to_base: tuple[float, float, float],
        tf_laser_to_odom: tuple[float, float, float],
        robot_xy_odom: tuple[float, float],
    ) -> list[tuple[float, float, float, float, float]]:
        """Process one scan and return up to 8 dynamic obstacles (x, y, radius, vx, vy)."""
        if self._last_stamp is None:
            dt = 0.05
        else:
            dt = stamp_s - self._last_stamp
            if dt <= 1.0e-4 or dt > 1.0:
                if dt < -0.1 or dt > 2.0:
                    self.reset()
                dt = 0.05
        self._last_stamp = stamp_s
        oyaw = float(tf_laser_to_odom[2])
        ego_omega_abs = 0.0
        if self._last_yaw is not None and dt > 1.0e-3:
            dyaw = (oyaw - self._last_yaw + math.pi) % (2.0 * math.pi) - math.pi
            ego_omega_abs = min(3.0, abs(dyaw) / dt)
        self._last_yaw = oyaw

        # 1. Predict all active tracks.
        F = np.array(
            [[1.0, 0.0, dt, 0.0], [0.0, 1.0, 0.0, dt], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
            dtype=np.float64,
        )
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q = self.q_accel
        Q = np.array(
            [
                [0.25 * dt4 * q, 0.0, 0.5 * dt3 * q, 0.0],
                [0.0, 0.25 * dt4 * q, 0.0, 0.5 * dt3 * q],
                [0.5 * dt3 * q, 0.0, dt2 * q, 0.0],
                [0.0, 0.5 * dt3 * q, 0.0, dt2 * q],
            ],
            dtype=np.float64,
        )
        for tr in self._tracks:
            tr.x = F @ tr.x
            tr.P = F @ tr.P @ F.T + Q

        # 2. Extract compact clusters.
        dets = self.extract_clusters(ranges, angle_min, angle_increment, tf_laser_to_base, tf_laser_to_odom)

        # 3. Mahalanobis + Euclidean gated pure-NumPy Hungarian assignment.
        n_t = len(self._tracks)
        n_d = len(dets)
        matched_t: set[int] = set()
        matched_d: set[int] = set()
        if n_t > 0 and n_d > 0:
            big = 1.0e6
            cost = np.full((n_t, n_d), big, dtype=np.float64)
            for ti, tr in enumerate(self._tracks):
                s00 = float(tr.P[0, 0]) + self.r_meas_var
                s01 = float(tr.P[0, 1])
                s11 = float(tr.P[1, 1]) + self.r_meas_var
                det_s = s00 * s11 - s01 * s01
                if det_s <= 1.0e-12:
                    continue
                inv00 = s11 / det_s
                inv01 = -s01 / det_s
                inv11 = s00 / det_s
                px, py = float(tr.x[0]), float(tr.x[1])
                for di, det in enumerate(dets):
                    dx = det.cx - px
                    dy = det.cy - py
                    d_euclid = math.hypot(dx, dy)
                    if d_euclid > self.euclid_gate_m:
                        continue
                    d_m2 = dx * (inv00 * dx + inv01 * dy) + dy * (inv01 * dx + inv11 * dy)
                    if d_m2 <= self.maha_gate_sq:
                        cost[ti, di] = d_m2
            for ti, di in hungarian_min_cost(cost):
                if cost[ti, di] < 0.5 * big:
                    matched_t.add(ti)
                    matched_d.add(di)
                    det_r = math.hypot(dets[di].cx - robot_xy_odom[0], dets[di].cy - robot_xy_odom[1])
                    self._kf_update(self._tracks[ti], dets[di], ego_omega_abs, det_r)

        # 4. Handle unmatched tracks (coast & prune).
        surviving: list[Track] = []
        for ti, tr in enumerate(self._tracks):
            if ti not in matched_t:
                tr.misses += 1
            if tr.misses <= self.max_misses:
                surviving.append(tr)
        self._tracks = surviving

        # 5. Birth tentative tracks for unmatched detections (capped at max_tracks).
        for di, det in enumerate(dets):
            if di in matched_d:
                continue
            if len(self._tracks) >= self.max_tracks:
                # Replace farthest unconfirmed track if one exists.
                unconf = [
                    (math.hypot(float(t.x[0]) - robot_xy_odom[0], float(t.x[1]) - robot_xy_odom[1]), idx_t)
                    for idx_t, t in enumerate(self._tracks)
                    if not t.confirmed
                ]
                if not unconf:
                    continue
                unconf.sort(reverse=True)
                self._tracks.pop(unconf[0][1])
            tr = Track(
                track_id=self._next_id,
                x=np.array([det.cx, det.cy, 0.0, 0.0], dtype=np.float64),
                P=self._p0.copy(),
                radius=det.radius,
                birth_x=det.cx,
                birth_y=det.cy,
                hits=1,
                misses=0,
                confirmed=False,
                ever_moved=False,
                last_chord=det.chord,
                max_chord=det.chord,
                update_count=0,
            )
            self._next_id += 1
            self._tracks.append(tr)

        # 6. Select up to max_pub nearest confirmed dynamic tracks.
        rx, ry = robot_xy_odom
        out: list[tuple[float, float, float, float, float, float]] = []
        for tr in self._tracks:
            if not tr.confirmed:
                continue
            spd = tr.speed
            disp = tr.displacement_from_birth
            if spd < 0.08:
                tr.stopped_ticks += 1
            else:
                tr.stopped_ticks = 0
            if spd >= self.latch_speed_thresh and disp >= 0.15:
                tr.ever_moved = True
            if tr.ever_moved and tr.stopped_ticks > 80:
                tr.ever_moved = False
            if (spd < self.dyn_speed_thresh or disp < 0.15) and not tr.ever_moved:
                continue
            vx = float(tr.x[2])
            vy = float(tr.x[3])
            if spd > self.max_pub_speed:
                scale = self.max_pub_speed / spd
                vx *= scale
                vy *= scale
            p00 = float(tr.P[0, 0])
            p01 = float(tr.P[0, 1])
            p11 = float(tr.P[1, 1])
            tr_half = 0.5 * (p00 + p11)
            disc = math.hypot(0.5 * (p00 - p11), p01)
            lam_max = max(0.0, tr_half + disc)
            r_pub = float(tr.radius + min(0.08, max(0.02, math.sqrt(lam_max))))
            dist = math.hypot(float(tr.x[0]) - rx, float(tr.x[1]) - ry)
            out.append((dist, float(tr.x[0]), float(tr.x[1]), r_pub, vx, vy))

        out.sort(key=lambda item: item[0])
        return [(x, y, rad, vx, vy) for _d, x, y, rad, vx, vy in out[: self.max_pub]]

    def _kf_update(
        self,
        tr: Track,
        det: ClusterDetection,
        ego_omega_abs: float = 0.0,
        det_range: float = 0.0,
    ) -> None:
        """Measurement update with corner-peek birth velocity damping."""
        tr.hits += 1
        tr.misses = 0
        tr.update_count += 1
        tr.last_chord = det.chord
        if det.chord > tr.max_chord:
            tr.max_chord = det.chord

        # Partial-arc occlusion & turn-rate EKF yaw-drift guard.
        chord_scale = max(1.0, 0.28 / max(det.chord, 0.08))
        yaw_noise_std = 0.06 * ego_omega_abs * min(det_range, 4.0)
        r_eff = self.r_meas_var * (chord_scale * chord_scale) + yaw_noise_std * yaw_noise_std
        R = np.array([[r_eff, 0.0], [0.0, r_eff]], dtype=np.float64)
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]], dtype=np.float64)

        z = np.array([det.cx, det.cy], dtype=np.float64)
        innov = z - tr.x[:2]
        S = tr.P[:2, :2] + R
        det_s = float(S[0, 0] * S[1, 1] - S[0, 1] * S[1, 0])
        if det_s <= 1.0e-12:
            return
        S_inv = np.array([[S[1, 1], -S[0, 1]], [-S[1, 0], S[0, 0]]], dtype=np.float64) / det_s
        K = tr.P[:, :2] @ S_inv

        # Corner-peek phantom-velocity guard: damp velocity gain during first 2 updates.
        if tr.update_count <= 2:
            K[2:4, :] *= 0.35

        tr.x = tr.x + K @ innov
        # Keep internal velocity bounded against partial-occlusion centroid jumps.
        spd = math.hypot(float(tr.x[2]), float(tr.x[3]))
        if spd > self.max_pub_speed:
            scale = self.max_pub_speed / spd
            tr.x[2] *= scale
            tr.x[3] *= scale

        I_KH = np.eye(4, dtype=np.float64) - K @ H
        tr.P = I_KH @ tr.P @ I_KH.T + K @ R @ K.T

        if det.chord >= 0.20:
            tr.radius = 0.7 * tr.radius + 0.3 * det.radius
        elif tr.update_count <= 2:
            tr.radius = 0.85 * tr.radius + 0.15 * det.radius

        if not tr.confirmed and tr.hits >= self.confirm_hits and det.chord >= self.confirm_min_chord:
            tr.confirmed = True


_PC2_FIELDS = None


def pack_obstacles_pointcloud2(obstacles: list[tuple[float, float, float, float, float]], frame_id: str, stamp):
    """Build a sensor_msgs/PointCloud2 message (x, y, z, radius, vx, vy; FLOAT32; step=24)."""
    global _PC2_FIELDS
    from sensor_msgs.msg import PointCloud2, PointField

    if _PC2_FIELDS is None:
        _PC2_FIELDS = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="radius", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="vx", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="vy", offset=20, datatype=PointField.FLOAT32, count=1),
        ]

    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(obstacles)
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step = POINT_STEP
    msg.row_step = POINT_STEP * msg.width
    msg.fields = _PC2_FIELDS
    buf = bytearray(msg.row_step)
    for i, (ox, oy, rad, vx, vy) in enumerate(obstacles):
        _STRUCT_6F.pack_into(buf, i * POINT_STEP, float(ox), float(oy), 0.0, float(rad), float(vx), float(vy))
    msg.data = bytes(buf)
    return msg


def _tf_to_xyyaw(tf_stamped) -> tuple[float, float, float]:
    t = tf_stamped.transform.translation
    q = tf_stamped.transform.rotation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return float(t.x), float(t.y), float(yaw)


def main() -> int:
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
    from tf2_ros import Buffer, TransformException, TransformListener

    class LidarObstacleTrackerNode(Node):
        def __init__(self) -> None:
            super().__init__("lidar_obstacle_tracker")
            self.declare_parameter("scan_topic", "sensors/lidar2d_0/scan")
            self.declare_parameter("odom_frame", "odom")
            self.declare_parameter("base_frame", "base_link")
            self.declare_parameter("output_topic", "/mpc/dynamic_obstacles")

            self._scan_topic = str(self.get_parameter("scan_topic").value)
            self._odom_frame = str(self.get_parameter("odom_frame").value)
            self._base_frame = str(self.get_parameter("base_frame").value)
            self._output_topic = str(self.get_parameter("output_topic").value)

            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._core = LidarObstacleTrackerCore()
            self._cached_l2b: dict[str, tuple[float, float, float]] = {}
            self._pending_scan: tuple[LaserScan, float] | None = None

            scan_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            pub_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
            )
            self._pub = self.create_publisher(PointCloud2, self._output_topic, pub_qos)
            self._sub = self.create_subscription(LaserScan, self._scan_topic, self._on_scan, scan_qos)
            self._drain_timer = self.create_timer(0.01, self._drain_pending)
            self.get_logger().info(
                f"lidar_obstacle_tracker listening on {self._scan_topic} -> {self._output_topic} "
                f"(odom={self._odom_frame}, base={self._base_frame})"
            )

        def _lookup_2d_exact(self, target: str, source: str, stamp_time: Time) -> tuple[float, float, float] | None:
            try:
                tf = self._tf_buffer.lookup_transform(target, source, stamp_time, timeout=Duration(seconds=0.0))
                return _tf_to_xyyaw(tf)
            except TransformException:
                return None

        def _lookup_2d_latest(self, target: str, source: str) -> tuple[float, float, float] | None:
            try:
                tf = self._tf_buffer.lookup_transform(target, source, Time())
                return _tf_to_xyyaw(tf)
            except TransformException:
                return None

        def _on_scan(self, msg: LaserScan) -> None:
            import time as _time

            if not self._process_scan(msg, allow_fallback=False):
                self._pending_scan = (msg, _time.monotonic())

        def _drain_pending(self) -> None:
            import time as _time

            if self._pending_scan is None:
                return
            msg, t_rx = self._pending_scan
            if self._process_scan(msg, allow_fallback=(_time.monotonic() - t_rx) >= 0.06):
                self._pending_scan = None

        def _process_scan(self, msg: LaserScan, allow_fallback: bool) -> bool:
            stamp_t = Time.from_msg(msg.header.stamp)
            src_frame = msg.header.frame_id or self._base_frame
            tf_b2o = self._lookup_2d_exact(self._odom_frame, self._base_frame, stamp_t)
            if tf_b2o is None:
                if not allow_fallback:
                    return False
                tf_b2o = self._lookup_2d_latest(self._odom_frame, self._base_frame)
                if tf_b2o is None:
                    return False
            if src_frame == self._base_frame:
                tf_l2b = (0.0, 0.0, 0.0)
            else:
                tf_l2b = self._cached_l2b.get(src_frame)
                if tf_l2b is None:
                    tf_l2b = self._lookup_2d_latest(self._base_frame, src_frame)
                    if tf_l2b is None:
                        tf_l2b = (0.0, 0.0, 0.0)
                    else:
                        self._cached_l2b[src_frame] = tf_l2b
            # Compose odom<-base and base<-laser directly at scan stamp (zero yaw skew).
            bx, by, byaw = tf_b2o
            lx, ly, lyaw = tf_l2b
            cb, sb = math.cos(byaw), math.sin(byaw)
            tf_l2o = (bx + cb * lx - sb * ly, by + sb * lx + cb * ly, byaw + lyaw)
            robot_xy = (bx, by)
            stamp_s = float(msg.header.stamp.sec) + 1.0e-9 * float(msg.header.stamp.nanosec)

            obs = self._core.update(
                stamp_s=stamp_s,
                ranges=np.frombuffer(msg.ranges, dtype=np.float32),
                angle_min=float(msg.angle_min),
                angle_increment=float(msg.angle_increment),
                tf_laser_to_base=tf_l2b,
                tf_laser_to_odom=tf_l2o,
                robot_xy_odom=robot_xy,
            )
            self._pub.publish(pack_obstacles_pointcloud2(obs, self._odom_frame, msg.header.stamp))
            return True

    rclpy.init()
    node = LidarObstacleTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
