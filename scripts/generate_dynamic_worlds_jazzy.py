#!/usr/bin/env python3
"""Generate 5 velocity-controlled Gazebo Harmonic SDF worlds + scenarios.json (50 seeds).

SIMULATION ONLY. Every dynamic obstacle is a non-kinematic dynamic rigid cylinder
(R=0.25 m, H=1.20 m, mass=60 kg, mu=mu2=0, Ixx=Iyy=50.0) driven by
gz-sim-velocity-control-system on /model/dyn_obs_i/cmd_vel. Zero SetEntityPose.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / "worlds" / "dynamic_jazzy"
SPEC_PATH = WORLD_DIR / "scenarios.json"

OBS_RADIUS = 0.25
OBS_HEIGHT = 1.20
OBS_MASS = 60.0
OBS_IXX = 50.0
OBS_IYY = 50.0
OBS_IZZ = 2.0
WALL_HEIGHT = 1.50
TIMEOUT_S = 45.0
JACKAL_VMAX = 0.50


def _wall(name: str, cx: float, cy: float, sx: float, sy: float) -> dict:
    return {
        "name": name,
        "cx": round(float(cx), 4),
        "cy": round(float(cy), 4),
        "sx": round(float(sx), 4),
        "sy": round(float(sy), 4),
    }


def _box_model_xml(w: dict) -> str:
    z = 0.5 * WALL_HEIGHT
    return f"""
    <model name="{w['name']}">
      <static>true</static>
      <pose>{w['cx']:.4f} {w['cy']:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{w['sx']:.4f} {w['sy']:.4f} {WALL_HEIGHT:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{w['sx']:.4f} {w['sy']:.4f} {WALL_HEIGHT:.4f}</size></box></geometry>
          <material>
            <ambient>0.55 0.58 0.62 1</ambient>
            <diffuse>0.55 0.58 0.62 1</diffuse>
          </material>
          <laser_retro>100.0</laser_retro>
        </visual>
        <sensor name="sensor_contact" type="contact">
          <contact><collision>collision</collision></contact>
        </sensor>
      </link>
      <plugin filename="gz-sim-touchplugin-system" name="gz::sim::systems::TouchPlugin">
        <target>robot</target>
        <namespace>robot</namespace>
        <time>0.001</time>
        <enabled>true</enabled>
      </plugin>
    </model>"""


def _dyn_cylinder_xml(name: str, x: float, y: float, color: tuple[float, float, float]) -> str:
    z = 0.5 * OBS_HEIGHT
    r, g, b = color
    return f"""
    <model name="{name}">
      <static>false</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <kinematic>false</kinematic>
        <gravity>true</gravity>
        <inertial>
          <mass>{OBS_MASS:.1f}</mass>
          <inertia>
            <ixx>{OBS_IXX:.1f}</ixx><iyy>{OBS_IYY:.1f}</iyy><izz>{OBS_IZZ:.1f}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry>
            <cylinder><radius>{OBS_RADIUS:.3f}</radius><length>{OBS_HEIGHT:.3f}</length></cylinder>
          </geometry>
          <surface>
            <friction>
              <ode><mu>0.0</mu><mu2>0.0</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder><radius>{OBS_RADIUS:.3f}</radius><length>{OBS_HEIGHT:.3f}</length></cylinder>
          </geometry>
          <material>
            <ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient>
            <diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse>
          </material>
          <laser_retro>100.0</laser_retro>
        </visual>
        <sensor name="sensor_contact" type="contact">
          <contact><collision>collision</collision></contact>
        </sensor>
      </link>
      <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
        <initial_linear>0 0 0</initial_linear>
        <initial_angular>0 0 0</initial_angular>
        <topic>/model/{name}/cmd_vel</topic>
      </plugin>
      <plugin filename="gz-sim-touchplugin-system" name="gz::sim::systems::TouchPlugin">
        <target>robot</target>
        <namespace>robot</namespace>
        <time>0.001</time>
        <enabled>true</enabled>
      </plugin>
    </model>"""


def render_world_sdf(name: str, walls: list[dict], obs_initial: list[tuple[str, float, float, str]]) -> str:
    wall_xml = "\n".join(_box_model_xml(w) for w in walls)
    obs_xml_parts = []
    for obs_name, x, y, kind in obs_initial:
        color = (0.15, 0.55, 0.90) if kind == "sfm" else (0.90, 0.25, 0.12)
        obs_xml_parts.append(_dyn_cylinder_xml(obs_name, x, y, color))
    obs_xml = "\n".join(obs_xml_parts)
    return f"""<?xml version="1.0" encoding="utf-8"?>
<sdf version="1.8">
  <world name="{name}">
    <physics name="default_physics" type="ode">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <light name="sun" type="directional">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.5 -1</direction>
    </light>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>false</shadows>
    </scene>
    <gravity>0 0 -9.8</gravity>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>100</mu><mu2>50</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material>
            <ambient>0.75 0.75 0.75 1</ambient>
            <diffuse>0.75 0.75 0.75 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
    {wall_xml}
    {obs_xml}
  </world>
</sdf>
"""


def _pingpong_dwell_y(t: float, y_min: float, y_max: float, speed: float, dwell: float, phase_s: float) -> float:
    """Evaluate y(t) for symmetric ping-pong with dwell at both endpoints."""
    span = y_max - y_min
    leg = span / speed
    half = leg + dwell
    cyc = 2.0 * half
    u = (t + phase_s) % cyc
    if u < leg:
        return y_min + speed * u
    if u < half:
        return y_max
    u2 = u - half
    if u2 < leg:
        return y_max - speed * u2
    return y_min


def _phase_for_zero_crossing(t_hit: float, y_min: float, y_max: float, speed: float, dwell: float, going_up: bool) -> float:
    """Compute phase_s so pingpong_dwell crosses y=0 at t=t_hit in the chosen direction."""
    span = y_max - y_min
    leg = span / speed
    half = leg + dwell
    cyc = 2.0 * half
    u_target = (0.0 - y_min) / speed if going_up else (half + (y_max - 0.0) / speed)
    return float((u_target - t_hit) % cyc)


def _build_perpendicular_crossing() -> dict:
    # 3.00 m corridor (y in [-1.50, 1.50]), alcoves [-1.80, 1.80] at x=3.5 and x=6.5 (width 1.0 m each).
    t_wall = 0.20
    # North inner face at +1.50 (outer walls centered at +1.60), alcove inner back at +1.80 (center +1.90).
    # X segments: [-1.2, 3.0], alcove [3.0, 4.0], [4.0, 6.0], alcove [6.0, 7.0], [7.0, 10.6]
    walls = [
        # West & East end walls
        _wall("wall_west", -1.30, 0.0, t_wall, 3.40),
        _wall("wall_east", 10.70, 0.0, t_wall, 3.40),
        # North corridor segments
        _wall("wall_n0", 0.90, 1.60, 4.20, t_wall),
        _wall("wall_n1", 5.00, 1.60, 2.00, t_wall),
        _wall("wall_n2", 8.80, 1.60, 3.60, t_wall),
        # North alcoves at x=3.5 and x=6.5 (inner y=+1.80, x in [3.0,4.0] and [6.0,7.0])
        _wall("alcove_n0_back", 3.50, 1.90, 1.20, t_wall),
        _wall("alcove_n0_l", 2.95, 1.75, 0.10, 0.50),
        _wall("alcove_n0_r", 4.05, 1.75, 0.10, 0.50),
        _wall("alcove_n1_back", 6.50, 1.90, 1.20, t_wall),
        _wall("alcove_n1_l", 5.95, 1.75, 0.10, 0.50),
        _wall("alcove_n1_r", 7.05, 1.75, 0.10, 0.50),
        # South corridor segments
        _wall("wall_s0", 0.90, -1.60, 4.20, t_wall),
        _wall("wall_s1", 5.00, -1.60, 2.00, t_wall),
        _wall("wall_s2", 8.80, -1.60, 3.60, t_wall),
        # South alcoves at x=3.5 and x=6.5 (inner y=-1.80)
        _wall("alcove_s0_back", 3.50, -1.90, 1.20, t_wall),
        _wall("alcove_s0_l", 2.95, -1.75, 0.10, 0.50),
        _wall("alcove_s0_r", 4.05, -1.75, 0.10, 0.50),
        _wall("alcove_s1_back", 6.50, -1.90, 1.20, t_wall),
        _wall("alcove_s1_l", 5.95, -1.75, 0.10, 0.50),
        _wall("alcove_s1_r", 7.05, -1.75, 0.10, 0.50),
    ]

    speeds0 = [0.55, 0.58, 0.60, 0.62, 0.65, 0.67, 0.70, 0.72, 0.74, 0.75]
    speeds1 = [0.75, 0.72, 0.68, 0.65, 0.60, 0.58, 0.55, 0.63, 0.70, 0.66]
    # Small deterministic arrival-time offsets well inside the ±1.0 s blind-robot collision window.
    jitter0 = [-0.20, -0.15, -0.10, -0.05, 0.0, 0.05, 0.10, 0.15, 0.20, -0.08]
    jitter1 = [0.15, -0.15, 0.10, -0.10, 0.05, -0.05, 0.0, 0.18, -0.18, 0.08]
    dwell = 1.20
    y_min, y_max = -1.45, 1.45

    seeds = []
    for s in range(10):
        v0, v1 = speeds0[s], speeds1[s]
        # Blind 0.50 m/s Jackal (including ~0.25 s accel ramp) reaches x=3.5 at ~7.25 s, x=6.5 at ~13.25 s.
        t_hit0 = 3.5 / JACKAL_VMAX + 0.25 + jitter0[s]
        t_hit1 = 6.5 / JACKAL_VMAX + 0.25 + jitter1[s]
        ph0 = _phase_for_zero_crossing(t_hit0, y_min, y_max, v0, dwell, going_up=(s % 2 == 0))
        ph1 = _phase_for_zero_crossing(t_hit1, y_min, y_max, v1, dwell, going_up=(s % 2 == 1))
        y0_0 = _pingpong_dwell_y(0.0, y_min, y_max, v0, dwell, ph0)
        y0_1 = _pingpong_dwell_y(0.0, y_min, y_max, v1, dwell, ph1)
        seeds.append(
            {
                "seed": s,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "kind": "non_reactive",
                        "mode": "pingpong_dwell_y",
                        "x0": 3.50,
                        "y0": round(y0_0, 4),
                        "y_min": y_min,
                        "y_max": y_max,
                        "speed": v0,
                        "dwell_s": dwell,
                        "phase_s": round(ph0, 4),
                    },
                    {
                        "name": "dyn_obs_1",
                        "kind": "non_reactive",
                        "mode": "pingpong_dwell_y",
                        "x0": 6.50,
                        "y0": round(y0_1, 4),
                        "y_min": y_min,
                        "y_max": y_max,
                        "speed": v1,
                        "dwell_s": dwell,
                        "phase_s": round(ph1, 4),
                    },
                ],
            }
        )

    obs_init = [(o["name"], o["x0"], o["y0"], o["kind"]) for o in seeds[0]["obstacles"]]
    (WORLD_DIR / "perpendicular_crossing.sdf").write_text(
        render_world_sdf("perpendicular_crossing", walls, obs_init), encoding="utf-8"
    )
    return {
        "world": "perpendicular_crossing",
        "sdf": "perpendicular_crossing.sdf",
        "kind": "non_reactive",
        "start": [0.0, 0.0, 0.0],
        "goal": [9.0, 0.0, 0.0],
        "t_opt_s": round(9.0 / JACKAL_VMAX, 3),
        "timeout_s": TIMEOUT_S,
        "obstacle_radius_m": OBS_RADIUS,
        "walls": walls,
        "seeds": seeds,
    }


def _build_head_on_hallway() -> dict:
    # 2.40 m corridor (y in [-1.20, 1.20]), Start (0,0,0) -> Goal (9.5,0,0).
    t_wall = 0.20
    walls = [
        _wall("wall_north", 4.75, 1.30, 12.60, t_wall),
        _wall("wall_south", 4.75, -1.30, 12.60, t_wall),
        _wall("wall_west", -1.45, 0.0, t_wall, 2.80),
        _wall("wall_east", 10.95, 0.0, t_wall, 2.80),
    ]
    y_offsets = [-0.24, -0.20, -0.16, -0.12, -0.08, 0.08, 0.12, 0.16, 0.20, 0.24]
    speeds = [0.55, 0.57, 0.60, 0.62, 0.65, 0.55, 0.58, 0.61, 0.63, 0.65]
    seeds = []
    for s in range(10):
        y_obs = y_offsets[s]
        seeds.append(
            {
                "seed": s,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "kind": "non_reactive",
                        "mode": "trigger_waypoints",
                        "x0": 8.50,
                        "y0": y_obs,
                        "waypoints": [[8.50, y_obs], [-0.50, y_obs]],
                        "speed": speeds[s],
                        "trigger_robot_x": 0.80,
                        "delay_s": 0.0,
                    }
                ],
            }
        )
    obs_init = [(o["name"], o["x0"], o["y0"], o["kind"]) for o in seeds[0]["obstacles"]]
    (WORLD_DIR / "head_on_hallway.sdf").write_text(
        render_world_sdf("head_on_hallway", walls, obs_init), encoding="utf-8"
    )
    return {
        "world": "head_on_hallway",
        "sdf": "head_on_hallway.sdf",
        "kind": "non_reactive",
        "start": [0.0, 0.0, 0.0],
        "goal": [9.5, 0.0, 0.0],
        "t_opt_s": round(9.5 / JACKAL_VMAX, 3),
        "timeout_s": TIMEOUT_S,
        "obstacle_radius_m": OBS_RADIUS,
        "walls": walls,
        "seeds": seeds,
    }


def _build_blind_corner_emergence() -> dict:
    # 2.60 m L-corridor: east leg y in [-1.30, 1.30], north leg x in [3.60, 6.20], inner corner (3.60, 1.30).
    # Start (0,0,0) -> Goal (4.90, 6.80, pi/2).
    t_wall = 0.20
    walls = [
        # South wall of east leg: x in [-1.30, 6.40], inner face y = -1.30 -> center y = -1.40
        _wall("wall_south", 2.55, -1.40, 7.70, t_wall),
        # North wall of east leg up to inner corner x = 3.60: x in [-1.30, 3.60], inner face y = 1.30 -> center y = 1.40
        _wall("wall_north_east_leg", 1.15, 1.40, 4.90, t_wall),
        # West cap of east leg: inner face x = -1.20 -> center x = -1.30
        _wall("wall_west", -1.30, 0.0, t_wall, 3.00),
        # Inner west wall of north leg: inner face x = 3.60 -> center x = 3.50, y in [1.30, 8.20]
        _wall("wall_inner_north", 3.50, 4.75, t_wall, 6.90),
        # Outer east wall of north leg: inner face x = 6.20 -> center x = 6.30, y in [-1.50, 8.20]
        _wall("wall_outer_east", 6.30, 3.35, t_wall, 9.70),
        # North cap of north leg: inner face y = 8.00 -> center y = 8.10, x in [3.40, 6.40]
        _wall("wall_north_cap", 4.90, 8.10, 3.00, t_wall),
    ]
    x_positions = [4.15, 4.20, 4.25, 4.30, 4.35, 4.40, 4.45, 4.50, 4.55, 4.32]
    speeds = [0.75, 0.72, 0.70, 0.68, 0.65, 0.63, 0.60, 0.58, 0.55, 0.67]
    delays = [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
    seeds = []
    for s in range(10):
        x_obs = x_positions[s]
        seeds.append(
            {
                "seed": s,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "kind": "non_reactive",
                        "mode": "trigger_waypoints",
                        "x0": x_obs,
                        "y0": 3.60,
                        # Rounds corner to (x_obs, -0.55) and continues west to (-0.50, -0.55) — never parks in lane.
                        "waypoints": [[x_obs, 3.60], [x_obs, -0.55], [-0.50, -0.55]],
                        "speed": speeds[s],
                        "trigger_robot_x": 2.40,
                        "delay_s": delays[s],
                    }
                ],
            }
        )
    obs_init = [(o["name"], o["x0"], o["y0"], o["kind"]) for o in seeds[0]["obstacles"]]
    (WORLD_DIR / "blind_corner_emergence.sdf").write_text(
        render_world_sdf("blind_corner_emergence", walls, obs_init), encoding="utf-8"
    )
    # Shortest L-path length from (0,0) via (4.9,0) to (4.9,6.8): ~11.7 m.
    return {
        "world": "blind_corner_emergence",
        "sdf": "blind_corner_emergence.sdf",
        "kind": "non_reactive",
        "start": [0.0, 0.0, 0.0],
        "goal": [4.90, 6.80, round(math.pi / 2.0, 4)],
        "t_opt_s": round((4.90 + 6.80) / JACKAL_VMAX, 3),
        "timeout_s": TIMEOUT_S,
        "obstacle_radius_m": OBS_RADIUS,
        "walls": walls,
        "seeds": seeds,
    }


def _line_pingpong_state(
    t: float, p0: tuple[float, float], p1: tuple[float, float], speed: float, phase_s: float
) -> tuple[float, float]:
    dx = p1[0] - p0[0]
    dy = p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    leg = dist / speed
    cyc = 2.0 * leg
    u = (t + phase_s) % cyc
    s_frac = (u / leg) if u <= leg else (1.0 - (u - leg) / leg)
    tau_end = min(0.08, 0.40 / max(leg, 1.0e-3))
    if s_frac < tau_end:
        w = s_frac / tau_end
        s_smooth = 0.5 * tau_end * w * w
    elif s_frac > 1.0 - tau_end:
        w = (1.0 - s_frac) / tau_end
        s_smooth = 1.0 - 0.5 * tau_end * w * w
    else:
        s_smooth = 0.5 + (s_frac - 0.5) * (1.0 - tau_end) / (1.0 - 2.0 * tau_end)
    return p0[0] + s_smooth * dx, p0[1] + s_smooth * dy


def _phase_for_midpoint(t_hit: float, p0: tuple[float, float], p1: tuple[float, float], speed: float, forward: bool) -> float:
    dist = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    leg = dist / speed
    cyc = 2.0 * leg
    u_target = (0.5 * leg) if forward else (1.5 * leg)
    return float((u_target - t_hit) % cyc)


def _build_multi_agent_plaza() -> dict:
    # 10 x 10 m arena: x in [-0.75, 9.25], y in [-5.0, 5.0]. Start (0,0,0) -> Goal (8.5,0,0).
    t_wall = 0.20
    walls = [
        _wall("wall_north", 4.25, 5.10, 10.40, t_wall),
        _wall("wall_south", 4.25, -5.10, 10.40, t_wall),
        _wall("wall_west", -0.85, 0.0, t_wall, 10.40),
        _wall("wall_east", 9.35, 0.0, t_wall, 10.40),
    ]
    speeds_amr = [0.60, 0.64, 0.68, 0.72, 0.58, 0.66, 0.70, 0.62, 0.74, 0.56]
    dx_diag = [2.20, 2.10, 2.00, 2.30, 1.95, 2.15, 2.25, 2.05, 2.35, 1.90]
    sfm_v = [0.55, 0.58, 0.60, 0.52, 0.62, 0.56, 0.64, 0.54, 0.60, 0.57]
    sfm_y_shift = [-0.4, 0.4, -0.2, 0.2, 0.0, -0.3, 0.3, -0.1, 0.1, 0.5]

    seeds = []
    for s in range(10):
        # 2 oblivious crossing AMRs on symmetric wide X-diagonals intersecting (4.25, 0) with identical
        # speed and half-leg (quarter-cycle) phase offset so min distance between AMR-0 and AMR-1 is
        # mathematically >= 2.0 m for all t >= 0, while AMR-0 hits (4.25, 0) at blind arrival (~8.75 s).
        v_amr = speeds_amr[s]
        dxd = dx_diag[s] if (s % 2 == 0) else -dx_diag[s]
        p0_a = (4.25 - dxd, -3.60)
        p1_a = (4.25 + dxd, 3.60)
        p0_b = (4.25 - dxd, 3.60)
        p1_b = (4.25 + dxd, -3.60)
        leg_s = math.hypot(p1_a[0] - p0_a[0], p1_a[1] - p0_a[1]) / v_amr
        t_hit_a = 4.25 / JACKAL_VMAX - 0.15 + 0.02 * (s - 4.5)
        t_hit_b = t_hit_a + 0.5 * leg_s
        ph_a = _phase_for_midpoint(t_hit_a, p0_a, p1_a, v_amr, forward=True)
        ph_b = _phase_for_midpoint(t_hit_b, p0_b, p1_b, v_amr, forward=True)
        xa0, ya0 = _line_pingpong_state(0.0, p0_a, p1_a, v_amr, ph_a)
        xb0, yb0 = _line_pingpong_state(0.0, p0_b, p1_b, v_amr, ph_b)

        # 2 bounded-reactive SFM workers patrolling across the plaza well-separated from AMRs at t=0.
        ys = sfm_y_shift[s]
        w2_start = [1.80, round(2.80 + ys, 3)]
        w2_goal = [6.90, round(-2.60 + ys, 3)]
        w3_start = [6.90, round(2.80 - ys, 3)]
        w3_goal = [1.80, round(-2.60 - ys, 3)]

        seeds.append(
            {
                "seed": s,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "kind": "non_reactive",
                        "mode": "line_pingpong",
                        "x0": round(xa0, 4),
                        "y0": round(ya0, 4),
                        "p0": [round(p0_a[0], 4), round(p0_a[1], 4)],
                        "p1": [round(p1_a[0], 4), round(p1_a[1], 4)],
                        "speed": v_amr,
                        "phase_s": round(ph_a, 4),
                    },
                    {
                        "name": "dyn_obs_1",
                        "kind": "non_reactive",
                        "mode": "line_pingpong",
                        "x0": round(xb0, 4),
                        "y0": round(yb0, 4),
                        "p0": [round(p0_b[0], 4), round(p0_b[1], 4)],
                        "p1": [round(p1_b[0], 4), round(p1_b[1], 4)],
                        "speed": v_amr,
                        "phase_s": round(ph_b, 4),
                    },
                    {
                        "name": "dyn_obs_2",
                        "kind": "sfm",
                        "mode": "sfm_worker",
                        "x0": w2_start[0],
                        "y0": w2_start[1],
                        "waypoints": [w2_start, w2_goal],
                        "speed": sfm_v[s],
                        "fov_half_deg": 100.0,
                        "reaction_delay_s": 0.40,
                        "avoidance_share": 0.30,
                        "a_max": 0.60,
                        "inter_agent_min_d": 1.40,
                        "bounds": [-0.30, 8.80, -4.50, 4.50],
                    },
                    {
                        "name": "dyn_obs_3",
                        "kind": "sfm",
                        "mode": "sfm_worker",
                        "x0": w3_start[0],
                        "y0": w3_start[1],
                        "waypoints": [w3_start, w3_goal],
                        "speed": sfm_v[9 - s],
                        "fov_half_deg": 100.0,
                        "reaction_delay_s": 0.40,
                        "avoidance_share": 0.30,
                        "a_max": 0.60,
                        "inter_agent_min_d": 1.40,
                        "bounds": [-0.30, 8.80, -4.50, 4.50],
                    },
                ],
            }
        )
    obs_init = [(o["name"], o["x0"], o["y0"], o["kind"]) for o in seeds[0]["obstacles"]]
    (WORLD_DIR / "multi_agent_plaza.sdf").write_text(
        render_world_sdf("multi_agent_plaza", walls, obs_init), encoding="utf-8"
    )
    return {
        "world": "multi_agent_plaza",
        "sdf": "multi_agent_plaza.sdf",
        "kind": "hybrid",
        "start": [0.0, 0.0, 0.0],
        "goal": [8.5, 0.0, 0.0],
        "t_opt_s": round(8.5 / JACKAL_VMAX, 3),
        "timeout_s": TIMEOUT_S,
        "obstacle_radius_m": OBS_RADIUS,
        "walls": walls,
        "seeds": seeds,
    }


def _build_sudden_cut_in_stop() -> dict:
    # 3.00 m aisle (y in [-1.50, 1.50]), Start (0,0,0) -> Goal (9.5,0,0).
    t_wall = 0.20
    walls = [
        _wall("wall_north", 5.00, 1.60, 13.00, t_wall),
        _wall("wall_south", 5.00, -1.60, 13.00, t_wall),
        _wall("wall_west", -1.40, 0.0, t_wall, 3.40),
        _wall("wall_east", 11.40, 0.0, t_wall, 3.40),
    ]
    y_stops = [-0.10, 0.08, -0.06, 0.04, -0.02, 0.02, -0.04, 0.06, -0.08, 0.10]
    seeds = []
    for s in range(10):
        x_trig = round(1.50 + 0.80 * (s / 9.0), 4)
        x_stop = round(x_trig + 2.10, 4)  # spans [3.60, 4.40]
        y_stop = y_stops[s]
        x_cruise_trig = round(max(0.20, x_trig - 0.70), 4)
        seeds.append(
            {
                "seed": s,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "kind": "non_reactive",
                        "mode": "cut_in_stop_exit",
                        "x0": 2.20,
                        "y0": -0.85,
                        "cruise_speed": 0.55,
                        "cruise_trigger_robot_x": x_cruise_trig,
                        "cut_trigger_robot_x": x_trig,
                        "cut_target": [x_stop, y_stop],
                        "cut_duration_s": 1.80,
                        "stop_duration_s": 3.00,
                        "exit_target": [10.20, -0.85],
                        "exit_speed": 0.75,
                    }
                ],
            }
        )
    obs_init = [(o["name"], o["x0"], o["y0"], o["kind"]) for o in seeds[0]["obstacles"]]
    (WORLD_DIR / "sudden_cut_in_stop.sdf").write_text(
        render_world_sdf("sudden_cut_in_stop", walls, obs_init), encoding="utf-8"
    )
    return {
        "world": "sudden_cut_in_stop",
        "sdf": "sudden_cut_in_stop.sdf",
        "kind": "non_reactive",
        "start": [0.0, 0.0, 0.0],
        "goal": [9.5, 0.0, 0.0],
        "t_opt_s": round(9.5 / JACKAL_VMAX, 3),
        "timeout_s": TIMEOUT_S,
        "obstacle_radius_m": OBS_RADIUS,
        "walls": walls,
        "seeds": seeds,
    }


def build() -> dict:
    WORLD_DIR.mkdir(parents=True, exist_ok=True)
    scenarios = {
        "perpendicular_crossing": _build_perpendicular_crossing(),
        "head_on_hallway": _build_head_on_hallway(),
        "blind_corner_emergence": _build_blind_corner_emergence(),
        "multi_agent_plaza": _build_multi_agent_plaza(),
        "sudden_cut_in_stop": _build_sudden_cut_in_stop(),
    }
    spec = {
        "environment": "SIMULATION",
        "suite": "jazzy-dynamic-jackal",
        "platform": "clearpath_jackal",
        "speed_cap_mps": JACKAL_VMAX,
        "obstacle_model": "non-kinematic dynamic rigid cylinder driven by gz-sim-velocity-control-system",
        "set_entity_pose_used": False,
        "obstacle_radius_m": OBS_RADIUS,
        "obstacle_height_m": OBS_HEIGHT,
        "scenarios": scenarios,
    }
    SPEC_PATH.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")
    return spec


if __name__ == "__main__":
    out = build()
    print(
        json.dumps(
            {
                "wrote": str(SPEC_PATH),
                "scenarios": {k: len(v["seeds"]) for k, v in out["scenarios"].items()},
            },
            indent=2,
        )
    )
