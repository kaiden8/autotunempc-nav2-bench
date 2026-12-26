#!/usr/bin/env python3
"""Generate deterministic solid-obstacle Humble worlds, maps, and scenario specs.

SIMULATION ONLY. Obstacles are collision-enabled kinematic cylinders spanning
the TB4 2D lidar plane (~0.14 m). No Gazebo <actor> models.

Kinematic (non-static) solids are used because Ignition Fortress gpu_lidar and
the physics collision pipeline do not reliably refresh <static>true</static>
models after SetEntityPose.
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORLD_DIR = ROOT / "worlds" / "dynamic"
MAP_DIR = ROOT / "maps" / "dynamic"
SPEC_PATH = WORLD_DIR / "scenarios.json"

OBS_RADIUS = 0.30
OBS_HEIGHT = 0.90
SCAN_Z_M = 0.1395  # TB4 lite: rplidar_z 0.0753 + base_link_z 0.0642
RESOLUTION = 0.05
CROSS_Y = 0.72  # 5 cm clear of the ±1.07 m inner wall faces


def _box_model(name: str, x: float, y: float, z: float, sx: float, sy: float, sz: float) -> str:
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>
          <material>
            <ambient>0.55 0.55 0.58 1</ambient>
            <diffuse>0.55 0.55 0.58 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def _obstacle_model(name: str, x: float, y: float) -> str:
    z = 0.5 * OBS_HEIGHT
    return f"""
    <model name="{name}">
      <static>false</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <kinematic>true</kinematic>
        <gravity>false</gravity>
        <inertial>
          <mass>8.0</mass>
          <inertia>
            <ixx>0.4</ixx><iyy>0.4</iyy><izz>0.4</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz>
          </inertia>
        </inertial>
        <collision name="collision">
          <geometry>
            <cylinder><radius>{OBS_RADIUS:.3f}</radius><length>{OBS_HEIGHT:.3f}</length></cylinder>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <cylinder><radius>{OBS_RADIUS:.3f}</radius><length>{OBS_HEIGHT:.3f}</length></cylinder>
          </geometry>
          <material>
            <ambient>0.90 0.25 0.10 1</ambient>
            <diffuse>0.90 0.25 0.10 1</diffuse>
          </material>
          <laser_retro>100.0</laser_retro>
        </visual>
      </link>
      <!-- Kinematic solid: SetEntityPose updates gpu_lidar and collisions. -->
    </model>"""


def _world_sdf(name: str, walls: list[tuple], obstacles: list[tuple]) -> str:
    wall_xml = "\n".join(_box_model(*w) for w in walls)
    obs_xml = "\n".join(_obstacle_model(*o) for o in obstacles)
    return f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="{name}">
    <physics type="ode">
      <max_step_size>0.003</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>1 1 1 1</ambient>
      <background>0.3 0.7 0.9 1</background>
      <shadows>0</shadows>
      <grid>false</grid>
    </scene>
    <!-- Directional lights crash headless Fortress ogre2 in this image; warehouse.sdf leaves sun commented out. -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </visual>
      </link>
    </model>
    {wall_xml}
    {obs_xml}
  </world>
</sdf>
"""


def _occupied(x: float, y: float, walls: list[tuple]) -> bool:
    for _name, cx, cy, _cz, sx, sy, _sz in walls:
        if abs(x - cx) <= 0.5 * sx and abs(y - cy) <= 0.5 * sy:
            return True
    return False


def _write_map(name: str, walls: list[tuple], origin_x: float, origin_y: float, width_m: float, height_m: float) -> None:
    MAP_DIR.mkdir(parents=True, exist_ok=True)
    cols = int(round(width_m / RESOLUTION))
    rows = int(round(height_m / RESOLUTION))
    pixels = bytearray(cols * rows)
    for r in range(rows):
        # PGM row 0 is the top of the image; occupancy origin is bottom-left.
        y = origin_y + (rows - 1 - r + 0.5) * RESOLUTION
        for c in range(cols):
            x = origin_x + (c + 0.5) * RESOLUTION
            pixels[r * cols + c] = 0 if _occupied(x, y, walls) else 254
    pgm = MAP_DIR / f"{name}.pgm"
    with pgm.open("wb") as fh:
        fh.write(f"P5\n{cols} {rows}\n255\n".encode("ascii"))
        fh.write(pixels)
    yaml = MAP_DIR / f"{name}.yaml"
    yaml.write_text(
        "\n".join(
            [
                f"image: {name}.pgm",
                "mode: trinary",
                f"resolution: {RESOLUTION}",
                f"origin: [{origin_x:.3f}, {origin_y:.3f}, 0.0]",
                "negate: 0",
                "occupied_thresh: 0.65",
                "free_thresh: 0.25",
                "",
            ]
        ),
        encoding="utf-8",
    )


def _wall(name: str, x: float, y: float, sx: float, sy: float) -> tuple:
    return (name, x, y, 0.5, sx, sy, 1.0)


def build() -> dict:
    WORLD_DIR.mkdir(parents=True, exist_ok=True)
    scenarios = {}

    # 1) crossing_corridor: 2.14 m wide hall, two ping-pong crossers at y=±0.72.
    walls = [
        _wall("wall_south", 3.5, -1.15, 10.0, 0.16),
        _wall("wall_north", 3.5, 1.15, 10.0, 0.16),
        _wall("wall_west", -1.20, 0.0, 0.16, 2.46),
        _wall("wall_east", 8.20, 0.0, 0.16, 2.46),
    ]
    obstacles = [("dyn_obs_0", 2.50, -CROSS_Y), ("dyn_obs_1", 4.40, CROSS_Y)]
    (WORLD_DIR / "crossing_corridor.sdf").write_text(
        _world_sdf("crossing_corridor", walls, obstacles), encoding="utf-8"
    )
    _write_map("crossing_corridor", walls, -1.6, -1.6, 10.2, 3.2)
    scenarios["crossing_corridor"] = {
        "world": "crossing_corridor",
        "map": "crossing_corridor",
        "start": [0.0, 0.0, 0.0],
        "goal": [6.6, 0.0, 0.0],
        "timeout_s": 240.0,
        "obstacle_radius_m": OBS_RADIUS,
        "obstacle_height_m": OBS_HEIGHT,
        "scan_plane_z_m": SCAN_Z_M,
        "description": (
            "Two kinematic cylinders ping-pong between y=-0.72 and y=+0.72 so they "
            "are still moving when TB4 reaches x=2.5 m and x=4.4 m."
        ),
        "offsets": [
            {
                "id": 0,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "pingpong_y",
                        "x0": 2.50,
                        "y0": -CROSS_Y,
                        "y_min": -CROSS_Y,
                        "y_max": CROSS_Y,
                        "speed": 0.55,
                        "delay_s": 0.0,
                    },
                    {
                        "name": "dyn_obs_1",
                        "mode": "pingpong_y",
                        "x0": 4.40,
                        "y0": CROSS_Y,
                        "y_min": -CROSS_Y,
                        "y_max": CROSS_Y,
                        "speed": 0.55,
                        "delay_s": 1.0,
                    },
                ],
            },
            {
                "id": 1,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "pingpong_y",
                        "x0": 2.50,
                        "y0": -CROSS_Y,
                        "y_min": -CROSS_Y,
                        "y_max": CROSS_Y,
                        "speed": 0.65,
                        "delay_s": 1.0,
                    },
                    {
                        "name": "dyn_obs_1",
                        "mode": "pingpong_y",
                        "x0": 4.40,
                        "y0": CROSS_Y,
                        "y_min": -CROSS_Y,
                        "y_max": CROSS_Y,
                        "speed": 0.70,
                        "delay_s": 2.0,
                    },
                ],
            },
            {
                "id": 2,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "pingpong_y",
                        "x0": 2.50,
                        "y0": -CROSS_Y,
                        "y_min": -CROSS_Y,
                        "y_max": CROSS_Y,
                        "speed": 0.75,
                        "delay_s": 2.0,
                    },
                    {
                        "name": "dyn_obs_1",
                        "mode": "pingpong_y",
                        "x0": 4.40,
                        "y0": CROSS_Y,
                        "y_min": -CROSS_Y,
                        "y_max": CROSS_Y,
                        "speed": 0.80,
                        "delay_s": 2.0,
                    },
                ],
            },
        ],
    }

    # 2) oncoming_hallway: 2.00 m clear corridor (walls at y=±1.08, thickness 0.16).
    walls = [
        _wall("wall_south", 3.5, -1.08, 10.0, 0.16),
        _wall("wall_north", 3.5, 1.08, 10.0, 0.16),
        _wall("wall_west", -1.20, 0.0, 0.16, 2.32),
        _wall("wall_east", 8.20, 0.0, 0.16, 2.32),
    ]
    obstacles = [("dyn_obs_0", 6.40, 0.0)]
    (WORLD_DIR / "oncoming_hallway.sdf").write_text(
        _world_sdf("oncoming_hallway", walls, obstacles), encoding="utf-8"
    )
    _write_map("oncoming_hallway", walls, -1.6, -1.5, 10.2, 3.0)
    scenarios["oncoming_hallway"] = {
        "world": "oncoming_hallway",
        "map": "oncoming_hallway",
        "start": [0.0, 0.0, 0.0],
        "goal": [7.0, 0.0, 0.0],
        "timeout_s": 240.0,
        "obstacle_radius_m": OBS_RADIUS,
        "obstacle_height_m": OBS_HEIGHT,
        "scan_plane_z_m": SCAN_Z_M,
        "description": (
            "One kinematic cylinder holds at (6.4, 0.0) until TB4 reaches x>=1.0 m, "
            "then moves head-on toward (0.5, 0.0) at 0.55 m/s in a 2.00 m hallway."
        ),
        "offsets": [
            {
                "id": 0,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "trigger_lerp",
                        "x0": 6.40,
                        "y0": 0.0,
                        "x1": 0.50,
                        "y1": 0.0,
                        "speed": 0.55,
                        "delay_s": 0.0,
                        "trigger_robot_x": 1.0,
                    }
                ],
            },
            {
                "id": 1,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "trigger_lerp",
                        "x0": 6.40,
                        "y0": 0.0,
                        "x1": 0.50,
                        "y1": 0.0,
                        "speed": 0.55,
                        "delay_s": 1.2,
                        "trigger_robot_x": 1.0,
                    }
                ],
            },
            {
                "id": 2,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "trigger_lerp",
                        "x0": 6.40,
                        "y0": 0.0,
                        "x1": 0.50,
                        "y1": 0.0,
                        "speed": 0.55,
                        "delay_s": 2.4,
                        "trigger_robot_x": 1.0,
                    }
                ],
            },
        ],
    }

    # 3) blind_corner_ambush: north leg terminates at the inner corner (x=3.15).
    walls = [
        _wall("wall_south", 2.0, -0.95, 7.2, 0.16),
        _wall("wall_north_leg", 0.975, 0.95, 4.51, 0.16),
        _wall("wall_west", -1.20, 0.0, 0.16, 2.06),
        _wall("wall_outer_east", 5.05, 2.20, 0.16, 6.5),
        _wall("wall_inner_corner", 3.15, 3.15, 0.16, 4.3),
        _wall("wall_north_end", 4.10, 5.35, 2.1, 0.16),
        _wall("wall_corner_south_east", 5.05, -0.95, 0.16, 0.16),
    ]
    obstacles = [("dyn_obs_0", 4.10, 3.40)]
    (WORLD_DIR / "blind_corner_ambush.sdf").write_text(
        _world_sdf("blind_corner_ambush", walls, obstacles), encoding="utf-8"
    )
    _write_map("blind_corner_ambush", walls, -1.6, -1.5, 7.2, 7.3)
    scenarios["blind_corner_ambush"] = {
        "world": "blind_corner_ambush",
        "map": "blind_corner_ambush",
        "start": [0.0, 0.0, 0.0],
        "goal": [4.10, 4.40, 1.5708],
        "timeout_s": 240.0,
        "obstacle_radius_m": OBS_RADIUS,
        "obstacle_height_m": OBS_HEIGHT,
        "scan_plane_z_m": SCAN_Z_M,
        "description": (
            "A kinematic cylinder holds hidden at (4.10, 3.40) until TB4 reaches "
            "x>=2.2 m, then moves down to (4.10, 0.35) at 0.65 m/s as the robot "
            "rounds the corner."
        ),
        "offsets": [
            {
                "id": 0,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "trigger_lerp",
                        "x0": 4.10,
                        "y0": 3.40,
                        "x1": 4.10,
                        "y1": 0.35,
                        "speed": 0.65,
                        "delay_s": 0.0,
                        "trigger_robot_x": 2.2,
                    }
                ],
            },
            {
                "id": 1,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "trigger_lerp",
                        "x0": 4.10,
                        "y0": 3.40,
                        "x1": 4.10,
                        "y1": 0.35,
                        "speed": 0.65,
                        "delay_s": 0.8,
                        "trigger_robot_x": 2.2,
                    }
                ],
            },
            {
                "id": 2,
                "obstacles": [
                    {
                        "name": "dyn_obs_0",
                        "mode": "trigger_lerp",
                        "x0": 4.10,
                        "y0": 3.40,
                        "x1": 4.10,
                        "y1": 0.35,
                        "speed": 0.65,
                        "delay_s": 1.6,
                        "trigger_robot_x": 2.2,
                    }
                ],
            },
        ],
    }

    spec = {
        "environment": "SIMULATION",
        "obstacle_model": "kinematic collision-enabled cylinder moved by /world/<name>/set_pose",
        "actor_models": False,
        "scenarios": scenarios,
    }
    SPEC_PATH.write_text(json.dumps(spec, indent=2) + "\n", encoding="utf-8")
    return spec


if __name__ == "__main__":
    spec = build()
    print(json.dumps({"wrote": str(SPEC_PATH), "scenarios": list(spec["scenarios"])}, indent=2))
