# Nav2 external benchmark protocol

This note locks the untouched upstream Nav2 baseline configs and the
simulation metrics for the ROS 2 Jazzy + Gazebo Harmonic campaign in this
repository. The locked 400-trial results live in
[`results/dynamic_jazzy_trials.csv`](../results/dynamic_jazzy_trials.csv) and
[`results/barn_50world_trials.csv`](../results/barn_50world_trials.csv).
Those files are `environment=SIMULATION`, not hardware.

This repository vendors the Jazzy Dockerfiles, worlds, launch files, and
baseline YAMLs used by that campaign. ROS 2 and Gazebo themselves are
installed by the container images; they are not reimplemented here.

Simulation and bag replay stay labeled as such. These numbers are not hardware
results.

## Scope

Compare the campaign controllers on the same maps, robot footprint, planner,
and goal checker:

1. AutoTuneMPC Nav2 plugin from the locked `v1.5.0` (`70b0d17`) vendor tree
2. Upstream Nav2 MPPI, stock parameters below
3. Upstream Nav2 Regulated Pure Pursuit (RPP), stock parameters below

Do not retune MPPI or RPP for the comparison. Do not change critic weights,
batch size, horizon, or lookahead.

The 400-trial campaign ran on **ROS 2 Jazzy**. Several locked values below
are unchanged Nav2 C++ stock defaults, including MPPI `batch_size: 1000` and
RPP `desired_linear_vel: 0.5`. Later Nav2 releases rename
`desired_linear_vel` to `max_linear_vel`. The Jazzy YAMLs in `configs/` set
both names to `0.5`.

Humble YAMLs under `configs/humble/` keep the same locked MPPI/RPP numbers
for the earlier TurtleBot 4 suite. The published 400-trial tables use the
Jazzy Jackal configs.

## Locked MPPI defaults

Plugin: `nav2_mppi_controller::MPPIController`

Verified against every `nav2_mppi.yaml` under `configs/`.

| Parameter | Locked value |
|---|---|
| `batch_size` | `1000` |
| `time_steps` | `56` |
| `model_dt` | `0.05` |
| `iteration_count` | `1` |
| `motion_model` | `DiffDrive` unless the platform is holonomic or Ackermann |
| critic weights | Nav2 stock values |

Stock critic weights:

| Critic | Weight |
|---|---|
| ConstraintCritic `cost_weight` | `4.0` |
| GoalCritic `cost_weight` | `5.0` |
| GoalAngleCritic `cost_weight` | `3.0` |
| CostCritic `cost_weight` | `3.81` |
| PathAlignCritic `cost_weight` | `10.0` |
| PathFollowCritic `cost_weight` | `5.0` |
| PathAngleCritic `cost_weight` | `2.0` |
| PreferForwardCritic `cost_weight` | `5.0` |
| ObstaclesCritic `critical_weight` | `20.0` |
| ObstaclesCritic `repulsion_weight` | `1.5` |
| TwirlingCritic `cost_weight` | `10.0` |
| VelocityDeadbandCritic `cost_weight` | `35.0` |

Leave `vx_std=0.2`, `wz_std=0.4`, `vx_max=0.5`, `temperature=0.3`, and
`gamma=0.015` at the Nav2 defaults unless a platform cannot move at those
limits. Record any such platform limit in the trial log.

`batch_size: 1000` is the Nav2 C++ stock default used by this campaign. It is
not the 30 Hz Clearpath YAML example that sets `batch_size: 2000`.

## Locked RPP defaults

Plugin: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`

Verified against every `nav2_rpp.yaml` under `configs/`.

| Parameter | Locked value |
|---|---|
| `desired_linear_vel` | `0.5` |
| `max_linear_vel` | `0.5` |
| `lookahead_dist` | `0.6` |
| `min_lookahead_dist` | `0.3` |
| `max_lookahead_dist` | `0.9` |
| `lookahead_time` | `1.5` |
| `use_velocity_scaled_lookahead_dist` | `false` |

Humble exposes `desired_linear_vel`. Later Nav2 releases rename that field to
`max_linear_vel`. Either name must carry `0.5`. The checked-in YAMLs set both.

## Suite A (250-trial dynamic obstacle) and Suite B (150-trial static BARN)

### Suite A — 250-trial dynamic-obstacle campaign

ROS 2 Jazzy + Clearpath Jackal at `0.50 m/s`, `20 Hz`. Five interactive
scenarios × 10 deterministic seeds × 5 arms = 250 trials.

- Dynamic obstacles are velocity-controlled rigid cylinders. The Jazzy driver
  uses zero `SetEntityPose` teleportation.
- Trials fail-fast on first geometric penetration: `d_dyn <= 0 m` or
  `d_static <= 0 m`.
- Arms stay separated by sensor tier:
  - Tier 1: raw `/scan` (`autotunempc_scan_only`, stock `mppi`, stock `rpp`)
  - Tier 2: `/scan` plus `lidar_obstacle_tracker_cpp` (`autotunempc_cbf_tracker`)
  - Tier 3: line-of-sight-gated ground-truth oracle (`autotunempc_cbf_gt`)
- `S_dyn` is `0` on failure. On success it is `t_opt / clamp(t, t_opt, 3 t_opt)`.
- Success rates report Wilson 95% confidence intervals.
- Pairwise arm comparisons use paired exact two-sided McNemar tests.

The locked Suite A tracker for the published 400-trial tables is the original
`v1.5.0` C++ node: Dietmayer clustering, chassis self-mask, 4-state
constant-velocity Kalman tracks, and Mahalanobis gating. The current
`src/lidar_obstacle_tracker_cpp/` tree was later synced to a 2-mode IMM
tracker with `/scan_static`. That later source is not a re-score of the locked
CSVs.

### Suite B — 150-trial static 50-world BARN sweep

Worlds `range(0, 300, 6)` × 3 controllers (`autotunempc`, `mppi`, `rpp`) =
150 trials. Unmodified upstream `BARN_runner.launch.py` and
`localization.yaml`. Static BARN trials have no moving cylinders.

## Worlds and labeling

- BARN worlds and the stock Nav2 Gazebo worlds are simulation.
- Record the world name, robot model, planner, controller frequency, and
  whether the trial is simulation or bag replay.
- Do not describe a Gazebo or BARN trial as hardware.

## Metrics to log per trial

| Metric | Definition |
|---|---|
| Success | Goal reached before the trial timeout, without a collision |
| Collisions | Count of footprint intersections with lethal obstacles |
| Completion time | Seconds from start to goal, or timeout if the trial fails |
| CPU | Mean controller-process CPU percent over the trial |

Also log recoveries, controller exceptions, and whether the run was simulation
or bag replay. Report every trial, including failures.

## What this protocol claims

This file locks the baseline configs and the metrics the campaign recorded.
The completed 400-trial tables are in `results/`. Those numbers stay labeled
`environment=SIMULATION`.
