# Nav2 external benchmark protocol

This note locks the untouched upstream Nav2 Humble baseline configs and the
simulation metrics for an external BARN / Nav2 Gazebo comparison. It is a
docs-only protocol. This repository does not vendor ROS 2 or Gazebo, and a run
that uses those stacks lives outside this tree.

Simulation and bag replay stay labeled as such. These numbers are not hardware
results.

## Scope

Compare three controllers on the same maps, robot footprint, planner, and
goal checker:

1. AutoTuneMPC Nav2 plugin exported from this engine
2. Upstream Nav2 Humble MPPI, stock parameters below
3. Upstream Nav2 Humble Regulated Pure Pursuit (RPP), stock parameters below

Do not retune MPPI or RPP for the comparison. Do not change critic weights,
batch size, horizon, or lookahead.

## Locked MPPI Humble defaults

Plugin: `nav2_mppi_controller::MPPIController`

| Parameter | Locked value |
|---|---|
| `batch_size` | `1000` |
| `time_steps` | `56` |
| `model_dt` | `0.05` |
| `iteration_count` | `1` |
| `motion_model` | `DiffDrive` unless the platform is holonomic or Ackermann |
| critic weights | Humble stock values |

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
`gamma=0.015` at the Humble defaults unless a platform cannot move at those
limits. Record any such platform limit in the trial log.

## Locked RPP Humble defaults

Plugin: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`

| Parameter | Locked value |
|---|---|
| `desired_linear_vel` / `max_linear_vel` | `0.5` |
| `lookahead_dist` | `0.6` |
| `min_lookahead_dist` | `0.3` |
| `max_lookahead_dist` | `0.9` |
| `lookahead_time` | `1.5` |
| `use_velocity_scaled_lookahead_dist` | `false` |

Humble exposes `desired_linear_vel`. Later Nav2 releases rename that field to
`max_linear_vel`. Either name must carry `0.5`.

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

## What this protocol does not claim

This file does not report a completed BARN or Gazebo campaign. It only locks
the baseline configs and the metrics an external run must record.
