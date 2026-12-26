# ROS 2 Jazzy + Clearpath Jackal Dynamic-Obstacle Benchmark Report

**environment=SIMULATION** (Gazebo Harmonic + Clearpath Jackal 0.50 m/s, velocity-controlled non-kinematic cylinders, zero `SetEntityPose`).

- `engine_commit`: `70b0d17f975666e3e06c91a895cb0434743889b6`
- Completion time (`Time succ s`) is aggregated **strictly over `succeeded` trials**.
- Wilson 95% confidence intervals and exact two-sided paired McNemar p-values (`autotunempc_cbf_tracker` vs each baseline).

## Headline Results — Real-Sensor Arms (Tier 1 & Tier 2)

| Tier | Controller | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{dyn}$ | Time succ s | Min $d_{dyn}$ m | Solve mean/p95/max ms | MINSTEP | CPU ctrl/trk/tot % |
|---|---|---|---:|---:|---:|---:|---:|---|---:|---|
| tier2 | `autotunempc_cbf_tracker` | 44/50 (88.0%, [76.2, 94.4]%) | 2 | 4 | 0.7693 | 21.74 | 0.239 | 1.462/2.774/12.854 | 0 | 17.5 / 2.0 / 19.5 |
| tier1 | `autotunempc_scan_only` | 18/50 (36.0%, [24.1, 49.9]%) | 32 | 0 | 0.3111 | 21.41 | 0.098 | 1.454/2.618/17.332 | 0 | 17.2 / 0.0 / 17.2 |
| tier1 | `mppi` | 18/50 (36.0%, [24.1, 49.9]%) | 32 | 0 | 0.2991 | 22.32 | 0.089 | n/a | n/a | 19.2 / 0.0 / 19.2 |
| tier1 | `rpp` | 12/50 (24.0%, [14.3, 37.4]%) | 38 | 0 | 0.2055 | 22.27 | 0.069 | n/a | n/a | 14.8 / 0.0 / 14.8 |

## Segregated Tier-3 Oracle Ablation (LOS-Gated Ground Truth)

| Tier | Controller | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{dyn}$ | Time succ s | Min $d_{dyn}$ m | Solve mean/p95/max ms | MINSTEP | CPU ctrl/trk/tot % |
|---|---|---|---:|---:|---:|---:|---:|---|---:|---|
| tier3 | `autotunempc_cbf_gt` | 47/50 (94.0%, [83.8, 97.9]%) | 0 | 3 | 0.8247 | 21.74 | 0.247 | 1.476/2.762/9.696 | 0 | 17.8 / 0.0 / 17.8 |

## Paired Exact McNemar Tests (`autotunempc_cbf_tracker` vs Other Arms)

| Comparison | Paired N | Tracker-only wins (b) | Baseline-only wins (c) | Exact McNemar p-value |
|---|---:|---:|---:|---:|
| `cbf_tracker` vs `autotunempc_scan_only` | 50 | 28 | 2 | 0.0000 |
| `cbf_tracker` vs `mppi` | 50 | 26 | 0 | 0.0000 |
| `cbf_tracker` vs `rpp` | 50 | 32 | 0 | 0.0000 |
| `cbf_tracker` vs `autotunempc_cbf_gt` | 50 | 1 | 4 | 0.3750 |

## Per-Scenario Breakdown

| Scenario | Controller | Success | Coll | T/O | Mean $S_{dyn}$ | Time succ s | Min $d_{dyn}$ m |
|---|---|---:|---:|---:|---:|---:|---:|
| `perpendicular_crossing` | `autotunempc_cbf_tracker` | 10/10 | 0 | 0 | 0.8940 | 20.14 | 0.247 |
| `perpendicular_crossing` | `autotunempc_scan_only` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.005 |
| `perpendicular_crossing` | `mppi` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.007 |
| `perpendicular_crossing` | `rpp` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.006 |
| `perpendicular_crossing` | `autotunempc_cbf_gt` | 10/10 | 0 | 0 | 0.8948 | 20.12 | 0.233 |
| `head_on_hallway` | `autotunempc_cbf_tracker` | 9/10 | 1 | 0 | 0.7565 | 22.67 | 0.134 |
| `head_on_hallway` | `autotunempc_scan_only` | 3/10 | 7 | 0 | 0.2838 | 20.09 | 0.048 |
| `head_on_hallway` | `mppi` | 3/10 | 7 | 0 | 0.2925 | 19.49 | 0.029 |
| `head_on_hallway` | `rpp` | 2/10 | 8 | 0 | 0.1818 | 20.90 | 0.016 |
| `head_on_hallway` | `autotunempc_cbf_gt` | 10/10 | 0 | 0 | 0.9079 | 20.95 | 0.190 |
| `blind_corner_emergence` | `autotunempc_cbf_tracker` | 6/10 | 0 | 4 | 0.5567 | 25.26 | 0.194 |
| `blind_corner_emergence` | `autotunempc_scan_only` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.003 |
| `blind_corner_emergence` | `mppi` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.007 |
| `blind_corner_emergence` | `rpp` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.006 |
| `blind_corner_emergence` | `autotunempc_cbf_gt` | 7/10 | 0 | 3 | 0.6183 | 26.51 | 0.190 |
| `multi_agent_plaza` | `autotunempc_cbf_tracker` | 9/10 | 1 | 0 | 0.7577 | 20.39 | 0.217 |
| `multi_agent_plaza` | `autotunempc_scan_only` | 5/10 | 5 | 0 | 0.4020 | 21.17 | 0.042 |
| `multi_agent_plaza` | `mppi` | 5/10 | 5 | 0 | 0.3990 | 21.39 | 0.025 |
| `multi_agent_plaza` | `rpp` | 0/10 | 10 | 0 | 0.0000 | n/a | -0.003 |
| `multi_agent_plaza` | `autotunempc_cbf_gt` | 10/10 | 0 | 0 | 0.8284 | 20.76 | 0.211 |
| `sudden_cut_in_stop` | `autotunempc_cbf_tracker` | 10/10 | 0 | 0 | 0.8816 | 21.60 | 0.403 |
| `sudden_cut_in_stop` | `autotunempc_scan_only` | 10/10 | 0 | 0 | 0.8696 | 21.93 | 0.409 |
| `sudden_cut_in_stop` | `mppi` | 10/10 | 0 | 0 | 0.8039 | 23.65 | 0.406 |
| `sudden_cut_in_stop` | `rpp` | 10/10 | 0 | 0 | 0.8456 | 22.55 | 0.341 |
| `sudden_cut_in_stop` | `autotunempc_cbf_gt` | 10/10 | 0 | 0 | 0.8743 | 21.81 | 0.409 |

