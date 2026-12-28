# AutoTuneMPC Nav2 External Benchmark (`v1.5.0`, ROS 2 Jazzy + Clearpath Jackal)

Standalone, Docker-reproducible external benchmark evaluating **AutoTuneMPC `v1.5.0`** (engine commit `70b0d17f975666e3e06c91a895cb0434743889b6`) head-to-head against untouched upstream **Nav2 MPPI** (`batch_size=1000`, the Nav2 Jazzy C++ stock default) and **Nav2 Regulated Pure Pursuit (RPP)** across **400 Gazebo Harmonic simulation trials** on ROS 2 Jazzy + Clearpath Jackal (`0.50 m/s` platform speed cap, `20 Hz` control loop):

1. **Suite A — 250-Trial Dynamic-Obstacle Benchmark** (`5` interactive moving-cylinder scenarios × `10` deterministic seeds × `5` arms; velocity-controlled rigid cylinders with zero `SetEntityPose` teleportation and fail-fast termination on first contact $d_{\text{dyn}} \le 0\text{ m}$).
2. **Suite B — 150-Trial Official 50-World BARN Challenge Sweep** (`range(0, 300, 6)` — every 6th BARN world across all 5 difficulty quintiles × `3` controllers, unmodified upstream `BARN_runner.launch.py` and `localization.yaml`).

> **Simulation Notice (`environment=SIMULATION`):** All 400 trials in this repository are Gazebo Harmonic / BARN simulation results, **not** physical hardware measurements. For the real-world **18.66 m loose-dirt 4WD skid-steer rover slalom** (`hardware_validation/`), physical microcontroller (`ESP32-S3`, `STM32L4S5`, `ESP32-C6`, `STM32G070`) and x86_64 edge-SBC (`LattePanda Sigma`) benchmarks, see [autotunempc.com/benchmarks](https://autotunempc.com/benchmarks) and [kaiden8/autotunempc-examples](https://github.com/kaiden8/autotunempc-examples).

---

## Headline Results (`v1.5.0`, Engine `70b0d17`, 400 Locked Trials)

### 1. Dynamic-Obstacle Suite — 250 Trials (ROS 2 Jazzy + Clearpath Jackal `0.50 m/s`)

Full per-trial CSV: [`results/dynamic_jazzy_trials.csv`](results/dynamic_jazzy_trials.csv) · Full report: [`results/dynamic_jazzy_release/dynamic_jazzy_report.md`](results/dynamic_jazzy_release/dynamic_jazzy_report.md) · Synchronized 2×2 replay video: [`results/dynamic_jazzy_release/figures/demo_split_2x2.mp4`](results/dynamic_jazzy_release/figures/demo_split_2x2.mp4)

<p align="center">
  <img src="results/dynamic_jazzy_release/figures/fig1_pareto_success_vs_cpu.png" alt="Dynamic-Obstacle Pareto Frontier: Success Rate vs Total CPU" width="82%" />
</p>

#### Real-Sensor Arms (Tier 1 Raw `/scan` & Tier 2 `/scan` + `lidar_obstacle_tracker_cpp`)

| Tier | Controller Arm | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{\text{dyn}}$ | Succeeded Time (s) | Min $d_{\text{dyn}}$ (m) | `acados` Solve Mean / p95 / Max (ms) | `MINSTEP` | CPU ctrl / trk / tot (%) |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | ---: | :---: | ---: | :---: |
| **Tier 2** | **`autotunempc_cbf_tracker`** | **44/50 (88.0%, [76.2, 94.4]%)** | **2** | **4** | **0.7693** | 21.74 | **0.239** | 1.462 / 2.774 / 12.854 | **0** | **17.5 / 2.0 / 19.5** |
| Tier 1 | `autotunempc_scan_only` | 18/50 (36.0%, [24.1, 49.9]%) | 32 | 0 | 0.3111 | 21.41 | 0.098 | 1.454 / 2.618 / 17.332 | 0 | 17.2 / 0.0 / 17.2 |
| Tier 1 | `mppi` (stock `B=1000`) | 18/50 (36.0%, [24.1, 49.9]%) | 32 | 0 | 0.2991 | 22.32 | 0.089 | n/a | n/a | 19.2 / 0.0 / 19.2 |
| Tier 1 | `rpp` (stock `0.50 m/s`) | 12/50 (24.0%, [14.3, 37.4]%) | 38 | 0 | 0.2055 | 22.27 | 0.069 | n/a | n/a | 14.8 / 0.0 / 14.8 |

#### Segregated Tier-3 Simulation Oracle Ablation (LOS-Gated Ground Truth)

| Tier | Controller Arm | Success (Wilson 95% CI) | Coll | T/O | Mean $S_{\text{dyn}}$ | Succeeded Time (s) | Min $d_{\text{dyn}}$ (m) | `acados` Solve Mean / p95 / Max (ms) | `MINSTEP` | CPU ctrl / trk / tot (%) |
| :--- | :--- | :--- | ---: | ---: | ---: | ---: | ---: | :---: | ---: | :---: |
| Tier 3 | `autotunempc_cbf_gt` *(Sim Oracle)* | 47/50 (94.0%, [83.8, 97.9]%) | 0 | 3 | 0.8247 | 21.74 | 0.247 | 1.476 / 2.762 / 9.696 | 0 | 17.8 / 0.0 / 17.8 |

- **Paired Exact Two-Sided McNemar Tests:** `autotunempc_cbf_tracker` beats `autotunempc_scan_only` (`b=28, c=2, p < 0.0001`), stock `mppi` (`b=26, c=0, p < 0.0001`), and stock `rpp` (`b=32, c=0, p < 0.0001`), while matching the Tier-3 ground-truth oracle within statistical noise (`b=1, c=4, p = 0.3750`).

<p align="center">
  <img src="results/dynamic_jazzy_release/figures/fig2_outcomes_and_clearance.png" alt="Outcome Breakdown and Minimum Dynamic Clearance Distribution" width="96%" />
</p>

<p align="center">
  <img src="results/dynamic_jazzy_release/figures/fig3_strobe_and_signals.png" alt="Time-Synchronized Footprint Strobe and Telemetry Signals" width="96%" />
</p>

---

### 2. Official 50-World Static BARN Challenge Sweep — 150 Trials (`range(0, 300, 6)`)

Full per-trial CSV: [`results/barn_50world_trials.csv`](results/barn_50world_trials.csv) · Full report: [`results/barn_50world_report.md`](results/barn_50world_report.md)

| Controller | Success | Collisions | Timeouts | Succeeded Mean / Med (s) | All-Trial Mean / Med (s) | Mean BARN Score | `acados` Solve Mean / p95 / Max (ms) | `ACADOS_MINSTEP` | `controller_server` CPU (%) |
| :--- | :---: | ---: | ---: | :---: | :---: | ---: | :---: | ---: | ---: |
| **Stock Nav2 `rpp`** *(Static Winner)* | **43/50 (86.0%)** | **0** | **7** | **32.48 / 28.89** | **41.94 / 29.54** | **0.1603** | n/a | n/a | **11.03** |
| **AutoTuneMPC (`autotunempc`)** | 42/50 (84.0%) | 1 | 7 | 37.21 / 33.61 | 45.71 / 34.01 | 0.1451 | 1.747 / 3.798 / 13.209 | **0** | 13.06 |
| Stock Nav2 `mppi` (`B=1000`) | 39/50 (78.0%) | 0 | 11 | 45.14 / 42.82 | 57.21 / 50.19 | 0.1163 | n/a | n/a | 16.28 |

*`Succeeded Mean / Med (s)` aggregates strictly over `succeeded` trials; `All-Trial Mean / Med (s)` includes `100 s` timeouts and the `22.94 s` World 264 collision at the recorded BARN completion time.*

---

## Honest Engineering Disclosures & Limitations (Red-Team Audit)

1. **3-Layer Local Architecture (Not Raw NMPC or CBF-QP Alone):**
   The `88.0%` (`44/50`) Tier-2 dynamic result comes from a **3-layer local stack**:
   - **(a) `src/lidar_obstacle_tracker_cpp`** (Apache-2.0, `2.0%` mean CPU on the locked campaign): the published 400-trial Tier-2 arm used the original `v1.5.0` C++ tracker — Dietmayer adaptive thresholds, Jackal chassis self-mask, and 4-state constant-velocity Kalman tracks with Mahalanobis gating. The tree on disk now contains the later Sprint-1 sync: 2-mode IMM (static + constant velocity), 3D TF, and `/scan_static` masking. That IMM source is not a re-score of the locked CSVs; newer IMM + `/scan_static` tracker updates also live in [kaiden8/autotunempc-examples](https://github.com/kaiden8/autotunempc-examples).
   - **(b) `shape_crossing_yield_reference_noalloc`**: a zero-allocation predictive crossing-yield reference shaper inside the C++20 controller that detects impending ray-disk crossing conflicts along the horizon and smoothly modulates the local reference velocity to yield *before* entering the conflict zone (visible at `t = 6.2 s` in `fig3`).
   - **(c) `acados` SQP-RTI Receding-Horizon NMPC + Composite-CBF / Clamped-ACI Filter** (`17.5%` mean CPU): tracks the shaped reference under `IcrSkidSteerModel` kinematic/slew bounds while enforcing last-resort velocity safety constraints.

2. **Stock MPPI (`B=1000`) Parity & `autotunempc_scan_only` Ablation:**
   Baseline configs follow the locked protocol in [`docs/nav2_benchmark_protocol.md`](docs/nav2_benchmark_protocol.md) (`batch_size=1000` is the Nav2 Jazzy C++ stock default, not the 30 Hz YAML example `B=2000`; `time_steps=56`; stock Humble/Jazzy critic weights). When `lidar_obstacle_tracker_cpp` is disabled, **`autotunempc_scan_only` (`18/50 = 36.0%`, `17.2%` CPU) ties stock Nav2 MPPI (`18/50 = 36.0%`, `19.2%` CPU)**. Without explicit obstacle velocity tracks, receding-horizon NMPC over instantaneous LiDAR/costmap cells alone does *not* outperform stock MPPI on crossing obstacles; adding the 2.0%-CPU C++20 tracker unlocks `+52` percentage points (`36.0% -> 88.0%`) at virtually identical total CPU (`19.5%` vs `19.2%`).

3. **Static BARN Winner (`43/50` RPP vs `42/50` AutoTuneMPC) & World 264 Corner Clip:**
   On static cluttered BARN worlds where the global A* path is already collision-free and obstacles do not move, **stock Nav2 RPP wins completion rate (`43/50` vs `42/50`), BARN score (`0.1603` vs `0.1451`), traversal speed (`32.48 s` vs `37.21 s` succeeded mean), and CPU (`11.03%` vs `13.06%`)** with zero model calibration. In addition, AutoTuneMPC recorded **1 static collision on BARN World 264** (hardest `240–299` quintile, at `22.94 s`) where a corner of the rectangular `0.508 m × 0.432 m` Clearpath Jackal footprint clipped a tight obstacle turn under circular (`inscribed_radius_m: 0.216`) corridor hysteresis, whereas RPP and MPPI had `0` static collisions.

4. **4 Collision-Free Occlusion Timeouts in `blind_corner_emergence`:**
   In `blind_corner_emergence`, `autotunempc_cbf_tracker` went `6/10` succeeded with **`0` collisions and `4` timeouts** (and even the Tier-3 LOS-gated GT oracle went `7/10` with `0` collisions and `3` timeouts, whereas `scan_only`, `mppi`, and `rpp` went `0/10` with `10/10` collisions). Late obstacle emergence from behind an occluding wall triggers conservative braking/yielding that prevents contact (`0` collisions) at the cost of occasional deadlock/timeout expiration. The remaining `2` Tier-2 collisions occurred in `head_on_hallway` (`9/10`) and `multi_agent_plaza` (`9/10`).

5. **Non-RT Docker Wall-Clock Outliers (`12.17–17.33 ms`) vs `0` `ACADOS_MINSTEP` & `50 ms` Budget:**
   All trials ran inside unpinned Linux Docker containers sharing the host CFS scheduler with Gazebo Harmonic physics and Nav2 (`no PREEMPT_RT`, `no isolcpus`). While mean / p95 `acados` SQP-RTI solve times remained **`1.45–1.75 ms` / `2.62–3.80 ms`** against the `50.0 ms` (`20 Hz`) control budget with **`0` `ACADOS_MINSTEP` failures across all 400 trials**, OS scheduler preemption produced isolated single-tick wall-clock outliers up to `12.85 ms` (`cbf_tracker`), `13.21 ms` (BARN), and `17.33 ms` (`scan_only`).

6. **`kIsAckermann` Exclusion on the v1.5.0 Crossing-Yield Shaper:**
   In engine `v1.5.0` (`70b0d17`), `shape_crossing_yield_reference_noalloc` is active for differential-drive, skid-steer (`icr_skid_steer`), and holonomic (`omni_mecanum`) platforms that can decelerate to `v = 0` in place while retaining heading control, and is explicitly gated **off** (`!kIsAckermann`) on minimum-turning-radius Ackermann vehicles.

---

## Standalone Reproduction (Zero External Repo Dependencies)

Everything required to compile and run both Jazzy suites is self-contained in this repository:
- `src/lidar_obstacle_tracker_cpp/` — Apache-2.0 C++ 2D LiDAR clustering and IMM obstacle tracker (`/scan_static`). The locked 400-trial tables used the original `v1.5.0` constant-velocity Kalman tracker.
- `vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller/` — Locked `70b0d17` (`v1.5.0`) C++20 `acados` SQP-RTI Nav2 controller for the `0.50 m/s` Clearpath Jackal simulation plant (`LICENSE-EVALUATION.txt`).
- `docs/nav2_benchmark_protocol.md` — Locked upstream Nav2 MPPI and RPP baseline parameter protocol.

### 1. Build the ROS 2 Jazzy + Gazebo Harmonic + BARN + `acados` Image

```bash
docker build -f docker/jazzy-barn.Dockerfile -t autotunempc-nav2-bench:jazzy-barn .
```

### 2. Compile Both C++20 Packages Standalone Inside the Container

```bash
docker run --rm \
  -v "$PWD:/bench" \
  -w /bench \
  autotunempc-nav2-bench:jazzy-barn \
  bash scripts/compile_plugin.sh
```

This copies `vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller` and `src/lidar_obstacle_tracker_cpp` into `ws/jazzy/src/` and builds both packages with `-O3 -Wall -Wextra -Werror` and `-DAUTOTUNEMPC_USE_ACADOS=ON -DAUTOTUNEMPC_BUILD_NAV2_PLUGIN=ON`.

### 3. Run or Verify the 250-Trial Dynamic-Obstacle Suite

```bash
# Single-trial smoke test (e.g., perpendicular_crossing seed 0 with AutoTuneMPC + Tracker):
python3 runners/run_dynamic_jazzy.py \
  --scenario perpendicular_crossing \
  --seed 0 \
  --controller autotunempc_cbf_tracker \
  --out results/smoke_dynamic

# Full resumable 250-trial sweep (5 scenarios x 10 seeds x 5 arms):
python3 runners/run_dynamic_jazzy.py

# Regenerate Markdown report or publication PNGs + 2x2 MP4 from locked release data:
python3 runners/run_dynamic_jazzy.py --report-only --out results/dynamic_jazzy_release
python3 scripts/plot_dynamic_benchmark.py \
  --in-dir results/dynamic_jazzy_release \
  --out-dir results/dynamic_jazzy_release/figures
```

### 4. Run or Verify the 150-Trial 50-World BARN Challenge Sweep

```bash
# Full resumable 150-trial BARN sweep (50 worlds range(0, 300, 6) x 3 controllers):
python3 runners/run_barn_50world.py

# Regenerate results/barn_50world_report.md directly from locked results/barn_50world_trials.csv:
python3 runners/run_barn_50world.py --report-only
```

---

## Repository Layout & Licensing

- **Apache-2.0** ([`LICENSE`](LICENSE)): `src/lidar_obstacle_tracker_cpp/`, `runners/`, `scripts/`, `configs/`, `launch/`, `worlds/`, `maps/`, `nodes/`, `tests/`, `docker/`, `docs/`, and `results/`.
- **Fixed-Plant Evaluation License** ([`vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller/LICENSE-EVALUATION.txt`](vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller/LICENSE-EVALUATION.txt)): `vendor/barn_jackal_v1.5.0/autotunempc_cpp_controller/` (non-commercial evaluation & benchmark reproduction for the `0.50 m/s` Clearpath Jackal simulation plant; bundled `acados` / `HPIPM` / `BLASFEO` notices in `THIRD_PARTY_NOTICES.txt`).
- **Custom-Plant Tuning & Commercial Exports:** Try the interactive workbench at [autotunempc.com/try?plant=clearpath_jackal](https://autotunempc.com/try?plant=clearpath_jackal), inspect public API examples at [github.com/kaiden8/autotunempc-examples](https://github.com/kaiden8/autotunempc-examples), or see single-robot R&D (`$15` Indie Pack, `LICENSE-INDIE-RD.txt`) and commercial fleet (`$499`, `LICENSE-COMMERCIAL.txt`) tiers at [autotunempc.com/#pricing](https://autotunempc.com/#pricing).
