# autotunempc_cpp_controller (Zero-Python C++20 ROS 2 Lifecycle)

Non-SIL engineering note: braking margin, slope derating, rollover/scrub caps, the command ring, deadband, and the SafetyHeartbeat are controller-side helpers. They are not a safety instrumented function and they do not replace an external hardware e-stop, tilt cutoff, or certified brake controller.

Self-contained `ament_cmake` C++20 MPC package with **zero Python runtime dependencies**.

## Architecture

- **`autotunempc_core` (STATIC C++20 library, zero ROS 2 dependencies):**
  - Wraps the generated `acados` SQP-RTI C solver (`c_generated_code/acados_solver_exported_mpc.c`) with compile-time fixed-size `std::array` buffers and **zero heap allocations inside `ControllerEngine::step()`** (verified by `test_sil_wcet_noalloc`).
  - Automatic fallback to the bundled CasADi C99 solver (`-DAUTOTUNEMPC_USE_ACADOS=OFF`) when `acados` is not installed.
  - Full runtime safeguard parity: `ShiftedHorizonFallback`, `OdomWatchdog` (NaN/Inf, degenerate quaternion `norm_sq < 1e-6`, pose-teleport + relocalization recovery, frozen `header.stamp`, `odom_recovery_samples` anti-chatter hysteresis), elapsed-`dt` gated `OffsetFreePredictor` + `DelayCompensator`, slew-limited `BLOCKED` stop, and `goal_latch`.
- **`autotunempc_cpp_node` (`rclcpp_lifecycle::LifecycleNode`):**
  - Clean `on_configure` / `on_activate` / `on_deactivate` / `on_cleanup` / `on_shutdown` lifecycle transitions (immediate safe stop twist on deactivate/shutdown).
  - Pre-allocated ROS 2 message buffers in `on_configure()`, `BEST_EFFORT` `SensorDataQoS` on `/odom`, planar `tf2_ros` transform hygiene on `/goal_pose` with missing-TF rejection, `/mpc/health` JSON heartbeat, and `/diagnostics`.
- **`autotunempc_nav2_plugin` (`nav2_core::Controller`, optional when exported with `nav2_plugin=true`):**
  - Thin `pluginlib` adapter (`autotunempc::MpcNav2Controller`) over `autotunempc_core::ControllerEngine` — zero duplicated control or watchdog math.
  - Transforms incoming `setPlan()` poses into `costmap_ros_->getGlobalFrameID()` via `tf_`, stride-downsamples plans >512 poses while preserving the final goal, locks `costmap->getMutex()` during 64-sector angular lethal-cell extraction, and supports `setSpeedLimit()` (absolute & percentage).
  - Drop-in `config/nav2_params.yaml` snippet included. Pass `-DAUTOTUNEMPC_BUILD_NAV2_PLUGIN=OFF` to skip Nav2 plugin compilation when `nav2_core` is absent.

## Command Units & Ackermann `Twist` Convention

- **Differential-drive / skid-steer (`unicycle_kinematics`, `unicycle_accel`, `icr_skid_steer`):** `Twist.linear.x` is forward speed $v$ (`m/s`), `Twist.angular.z` is body yaw rate $\omega$ (`rad/s`). For `unicycle_accel`, the OCP optimizes acceleration $u = [a_v, a_\omega]^\top$ with jerk damping (`Rd`, `du_max`) and emits the C¹-smooth integrated stage-1 velocity $[v, \omega]$.
- **Ackermann (`ackermann`):** Internal MPC control input is $u = [v, \delta]^\top$ (forward speed in `m/s`, front-wheel steering angle in `rad`).
  - By default (`ackermann_twist_mode: "yaw_rate"`), `Twist.angular.z` publishes **true body yaw rate** $\dot{\psi} = v \tan(\delta) / (L (1 + K_{\text{us}} v^2))$ in `rad/s` (matching standard ROS 2 `cmd_vel` and Nav2 `controller_server` conventions).
  - Set `ackermann_twist_mode: "steering_angle"` in `config/mpc_params.yaml` (or `nav2_params.yaml`) only if your downstream hardware bridge expects raw front-wheel steering angle $\delta$ (`rad`) in `Twist.angular.z`.

## Third-Party Runtime Licenses

See `THIRD_PARTY_NOTICES.txt` (and `THIRD_PARTY_LICENSES.txt`) alongside `LICENSE-COMMERCIAL.txt`, `LICENSE-INDIE-RD.txt`, or `LICENSE-EVALUATION.txt`. Generated C99 solver code (`c_generated_code/*.c`) has **zero** CasADi runtime dependency. Default `scripts/build_acados_arm64.sh` builds `acados` with `ACADOS_WITH_QPOASES=OFF` (`PARTIAL_CONDENSING_HPIPM`) and `ACADOS_WITH_OPENMP=OFF`, keeping bundled runtime shared libraries (`libacados.so`, `libhpipm.so`, `libblasfeo.so`) 100% permissive BSD-2-Clause.

## Prerequisites (Ubuntu 22.04 Humble / Ubuntu 24.04 Jazzy)

```bash
# Ubuntu 22.04: ROS_DISTRO=humble    Ubuntu 24.04: ROS_DISTRO=jazzy
export ROS_DISTRO="${ROS_DISTRO:-humble}"
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
  build-essential cmake git ca-certificates \
  python3-colcon-common-extensions python3-rosdep python3-vcstool \
  ros-${ROS_DISTRO}-rclcpp ros-${ROS_DISTRO}-rclcpp-lifecycle \
  ros-${ROS_DISTRO}-lifecycle-msgs ros-${ROS_DISTRO}-geometry-msgs \
  ros-${ROS_DISTRO}-nav-msgs ros-${ROS_DISTRO}-sensor-msgs \
  ros-${ROS_DISTRO}-std-msgs ros-${ROS_DISTRO}-diagnostic-msgs \
  ros-${ROS_DISTRO}-tf2 ros-${ROS_DISTRO}-tf2-ros \
  ros-${ROS_DISTRO}-ament-cmake-gtest
# Nav2 plugin (optional; skip with -DAUTOTUNEMPC_BUILD_NAV2_PLUGIN=OFF):
sudo apt-get install -y --no-install-recommends \
  ros-${ROS_DISTRO}-nav2-core ros-${ROS_DISTRO}-nav2-costmap-2d \
  ros-${ROS_DISTRO}-pluginlib ros-${ROS_DISTRO}-tf2-geometry-msgs
sudo rosdep init || true
rosdep update
rosdep install --from-paths . --ignore-src -r -y --rosdistro "${ROS_DISTRO}"
```

## Build acados v0.5.5 (x86_64 or ARM64)

`scripts/build_acados_arm64.sh` auto-detects `uname -m` when `BLASFEO_TARGET` is unset (`x86_64|amd64` → `X64_INTEL_HASWELL`, with `BLASFEO_TARGET=GENERIC` as the portable fallback; `aarch64|arm64` → `ARMV8A_ARM_CORTEX_A57`). It installs to `/opt/acados` when that prefix is writable, otherwise `${HOME}/.local/acados`, and prints `export ACADOS_SOURCE_DIR=...`.

```bash
bash scripts/build_acados_arm64.sh
# then export the printed ACADOS_SOURCE_DIR
```

Manual clone (same flags the helper uses):

```bash
git clone --depth 1 --branch v0.5.5 --recurse-submodules --shallow-submodules \
  https://github.com/acados/acados.git /tmp/acados-src
# x86_64:
cmake -S /tmp/acados-src -B /tmp/acados-src/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="${HOME}/.local/acados" \
  -DBLASFEO_TARGET=X64_INTEL_HASWELL -DHPIPM_TARGET=GENERIC \
  -DACADOS_WITH_QPOASES=OFF -DACADOS_WITH_OPENMP=OFF
# ARM64 (Jetson Orin / Raspberry Pi 5):
#   -DBLASFEO_TARGET=ARMV8A_ARM_CORTEX_A57
# Portable fallback on either architecture:
#   -DBLASFEO_TARGET=GENERIC
cmake --build /tmp/acados-src/build --parallel
cmake --install /tmp/acados-src/build
export ACADOS_SOURCE_DIR="${HOME}/.local/acados"
```

Do **not** copy `c_generated_code` from a Python `target='acados_python'` export into this C++20 package. Those Python-generated sources are ABI-incompatible with the C++ solver adapter. This zip already contains the matching `c_generated_code/acados_solver_exported_mpc.c` when the hosted build had acados available; otherwise CMake builds the bundled C99 fallback.

## Build & Run (x86_64 or ARM64)

```bash
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
# optional; omit or pass -DAUTOTUNEMPC_USE_ACADOS=OFF for C99 fallback
# export ACADOS_SOURCE_DIR=/opt/acados          # or ${HOME}/.local/acados
colcon build --packages-select autotunempc_cpp_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DAUTOTUNEMPC_USE_ACADOS=AUTO -DAUTOTUNEMPC_BUNDLE_ACADOS_LIBS=ON
source install/setup.bash

# Run bundled GoogleTest suite (includes 0-alloc operator new check and 50-tick WCET)
colcon test --packages-select autotunempc_cpp_controller --event-handlers console_direct+
colcon test-result --all --verbose

# Launch lifecycle node (auto-configures & activates)
ros2 launch autotunempc_cpp_controller mpc_lifecycle.launch.py
```

## ARM64 Edge Deployment (Jetson Orin / Raspberry Pi 5)

`CMakeLists.txt` detects `CMAKE_SYSTEM_PROCESSOR` (`x86_64` and `aarch64`/`arm64`) with portable `-O3` flags and zero x86-only intrinsics. Build `acados` on ARM64 with the matching `BLASFEO_TARGET` (`ARMV8A_ARM_CORTEX_A57` for Jetson Orin / Cortex-A57+, or `GENERIC` for portable ARM64 / Raspberry Pi 5):

```bash
BLASFEO_TARGET=ARMV8A_ARM_CORTEX_A57 bash scripts/build_acados_arm64.sh
# or: BLASFEO_TARGET=GENERIC bash scripts/build_acados_arm64.sh

# Or build via bundled ARM64 Dockerfile:
docker build --platform=linux/arm64 -f docker/Dockerfile.arm64 -t autotunempc-cpp:arm64 .
docker build --platform=linux/arm64 --build-arg BLASFEO_TARGET=GENERIC -f docker/Dockerfile.arm64 -t autotunempc-cpp:arm64 .
```

See `METHODS_AND_TUNING.md` for discrete dynamics equations, tuned `Q`/`R`/`Rd`/`Qf` matrices (bit-for-bit parity with `config/mpc_params.yaml`), constraints, and safety state machine details.
