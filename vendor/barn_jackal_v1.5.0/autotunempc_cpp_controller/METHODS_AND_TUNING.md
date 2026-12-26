# Methods, Dynamics & MPC Tuning Specification

Auto-generated audit and reproducibility specification bundled with this ROS 2 controller package.

## 1. System & Solver Provenance

| Field | Value |
| :--- | :--- |
| Plant Class | `IcrSkidSteerModel` (`icr_skid_steer`) |
| State / Input / Disturbance Dimensions | `nx = 3`, `nu = 2`, `nd = 2` |
| Sample Period (`dt`) | `0.05 s` (`20.0 Hz` nominal) |
| Prediction Horizon (`N`) | `30` steps (`1.50 s` lookahead) |
| Discretization | 4th-order Runge-Kutta (RK4, dt = 0.05 s) 4WD ICR skid-steer |
| Default Solver Backend | `acados` SQP-RTI (C++20) with CasADi C99 fallback |
| Safe-Corridor Halfspaces | `enabled` (corridor half-width `1.800 m`) |
| Actuator Delay Compensation | `0` step(s) (`0.0 ms`) |
| Offset-Free Disturbance Observer | `disabled` (gain `0.25`, LPF cutoff `1.0 Hz`) |
| Engine Commit | `70b0d17f975666e3e06c91a895cb0434743889b6` |

## 2. Discrete Dynamics Equations

State $x = [p_x, p_y, \theta]^\top$, control $u = [v_{\text{cmd}}, \omega_{\text{cmd}}]^\top$, lateral ICR offset $-x_{\text{ICR}} = 0.16\,\text{m}$, effective track-width multiplier $\chi = 1$, turning drag $k_{\text{drag}} = 0$, lateral ICR bias $y_{\text{bias}} = 0\,\text{m}$, runtime terrain multiplier $\alpha_{\text{terrain}} \in [0.6, 2.0]$:

$$\dot{p}_x = (v_{\text{eff}} + y_{\text{bias}}\omega_{\text{eff}}) \cos(\theta) - (y_{\text{ICR}} \omega_{\text{eff}}) \sin(\theta) + d_x$$
$$\dot{p}_y = (v_{\text{eff}} + y_{\text{bias}}\omega_{\text{eff}}) \sin(\theta) + (y_{\text{ICR}} \omega_{\text{eff}}) \cos(\theta) + d_y, \quad \dot{\theta} = \omega_{\text{eff}}$$

Discretized via explicit 4-stage RK4 with $\Delta t = 0.05\,\text{s}$: $x_{k+1} = f_{\text{RK4}}(x_k, u_k, d_k) + \hat{b}_k$.

### Physical Parameters

| Parameter | Value |
| :--- | :--- |
| `dt` | `0.05` |
| `slip` | `0.16` |
| `speed_floor_smoothing` | `0.001` |

## 3. System Identification (SysID)

Nominal plant parameters were used for this export (no drive-log SysID payload attached). To populate fitted parameters, estimated actuator delay, and 1/15-step holdout RMSE automatically, run `POST /v1/sysid/fit` and pass the result in `sysid_report` when exporting.

## 4. Optimal Control Formulation & Tuned Weight Matrices

At each tick $k$, the receding-horizon NLP minimizes:

$$J = \sum_{i=0}^{N-1} \left( \|x_i - x_i^{\text{ref}}\|_Q^2 + \|u_i - u_i^{\text{ref}}\|_R^2 + \|\Delta u_i\|_{R_d}^2 \right) + \|x_N - x_N^{\text{ref}}\|_{Q_f}^2 + \rho_1 \|s\|_1 + \rho_2 \|s\|_2^2$$

subject to $x_{i+1} = f_{\text{disc}}(x_i, u_i, d_i) + \hat{b}_k$, box bounds, slew constraints $\Delta u_i = u_i - u_{i-1}$, and active convex safe-corridor halfspaces $A_i p_i \le b_i + s_i$.

### Stage State Weight `Q`
```python
Q = [
  [14.0, 0.0, 0.0],
  [0.0, 14.0, 0.0],
  [0.0, 0.0, 3.5]
]
```

### Control Effort Weight `R`
```python
R = [
  [0.08, 0.0],
  [0.0, 0.15]
]
```

### Control Slew Weight `Rd` (`R_du`)
```python
Rd = [
  [0.1, 0.0],
  [0.0, 0.2]
]
```

### Terminal State Weight `Qf`
```python
Qf = [
  [45.0, 0.0, 0.0],
  [0.0, 45.0, 0.0],
  [0.0, 0.0, 14.0]
]
```

## 5. State, Input & Slew Constraints

| Vector | Lower Bound | Upper Bound |
| :--- | :--- | :--- |
| State `x` (`nx=3`) | `[-30.0, -30.0, -6.2831853]` | `[30.0, 30.0, 6.2831853]` |
| Input `u` (`nu=2`) | `[-0.35, -1.9]` | `[0.5, 1.9]` |
| Slew `du` (`nu=2`) | `[-0.35, -0.55]` | `[0.35, 0.55]` |

### Export bound widening / OCP box drop

This export drops caller-supplied world (x, y) and wrapping-heading indices from the OCP stage box (and widens the stored envelope to ±1e6) so far-from-origin odometry stays feasible. /v1/solve still enforces the original request bounds.

| State index | Caller min | Caller max | Export min | Export max |
| :--- | :--- | :--- | :--- | :--- |
| `0` | `-30.0` | `30.0` | `-1000000.0` | `1000000.0` |
| `1` | `-30.0` | `30.0` | `-1000000.0` | `1000000.0` |
| `2` | `-6.2831853` | `6.2831853` | `-1000000.0` | `1000000.0` |

## 6. Runtime Safety Architecture

- **Multi-tier shifted-horizon fallback (`ShiftedHorizonFallback`):** Caches the last valid control sequence `u[0..N-1]`. On solver overrun, non-convergence, or non-finite state/output, steps through the shifted valid tail `u[1], u[2], ...` while smoothly ramping velocity toward the safe stop (`0` or hover thrust) within `[du_min, du_max]` for up to `max_fallback_steps = 2` ticks (`SHIFTED_FALLBACK`), then transitions to controlled safe stop (`ESTOP`).
- **Odometry watchdog with hysteresis (`OdomWatchdog`):** Rejects NaN/Inf and sudden twist spikes, latches `ODOM_TIMEOUT` past `odom_timeout_s` (`0.15 s` default) while smoothly ramping velocity to zero, and requires `odom_recovery_samples` (`3`) consecutive fresh packets before re-engaging.
- **Safety heartbeat (`/mpc/health`):** Publishes compact JSON (`std_msgs/msg/String`) every control tick with `state` (`OK` | `SHIFTED_FALLBACK` | `ODOM_TIMEOUT` | `BLOCKED` | `ESTOP`), `solve_ms`, `solve_ms_p95`, `wcet_ms`, `budget_ms`, `fallback_count`, `consecutive_fallbacks`, and `odom_age_ms` (plus `diagnostic_msgs/DiagnosticArray` on `/diagnostics` when `diagnostic_msgs` is installed).

## 7. Measured Solve-Time & SIL/WCET Verification

This C++20 package solves with the bundled SQP-RTI C sources when `ACADOS_SOURCE_DIR`, `/opt/acados`, or `${HOME}/.local/acados` is present, otherwise the CasADi C99 fallback. Hosted Python timings do not apply to this binary. On-target solve time is published on `/mpc/health` (`solve_ms`, `solve_ms_p95`, `wcet_ms`).

Build and run the bundled GoogleTest / SIL / WCET verification suite:

```bash
source /opt/ros/${ROS_DISTRO:-humble}/setup.bash
colcon build --packages-select autotunempc_cpp_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DAUTOTUNEMPC_USE_ACADOS=AUTO -DAUTOTUNEMPC_BUNDLE_ACADOS_LIBS=ON
source install/setup.bash
colcon test --packages-select autotunempc_cpp_controller --event-handlers console_direct+
colcon test-result --all --verbose
```

Note: Offline-tuned controller export. Validate physical limits, emergency stops, and field behavior on hardware before autonomous deployment.
