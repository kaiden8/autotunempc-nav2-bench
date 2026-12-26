// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_TYPES_HPP_
#define AUTOTUNEMPC_CORE_TYPES_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "autotunempc_core/plant_config.hpp"

namespace autotunempc {

enum class AckermannTwistMode : std::uint8_t {
  kYawRate = 0,
  kSteeringAngle = 1
};

inline double ackermann_yaw_rate(double speed, double steer) noexcept {
  const double denom = kWheelbase * (1.0 + kUndersteerGradient * speed * speed);
  if (!(denom > 1.0e-9)) {
    return 0.0;
  }
  return speed * std::tan(steer) / denom;
}

inline double ackermann_steer_from_curvature(double kappa, double speed) noexcept {
  return std::atan(kappa * kWheelbase * (1.0 + kUndersteerGradient * speed * speed));
}

inline double ackermann_angular_z(double speed, double steer, AckermannTwistMode mode) noexcept {
  if constexpr (!kIsAckermann) {
    (void)speed;
    (void)mode;
    return steer;
  } else {
    if (mode == AckermannTwistMode::kSteeringAngle) {
      return steer;
    }
    return ackermann_yaw_rate(speed, steer);
  }
}

inline constexpr double kIcrRocEps = 0.05;
inline constexpr double kIcrChiFloor = 0.5;
inline constexpr double kIcrChiFloorSmooth = 1.0e-4;
inline constexpr double kAlphaTerrainMin = 0.6;
inline constexpr double kAlphaTerrainMax = 2.0;

inline double clamp_alpha_terrain(double alpha_terrain) noexcept {
  if (!std::isfinite(alpha_terrain)) {
    return 1.0;
  }
  return std::clamp(alpha_terrain, kAlphaTerrainMin, kAlphaTerrainMax);
}

inline double icr_roc_phi(double v, double w, double transition_radius_m = kRocTransitionRadiusM) noexcept {
  const double r_c = (std::isfinite(transition_radius_m) && transition_radius_m >= 0.1) ? transition_radius_m : 1.5;
  const double v_s = v / r_c;
  const double w_sq = w * w;
  return w_sq / (w_sq + v_s * v_s + kIcrRocEps * kIcrRocEps);
}

inline double icr_smooth_chi_floor(double chi_raw) noexcept {
  const double gap = chi_raw - kIcrChiFloor;
  return 0.5 * (chi_raw + kIcrChiFloor + std::sqrt(gap * gap + kIcrChiFloorSmooth * kIcrChiFloorSmooth));
}

inline double icr_effective_chi(
    double v,
    double w,
    double alpha_terrain = 1.0,
    double track_width_factor = kTrackWidthFactor,
    double roc_delta_chi = kRocDeltaChi,
    double roc_transition_radius_m = kRocTransitionRadiusM) noexcept {
  const double alpha = clamp_alpha_terrain(alpha_terrain);
  const double phi = (std::abs(roc_delta_chi) > 0.0) ? icr_roc_phi(v, w, roc_transition_radius_m) : 0.0;
  return icr_smooth_chi_floor(alpha * (track_width_factor + roc_delta_chi * phi));
}

inline double icr_effective_slip(
    double v,
    double w,
    double slip = kLateralSlip,
    double roc_delta_x_icr = kRocDeltaXIcr,
    double roc_transition_radius_m = kRocTransitionRadiusM) noexcept {
  if (!(std::abs(roc_delta_x_icr) > 0.0)) {
    return slip;
  }
  return slip + roc_delta_x_icr * icr_roc_phi(v, w, roc_transition_radius_m);
}

inline double icr_v_cmd_feedforward(double v_ref, double w_ref) noexcept {
  const double v_eff = v_ref - kYIcrBias * w_ref;
  return v_eff * (1.0 + kTurnDrag * w_ref * w_ref);
}

inline double icr_w_cmd_feedforward(double v_ref, double w_ref, double alpha_terrain = 1.0) noexcept {
  const double alpha = clamp_alpha_terrain(alpha_terrain);
  if constexpr (kIsIcrLagged) {
    const double v_eff = v_ref - kYIcrBias * w_ref;
    return w_ref * icr_effective_chi(v_eff, w_ref, alpha);
  } else {
    const double v_cmd = icr_v_cmd_feedforward(v_ref, w_ref);
    const double chi_base = icr_smooth_chi_floor(alpha * kTrackWidthFactor);
    if (!(std::abs(kRocDeltaChi) > 0.0)) {
      return w_ref * chi_base;
    }
    // 3 fixed-point steps solve u_w / chi(v_cmd, u_w / chi_base, alpha) = w_ref with zero heap allocation.
    double u_w = w_ref * icr_effective_chi(v_cmd, w_ref, alpha);
    for (int iter = 0; iter < 3; ++iter) {
      const double phi = icr_roc_phi(v_cmd, u_w / chi_base, kRocTransitionRadiusM);
      const double chi_eff = icr_smooth_chi_floor(alpha * (kTrackWidthFactor + kRocDeltaChi * phi));
      u_w = w_ref * chi_eff;
    }
    return u_w;
  }
}

inline double icr_w_cmd_feedforward(double w_ref) noexcept {
  return icr_w_cmd_feedforward(0.0, w_ref, 1.0);
}

inline double evolve_first_order_lag(double current_val, double cmd_val, double tau_s, double dt_s) noexcept {
  if (!(tau_s > 1.0e-6)) {
    return cmd_val;
  }
  if (!(dt_s > 0.0)) {
    return current_val;
  }
  const double alpha = std::exp(-dt_s / tau_s);
  return alpha * current_val + (1.0 - alpha) * cmd_val;
}

using StateVec = std::array<double, kNx>;
using InputVec = std::array<double, kNu>;
using ControlVec = InputVec;
using DistVec = std::array<double, kNdSlot>;

inline void clamp_eval_input_bounds(InputVec& lo, InputVec& hi) noexcept {
  if constexpr (!kEvaluationDemoLock) {
    (void)lo;
    (void)hi;
    return;
  } else {
    if constexpr (kIsAccelInputDiffDrive && kNu >= 2) {
      if (lo[0] < -kEvalDemoMaxAccelLinMps2) lo[0] = -kEvalDemoMaxAccelLinMps2;
      if (hi[0] > kEvalDemoMaxAccelLinMps2) hi[0] = kEvalDemoMaxAccelLinMps2;
      if (lo[1] < -kEvalDemoMaxAccelAngRadps2) lo[1] = -kEvalDemoMaxAccelAngRadps2;
      if (hi[1] > kEvalDemoMaxAccelAngRadps2) hi[1] = kEvalDemoMaxAccelAngRadps2;
    } else if constexpr (kIsUnicycleLike && kNu >= 2) {
      if (lo[0] < -kEvalDemoMaxVelMps) lo[0] = -kEvalDemoMaxVelMps;
      if (hi[0] > kEvalDemoMaxVelMps) hi[0] = kEvalDemoMaxVelMps;
      if (lo[1] < -kEvalDemoMaxOmegaRadps) lo[1] = -kEvalDemoMaxOmegaRadps;
      if (hi[1] > kEvalDemoMaxOmegaRadps) hi[1] = kEvalDemoMaxOmegaRadps;
    } else if constexpr (kNu >= 1) {
      if (lo[0] < -kEvalDemoMaxVelMps) lo[0] = -kEvalDemoMaxVelMps;
      if (hi[0] > kEvalDemoMaxVelMps) hi[0] = kEvalDemoMaxVelMps;
    }
    for (std::size_t i = 0; i < kNu; ++i) {
      if (lo[i] > hi[i]) lo[i] = hi[i];
    }
  }
}

inline void clamp_eval_state_bounds(StateVec& lo, StateVec& hi) noexcept {
  if constexpr (!kEvaluationDemoLock) {
    (void)lo;
    (void)hi;
    return;
  } else {
    if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
      if (lo[3] < -kEvalDemoMaxVelMps) lo[3] = -kEvalDemoMaxVelMps;
      if (hi[3] > kEvalDemoMaxVelMps) hi[3] = kEvalDemoMaxVelMps;
      if (lo[4] < -kEvalDemoMaxOmegaRadps) lo[4] = -kEvalDemoMaxOmegaRadps;
      if (hi[4] > kEvalDemoMaxOmegaRadps) hi[4] = kEvalDemoMaxOmegaRadps;
    } else if constexpr (kIsAckermannLagged && kNx >= 4) {
      if (lo[3] < -kEvalDemoMaxVelMps) lo[3] = -kEvalDemoMaxVelMps;
      if (hi[3] > kEvalDemoMaxVelMps) hi[3] = kEvalDemoMaxVelMps;
    }
    for (std::size_t i = 0; i < kNx; ++i) {
      if (lo[i] > hi[i]) lo[i] = hi[i];
    }
  }
}
using HorizonStates = std::array<StateVec, kHorizon + 1>;
using HorizonInputs = std::array<InputVec, kHorizon>;
// Column-major per-stage halfspace storage matching ROS /mpc/corridors layout:
// A: (kNSafe * kSafeDim) x (kHorizon + 1), b: kNSafe x (kHorizon + 1)
using CorridorA = std::array<double, kNSafe * kSafeDim * (kHorizon + 1)>;
using CorridorB = std::array<double, kNSafe * (kHorizon + 1)>;

enum class HealthState : std::uint8_t {
  OK = 0,
  SHIFTED_FALLBACK = 1,
  ODOM_TIMEOUT = 2,
  BLOCKED = 3,
  ESTOP = 4
};

inline constexpr const char* health_state_name(HealthState state) noexcept {
  switch (state) {
    case HealthState::OK:
      return "OK";
    case HealthState::SHIFTED_FALLBACK:
      return "SHIFTED_FALLBACK";
    case HealthState::ODOM_TIMEOUT:
      return "ODOM_TIMEOUT";
    case HealthState::BLOCKED:
      return "BLOCKED";
    case HealthState::ESTOP:
      return "ESTOP";
  }
  return "ESTOP";
}

inline constexpr std::size_t kMaxFrameIdLen = 64;

inline void copy_frame_id(
    const char* src,
    std::array<char, kMaxFrameIdLen>& dst,
    std::size_t& out_len) noexcept {
  dst.fill('\0');
  out_len = 0;
  if (src == nullptr) {
    return;
  }
  while (out_len + 1U < kMaxFrameIdLen && src[out_len] != '\0') {
    dst[out_len] = src[out_len];
    ++out_len;
  }
  dst[out_len] = '\0';
}

struct HealthSnapshot {
  HealthState state{HealthState::ODOM_TIMEOUT};
  double solve_ms{0.0};
  double feedback_ms{0.0};
  double seeder_us{0.0};
  double zoro_prop_us{0.0};
  double obs_beta_early_0{0.0};
  double obs_beta_early_1{0.0};
  double obs_slack_peak{0.0};
  double solve_ms_p95{0.0};
  double wcet_ms{0.0};
  double budget_ms{kDt * 1000.0};
  std::uint64_t fallback_count{0};
  std::uint32_t consecutive_fallbacks{0};
  int solver_status{0};
  bool fallback_used{false};
  double odom_age_ms{-1.0};
  double stamp_age_ms{0.0};
  bool goal_latched{false};
  bool cbf_intervened{false};
  bool cbf_feasible{true};
  double cbf_slack{0.0};
  double conformal_pad_m{0.0};
  double alpha_terrain{1.0};
  bool terrain_adaptation_active{false};
  double kkt_res_stat{0.0};
  double kkt_res_eq{0.0};
  double kkt_res_ineq{0.0};
  double kkt_res_comp{0.0};
  double kkt_max_inf_norm{0.0};
  const char* base_frame{"base_link"};
  const char* backend{"acados_sqp_rti"};
  std::uint64_t tick{0};
  const char* reason{"waiting_for_odom"};
};

struct ControllerParams {
  double control_rate_hz{0.0};
  double odom_timeout_s{kDefaultOdomTimeoutS};
  int odom_recovery_samples{kDefaultOdomRecoverySamples};
  double odom_recovery_ratio{0.85};
  double max_twist_jump{8.0};
  int spike_limit{3};
  double max_pose_jump_m{1.5};
  double max_speed_mps{3.0};
  int frozen_stamp_limit{kDefaultFrozenStampLimit};
  int max_fallback_steps{kDefaultMaxFallbackSteps};
  double solve_overrun_s{0.0};
  int actuator_delay_steps{kDefaultActuatorDelaySteps};
  bool enable_observer{kDefaultObserverEnabled};
  bool enable_body_velocity_eso{kDefaultBodyVelocityEso};
  double observer_gain{kDefaultObserverGain};
  double observer_lpf_alpha{kDefaultObserverLpfAlpha};
  bool has_d_hat_max{kDefaultHasDhatMax};
  double d_hat_max{kDefaultDhatMax};
  StateVec observer_clip{kObserverClip};
  double transport_delay_s{0.0};
  bool enable_stamp_latency_comp{false};
  bool enable_goal_latch{true};
  double goal_pos_tol{kDefaultGoalPosTol};
  double goal_yaw_tol{kDefaultGoalYawTol};
  double goal_reengage_factor{kDefaultGoalReengageFactor};
  bool ignore_goal_yaw{kDefaultIgnoreGoalYaw};
  double robot_radius_m{kDefaultRobotRadiusM};
  double inscribed_radius_m{0.0};
  double hull_half_len_m{0.0};
  double hull_half_wid_m{0.0};
  bool enable_cbf_safety_filter{kDefaultCbfSafetyFilter};
  double cbf_gamma{1.8};
  double cbf_lookahead_m{kDefaultCbfLookaheadM};
  std::array<double, 2> cbf_weights{kDefaultCbfWeights};
  double cbf_slack_weight{1.0e4};
  double cbf_brake_priority_weight{20.0};
  double cbf_extra_margin_m{kDefaultCbfExtraMarginM};
  bool enable_braking_margin{false};
  double max_brake_decel_mps2{2.5};
  double braking_delay_s{0.08};
  bool enable_rollover_cap{false};
  double max_lateral_accel_mps2{3.0};
  bool enable_scrub_envelope{kDefaultScrubEnvelope};
  double max_spot_turn_radps{kDefaultMaxSpotTurnRadps};
  double scrub_speed_gain{kDefaultScrubSpeedGain};
  double deadband_noise_floor{0.015};
  bool enable_conformal_tube{false};
  double aci_alpha{0.10};
  double aci_gamma{0.05};
  double aci_alpha_min{0.005};
  double aci_alpha_max{0.50};
  double aci_max_pad_m{kDefaultAciMaxPadM};
  double aci_scale{1.0};
  double obstacle_q_soften{kDefaultObstacleQSoften};
  double curvature_rd_boost{kDefaultCurvatureRdBoost};
  bool enable_online_terrain_adaptation{false};
  bool enable_kkt_check{true};
  double kkt_eq_tol{kDefaultKktEqTol};
  double kkt_ineq_tol{kDefaultKktIneqTol};
  double kkt_stat_tol{kDefaultKktStatTol};
  double kkt_comp_tol{kDefaultKktCompTol};
  double terrain_omega_min{0.15};
  double terrain_bump_thresh_mps2{2.5};
  double terrain_forgetting_factor{0.985};
  double terrain_max_step_rate{0.08};
  double terrain_p_min{0.01};
  double terrain_p_max{2.0};
  AckermannTwistMode ackermann_twist_mode{AckermannTwistMode::kYawRate};
  InputVec u_min{kUMin};
  InputVec u_max{kUMax};
  std::array<char, kMaxFrameIdLen> base_frame_buf_{'b', 'a', 's', 'e', '_', 'l', 'i', 'n', 'k', '\0'};
  std::size_t base_frame_len_{9};

  void set_base_frame(const char* frame_id) noexcept {
    copy_frame_id(frame_id, base_frame_buf_, base_frame_len_);
    if (base_frame_len_ == 0U) {
      copy_frame_id("base_link", base_frame_buf_, base_frame_len_);
    }
  }
  const char* base_frame() const noexcept { return base_frame_buf_.data(); }
};

struct SolveResult {
  bool success{false};
  int status{0};
  double solve_time_ms{0.0};
  double feedback_ms{0.0};
  double seeder_us{0.0};
  double residual_eval_us{0.0};
  double zoro_prop_us{0.0};
  double obs_beta_early_0{0.0};
  double obs_beta_early_1{0.0};
  double obs_slack_peak{0.0};
  double residual_gate{0.0};
  double kkt_res_stat{0.0};
  double kkt_res_eq{0.0};
  double kkt_res_ineq{0.0};
  double kkt_res_comp{0.0};
  double kkt_max_inf_norm{0.0};
  bool kkt_checked{false};
  bool kkt_ok{true};
  InputVec u0{};
  HorizonInputs control_horizon{};
  HorizonStates state_prediction{};
  bool has_prediction{false};
  const char* backend{"c99_fallback"};
};

inline constexpr std::uint32_t kFaultOdomStale = 1u << 0;
inline constexpr std::uint32_t kFaultKktExceeded = 1u << 1;
inline constexpr std::uint32_t kFaultSolveOverrun = 1u << 2;
inline constexpr std::uint32_t kFaultEstopLatched = 1u << 3;
inline constexpr std::uint32_t kFaultTiltExceeded = 1u << 4;

struct SafetyHeartbeat {
  std::uint32_t heartbeat_seq{0};
  bool safe_to_actuate{false};
  std::uint32_t fault_mask{0};
};

struct StepOutput {
  InputVec command{};
  HorizonStates prediction{};
  bool has_prediction{false};
  StateVec d_hat{};
  HealthSnapshot health{};
  SafetyHeartbeat safety{};
};

// Zero-allocation JSON serialization into caller-owned buffer.
std::size_t format_health_json(const HealthSnapshot& snap, char* out, std::size_t cap) noexcept;

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_TYPES_HPP_
