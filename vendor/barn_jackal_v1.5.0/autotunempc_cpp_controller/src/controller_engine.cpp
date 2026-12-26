// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include "autotunempc_core/controller_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace autotunempc {

bool ControllerEngine::configure(const ControllerParams& params) noexcept {
  params_ = params;
  if (!std::isfinite(params_.goal_pos_tol) || params_.goal_pos_tol <= 0.0) {
    params_.goal_pos_tol = kDefaultGoalPosTol;
  }
  if (!std::isfinite(params_.goal_yaw_tol) || params_.goal_yaw_tol <= 0.0) {
    params_.goal_yaw_tol = kDefaultGoalYawTol;
  }
  if (!std::isfinite(params_.goal_reengage_factor) || params_.goal_reengage_factor < 1.0) {
    params_.goal_reengage_factor = kDefaultGoalReengageFactor;
  }
  if (!std::isfinite(params_.robot_radius_m) || params_.robot_radius_m < 0.0) {
    params_.robot_radius_m = kDefaultRobotRadiusM;
  }
  if (!std::isfinite(params_.inscribed_radius_m) || params_.inscribed_radius_m < 0.0) {
    params_.inscribed_radius_m = 0.0;
  }
  if (!std::isfinite(params_.hull_half_len_m) || params_.hull_half_len_m < 0.0) {
    params_.hull_half_len_m = 0.0;
  }
  if (!std::isfinite(params_.hull_half_wid_m) || params_.hull_half_wid_m < 0.0) {
    params_.hull_half_wid_m = 0.0;
  }
  if (!std::isfinite(params_.cbf_extra_margin_m) || params_.cbf_extra_margin_m < 0.0) {
    params_.cbf_extra_margin_m = kDefaultCbfExtraMarginM;
  }
  if (!std::isfinite(params_.deadband_noise_floor) || params_.deadband_noise_floor < 0.0) {
    params_.deadband_noise_floor = 0.015;
  }
  if (!std::isfinite(params_.cbf_gamma) || params_.cbf_gamma <= 0.0) {
    params_.cbf_gamma = 1.8;
  }
  if (!std::isfinite(params_.cbf_lookahead_m) || params_.cbf_lookahead_m < 0.02) {
    params_.cbf_lookahead_m = kDefaultCbfLookaheadM;
  }
  if (!std::isfinite(params_.cbf_slack_weight) || params_.cbf_slack_weight < 1.0) {
    params_.cbf_slack_weight = 1.0e4;
  }
  if (!std::isfinite(params_.cbf_brake_priority_weight) || params_.cbf_brake_priority_weight < 0.0) {
    params_.cbf_brake_priority_weight = 20.0;
  }
  if (!std::isfinite(params_.obstacle_q_soften)) {
    params_.obstacle_q_soften = kDefaultObstacleQSoften;
  }
  if (!std::isfinite(params_.curvature_rd_boost)) {
    params_.curvature_rd_boost = kDefaultCurvatureRdBoost;
  }
  if (!std::isfinite(params_.solve_overrun_s) || params_.solve_overrun_s < 0.0) {
    params_.solve_overrun_s = 0.0;
  }
  if (!std::isfinite(params_.transport_delay_s) || params_.transport_delay_s < 0.0) {
    params_.transport_delay_s = 0.0;
  }
  if (!std::isfinite(params_.aci_alpha) || params_.aci_alpha <= 0.0 || params_.aci_alpha >= 1.0) {
    params_.aci_alpha = 0.10;
  }
  if (!std::isfinite(params_.aci_gamma) || params_.aci_gamma < 0.0) {
    params_.aci_gamma = 0.05;
  }
  if (!std::isfinite(params_.aci_alpha_min) || params_.aci_alpha_min <= 0.0) {
    params_.aci_alpha_min = 0.02;
  }
  if (!std::isfinite(params_.aci_alpha_max) || params_.aci_alpha_max < params_.aci_alpha_min) {
    params_.aci_alpha_max = std::max(0.25, params_.aci_alpha_min);
  }
  if (!std::isfinite(params_.aci_max_pad_m) || params_.aci_max_pad_m < 0.02) {
    params_.aci_max_pad_m = kDefaultAciMaxPadM;
  }
  if (!std::isfinite(params_.aci_scale) || params_.aci_scale <= 0.0) {
    params_.aci_scale = 1.0;
  }
  for (std::size_t i = 0; i < kNu; ++i) {
    if (!std::isfinite(params_.u_min[i]) || !std::isfinite(params_.u_max[i]) ||
        params_.u_min[i] > params_.u_max[i]) {
      params_.u_min[i] = kUMin[i];
      params_.u_max[i] = kUMax[i];
    }
  }
  clamp_eval_input_bounds(params_.u_min, params_.u_max);
  live_x_min_ = kXMin;
  live_x_max_ = kXMax;
  clamp_eval_state_bounds(live_x_min_, live_x_max_);
  period_s_ = (!std::isfinite(params_.control_rate_hz) || params_.control_rate_hz < 5.0)
                  ? kDt
                  : (1.0 / std::min(50.0, params_.control_rate_hz));
  solver_.set_retry_budget_ms(std::min(12.0, 0.25 * period_s_ * 1000.0));
  x_ = kX0;
  x_ref_ = kXRef;
  u_prev_ = kUPrev;
  for (std::size_t i = 0; i < kNu; ++i) {
    if (!std::isfinite(u_prev_[i])) {
      u_prev_[i] = safe_stop_command()[i];
    }
    u_prev_[i] = std::clamp(u_prev_[i], params_.u_min[i], params_.u_max[i]);
  }
  u_plan_.fill(u_prev_);
  plan_ok_ = true;
  goal_latched_ = false;
  plan_count_ = 0;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
  has_ref_window_ = false;
  has_last_timer_ = false;
  last_timer_s_ = 0.0;
  last_solve_s_ = 0.0;
  ticks_ = 0;
  solve_window_.fill(0.0);
  solve_window_count_ = 0;
  solve_window_head_ = 0;
  wcet_ms_ = 0.0;
  clear_corridors();

  watchdog_.configure(
      params_.odom_timeout_s,
      params_.odom_recovery_samples,
      params_.odom_recovery_ratio,
      params_.max_twist_jump,
      params_.spike_limit,
      params_.max_pose_jump_m,
      params_.max_speed_mps,
      params_.frozen_stamp_limit);
  watchdog_.reset();
  fallback_.clear_horizon();
  offset_.configure(
      params_.actuator_delay_steps,
      params_.enable_observer,
      params_.observer_gain,
      params_.observer_lpf_alpha,
      params_.has_d_hat_max,
      params_.d_hat_max,
      params_.observer_clip);
  TerrainIcrAdapter::Config tcfg{};
  tcfg.enabled = kIsIcrSkidSteer && params_.enable_online_terrain_adaptation;
  tcfg.delay_steps = params_.actuator_delay_steps;
  tcfg.omega_min = params_.terrain_omega_min;
  tcfg.bump_thresh_mps2 = params_.terrain_bump_thresh_mps2;
  tcfg.forgetting_factor = params_.terrain_forgetting_factor;
  tcfg.max_step_rate = params_.terrain_max_step_rate;
  tcfg.p_min = params_.terrain_p_min;
  tcfg.p_max = params_.terrain_p_max;
  terrain_adapter_.configure(tcfg);
  enable_body_velocity_eso_ = kSupportsBodyVelocityEso && params_.enable_body_velocity_eso;
  body_eso_.configure(0.35, 0.45, 0.8, 1.2);
  eso_has_prev_ = false;
  eso_prev_v_cmd_ = 0.0;
  eso_prev_w_cmd_ = 0.0;
  eso_has_pose_ = false;
  eso_prev_pose_.fill(0.0);
  alpha_terrain_ = 1.0;
  offset_.set_alpha_terrain(alpha_terrain_);
  last_odom_vx_ = 0.0;
  last_odom_wz_ = 0.0;
  has_odom_twist_ = false;
  last_imu_wz_ = 0.0;
  last_imu_az_ = 9.81;
  has_imu_omega_ = false;
  has_imu_az_ = false;
  cbf_filter_ = CompositeCbfFilter{};
  if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
    cbf_filter_.u_min = {live_x_min_[3], live_x_min_[4]};
    cbf_filter_.u_max = {live_x_max_[3], live_x_max_[4]};
  } else if constexpr (kNu >= 2) {
    cbf_filter_.u_min = {params_.u_min[0], params_.u_min[1]};
    cbf_filter_.u_max = {params_.u_max[0], params_.u_max[1]};
  }
  cbf_filter_.gamma = std::max(0.05, params_.cbf_gamma);
  cbf_filter_.lookahead_m = std::max(0.02, params_.cbf_lookahead_m);
  cbf_filter_.weights[0] =
      (std::isfinite(params_.cbf_weights[0]) && params_.cbf_weights[0] > 0.0) ? params_.cbf_weights[0] : 4.0;
  cbf_filter_.weights[1] =
      (std::isfinite(params_.cbf_weights[1]) && params_.cbf_weights[1] > 0.0) ? params_.cbf_weights[1] : 1.0;
  cbf_filter_.slip = kLateralSlip;
  cbf_filter_.track_width_factor = kTrackWidthFactor;
  cbf_filter_.y_icr_bias = kYIcrBias;
  cbf_filter_.slack_weight = std::max(1.0, params_.cbf_slack_weight);
  cbf_filter_.brake_priority_weight = std::max(0.0, params_.cbf_brake_priority_weight);
  cbf_filter_.hull_half_len_m = params_.hull_half_len_m;
  cbf_filter_.hull_half_wid_m = params_.hull_half_wid_m;

  enable_braking_margin_ = params_.enable_braking_margin;
  if (std::isfinite(params_.max_brake_decel_mps2) && params_.max_brake_decel_mps2 > 0.0) {
    max_brake_decel_mps2_ = params_.max_brake_decel_mps2;
  }
  if (std::isfinite(params_.braking_delay_s) && params_.braking_delay_s >= 0.0) {
    braking_delay_s_ = params_.braking_delay_s;
  }
  enable_rollover_cap_ = params_.enable_rollover_cap;
  if (std::isfinite(params_.max_lateral_accel_mps2) && params_.max_lateral_accel_mps2 > 0.0) {
    max_lateral_accel_mps2_ = params_.max_lateral_accel_mps2;
  }
  enable_scrub_envelope_ = kIsIcrSkidSteer && params_.enable_scrub_envelope;
  if (std::isfinite(params_.max_spot_turn_radps) && params_.max_spot_turn_radps >= 0.0) {
    max_spot_turn_radps_ = params_.max_spot_turn_radps;
  }
  if (std::isfinite(params_.scrub_speed_gain) && params_.scrub_speed_gain >= 0.0) {
    scrub_speed_gain_ = params_.scrub_speed_gain;
  }
  solver_.set_obstacle_margins(params_.robot_radius_m, params_.cbf_extra_margin_m);
  solver_.set_braking_margin(enable_braking_margin_, max_brake_decel_mps2_, braking_delay_s_);

  conformal_tube_ = ConformalTubeCalibrator{};
  conformal_tube_.alpha = params_.aci_alpha;
  conformal_tube_.gamma = params_.aci_gamma;
  conformal_tube_.alpha_min = params_.aci_alpha_min;
  conformal_tube_.alpha_max = params_.aci_alpha_max;
  conformal_tube_.max_pad_m = params_.aci_max_pad_m;
  conformal_tube_.scale = params_.aci_scale;
  conformal_tube_.reset();

  clear_cbf_obstacles();
  last_cbf_result_ = CbfResult{};
  last_cbf_extra_margin_m_ = 0.0;
  solver_.set_measured_speed(0.0);
  pitch_rad_ = 0.0;
  roll_rad_ = 0.0;
  tilt_latched_ = false;
  tilt_imu_seen_ = false;
  tilt_imu_ok_ = false;
  tilt_imu_stamp_s_ = 0.0;
  tilt_fault_stamp_s_ = 0.0;
  tilt_fault_reason_ = "tilt_exceeded";
  tilt_exceed_ticks_ = 0;
  tilt_exceed_s_ = 0.0;
  tilt_level_s_ = 0.0;
  has_last_tilt_step_s_ = false;
  last_tilt_step_s_ = 0.0;
  solver_.set_slope(0.0, 0.0, enable_slope_compensation_);
  has_conformal_prev_ = false;
  pending_odom_dt_s_ = 0.0;
  last_odom_dt_s_ = 0.0;
  last_stamp_age_s_ = 0.0;
  last_q_scale_ = 1.0;
  last_rd_scale_ = 1.0;
  has_last_ref_ = false;
  solver_.set_kkt_limits(
      params_.enable_kkt_check,
      params_.kkt_eq_tol,
      params_.kkt_ineq_tol,
      params_.kkt_stat_tol,
      params_.kkt_comp_tol);
  if (!solver_.configure()) {
    return false;
  }
  solver_.update_input_bounds(params_.u_min, params_.u_max);
  solver_.update_state_bounds(live_x_min_, live_x_max_);
  return true;
}

void ControllerEngine::cleanup() noexcept {
  solver_.cleanup();
  watchdog_.reset();
  fallback_.clear_horizon();
  offset_.reset();
  body_eso_.reset();
  eso_has_prev_ = false;
  eso_has_pose_ = false;
  eso_prev_v_cmd_ = 0.0;
  eso_prev_w_cmd_ = 0.0;
  eso_prev_pose_.fill(0.0);
  terrain_adapter_.reset();
  alpha_terrain_ = 1.0;
  offset_.set_alpha_terrain(alpha_terrain_);
  has_odom_twist_ = false;
  has_imu_omega_ = false;
  has_imu_az_ = false;
  last_imu_az_ = 9.81;
  conformal_tube_.reset();
  clear_cbf_obstacles();
  last_cbf_result_ = CbfResult{};
  last_cbf_extra_margin_m_ = 0.0;
  solver_.set_measured_speed(0.0);
  pitch_rad_ = 0.0;
  roll_rad_ = 0.0;
  tilt_latched_ = false;
  tilt_imu_seen_ = false;
  tilt_imu_ok_ = false;
  tilt_imu_stamp_s_ = 0.0;
  tilt_fault_stamp_s_ = 0.0;
  tilt_fault_reason_ = "tilt_exceeded";
  tilt_exceed_ticks_ = 0;
  tilt_exceed_s_ = 0.0;
  tilt_level_s_ = 0.0;
  has_last_tilt_step_s_ = false;
  last_tilt_step_s_ = 0.0;
  solver_.set_slope(0.0, 0.0, enable_slope_compensation_);
  has_conformal_prev_ = false;
  pending_odom_dt_s_ = 0.0;
  last_odom_dt_s_ = 0.0;
  last_stamp_age_s_ = 0.0;
  last_q_scale_ = 1.0;
  last_rd_scale_ = 1.0;
  has_last_ref_ = false;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
}

void ControllerEngine::clear_cbf_obstacles() noexcept {
  for (auto& o : cbf_obs_) {
    o = CbfObstacle{};
  }
  cbf_obs_count_ = 0U;
  sync_ocp_from_cbf_ = true;
  solver_.set_ocp_obstacles(nullptr, 0);
}

void ControllerEngine::clear_ocp_obstacles() noexcept {
  sync_ocp_from_cbf_ = false;
  solver_.set_ocp_obstacles(nullptr, 0);
}

void ControllerEngine::set_cbf_obstacles(
    const std::array<CbfObstacle, kMaxCbfObstacles>& obs,
    std::size_t count,
    bool sync_ocp) noexcept {
  const std::size_t n = std::min(count, kMaxCbfObstacles);
  for (std::size_t i = 0; i < n; ++i) {
    const auto& o = obs[i];
    if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) ||
        !std::isfinite(o.radius) || o.radius <= 0.0) {
      cbf_obs_[i] = CbfObstacle{};
    } else {
      cbf_obs_[i] = CbfObstacle{
          o.cx,
          o.cy,
          o.radius,
          std::isfinite(o.vx) ? o.vx : 0.0,
          std::isfinite(o.vy) ? o.vy : 0.0,
          true};
    }
  }
  for (std::size_t i = n; i < kMaxCbfObstacles; ++i) {
    cbf_obs_[i] = CbfObstacle{};
  }
  cbf_obs_count_ = n;
  sync_ocp_from_cbf_ = sync_ocp;
  if (sync_ocp) {
    set_ocp_obstacles(cbf_obs_, cbf_obs_count_);
  }
}

void ControllerEngine::set_ocp_obstacles(
    const std::array<CbfObstacle, kMaxCbfObstacles>& obs,
    std::size_t count) noexcept {
  std::array<double, kMaxOcpObstacles * 5> packed{};
  for (std::size_t i = 0; i < kMaxOcpObstacles; ++i) {
    packed[5 * i] = 1.0e4;
    packed[5 * i + 1] = 1.0e4;
    packed[5 * i + 2] = 0.0;
    packed[5 * i + 3] = 0.0;
    packed[5 * i + 4] = 0.0;
  }
  const std::size_t n = std::min(count, kMaxCbfObstacles);
  double rx = 0.0;
  double ry = 0.0;
  if constexpr (kNx >= 1) {
    rx = std::isfinite(x_[0]) ? x_[0] : 0.0;
  }
  if constexpr (kNx >= 2) {
    ry = std::isfinite(x_[1]) ? x_[1] : 0.0;
  }
  std::array<std::size_t, kMaxCbfObstacles> order{};
  std::array<double, kMaxCbfObstacles> score{};
  std::array<bool, kMaxCbfObstacles> is_moving{};
  std::size_t m = 0U;
  for (std::size_t i = 0; i < n; ++i) {
    if (!obs[i].active || !std::isfinite(obs[i].cx) || !std::isfinite(obs[i].cy) ||
        !std::isfinite(obs[i].radius) || obs[i].radius <= 0.0) {
      continue;
    }
    const double ovx = std::isfinite(obs[i].vx) ? obs[i].vx : 0.0;
    const double ovy = std::isfinite(obs[i].vy) ? obs[i].vy : 0.0;
    const bool moving = std::hypot(ovx, ovy) > 0.05;
    const double d = std::hypot(obs[i].cx - rx, obs[i].cy - ry) - obs[i].radius;
    std::size_t pos = m;
    while (pos > 0U && ((moving && !is_moving[pos - 1U]) ||
                        (moving == is_moving[pos - 1U] && d < score[pos - 1U]))) {
      order[pos] = order[pos - 1U];
      score[pos] = score[pos - 1U];
      is_moving[pos] = is_moving[pos - 1U];
      --pos;
    }
    order[pos] = i;
    score[pos] = d;
    is_moving[pos] = moving;
    ++m;
  }
  const std::size_t take = std::min(m, kMaxOcpObstacles);
  for (std::size_t slot = 0; slot < take; ++slot) {
    const auto& o = obs[order[slot]];
    packed[5 * slot] = o.cx;
    packed[5 * slot + 1] = o.cy;
    packed[5 * slot + 2] = std::isfinite(o.vx) ? o.vx : 0.0;
    packed[5 * slot + 3] = std::isfinite(o.vy) ? o.vy : 0.0;
    packed[5 * slot + 4] = std::max(0.0, o.radius);
  }
  solver_.set_ocp_obstacles(packed.data(), kMaxOcpObstacles);
}

void ControllerEngine::set_backoff_mode(int mode, double flat_pad_m) noexcept {
  solver_.set_backoff_mode(mode, flat_pad_m);
}

void ControllerEngine::set_zoro_gains(double kappa, double p0_scale) noexcept {
  solver_.set_zoro_gains(kappa, p0_scale);
}

void ControllerEngine::set_zoro_ood_coupling(bool enable, double process_noise_ood) noexcept {
  solver_.set_zoro_ood_coupling(enable, process_noise_ood);
}

void ControllerEngine::set_rti_split(bool enable) noexcept {
  solver_.set_rti_split(enable);
}

void ControllerEngine::set_homotopy_seed(bool enable) noexcept {
  solver_.set_homotopy_seed(enable);
}

void ControllerEngine::set_braking_margin(bool enable, double max_brake_decel_mps2, double braking_delay_s) noexcept {
  enable_braking_margin_ = enable;
  if (std::isfinite(max_brake_decel_mps2) && max_brake_decel_mps2 > 0.0) {
    max_brake_decel_mps2_ = max_brake_decel_mps2;
  }
  if (std::isfinite(braking_delay_s) && braking_delay_s >= 0.0) {
    braking_delay_s_ = braking_delay_s;
  }
  solver_.set_braking_margin(enable, max_brake_decel_mps2_, braking_delay_s_);
}

void ControllerEngine::set_slope(double pitch_rad, double roll_rad, bool enable_slope_compensation) noexcept {
  pitch_rad_ = std::isfinite(pitch_rad) ? pitch_rad : 0.0;
  roll_rad_ = std::isfinite(roll_rad) ? roll_rad : 0.0;
  enable_slope_compensation_ = enable_slope_compensation;
  solver_.set_slope(pitch_rad_, roll_rad_, enable_slope_compensation_);
}

void ControllerEngine::set_rollover_cap(bool enable, double max_lateral_accel_mps2) noexcept {
  enable_rollover_cap_ = enable;
  if (std::isfinite(max_lateral_accel_mps2) && max_lateral_accel_mps2 > 0.0) {
    max_lateral_accel_mps2_ = max_lateral_accel_mps2;
  }
}

void ControllerEngine::set_scrub_envelope(bool enable, double max_spot_turn_radps, double scrub_speed_gain) noexcept {
  enable_scrub_envelope_ = kIsIcrSkidSteer && enable;
  if (std::isfinite(max_spot_turn_radps) && max_spot_turn_radps >= 0.0) {
    max_spot_turn_radps_ = max_spot_turn_radps;
  }
  if (std::isfinite(scrub_speed_gain) && scrub_speed_gain >= 0.0) {
    scrub_speed_gain_ = scrub_speed_gain;
  }
}

void ControllerEngine::set_command_ring(bool enable, double actuation_delay_s) noexcept {
  enable_command_ring_ = enable;
  if (std::isfinite(actuation_delay_s) && actuation_delay_s >= 0.0) {
    actuation_delay_s_ = std::min(actuation_delay_s, 0.50);
  }
}

void ControllerEngine::set_actuator_deadband(bool enable, const InputVec& deadband) noexcept {
  for (std::size_t i = 0; i < kNu; ++i) {
    if (!std::isfinite(deadband[i]) || deadband[i] < 0.0) {
      return;
    }
  }
  enable_actuator_deadband_ = enable;
  u_deadband_ = deadband;
}

void ControllerEngine::set_deadband_noise_floor(double noise_floor) noexcept {
  if (std::isfinite(noise_floor) && noise_floor >= 0.0) {
    params_.deadband_noise_floor = noise_floor;
  }
}

void ControllerEngine::set_robot_radius(double robot_radius_m) noexcept {
  if (std::isfinite(robot_radius_m) && robot_radius_m >= 0.0) {
    params_.robot_radius_m = robot_radius_m;
    solver_.set_obstacle_margins(params_.robot_radius_m, params_.cbf_extra_margin_m);
  }
}

void ControllerEngine::set_hull_dimensions(double half_len_m, double half_wid_m) noexcept {
  params_.hull_half_len_m = (std::isfinite(half_len_m) && half_len_m > 0.0) ? half_len_m : 0.0;
  params_.hull_half_wid_m = (std::isfinite(half_wid_m) && half_wid_m > 0.0) ? half_wid_m : 0.0;
  cbf_filter_.hull_half_len_m = params_.hull_half_len_m;
  cbf_filter_.hull_half_wid_m = params_.hull_half_wid_m;
}

void ControllerEngine::set_cbf_extra_margin(double extra_margin_m) noexcept {
  if (std::isfinite(extra_margin_m) && extra_margin_m >= 0.0) {
    params_.cbf_extra_margin_m = extra_margin_m;
    solver_.set_obstacle_margins(params_.robot_radius_m, params_.cbf_extra_margin_m);
  }
}

void ControllerEngine::set_cbf_tuning(double lookahead_m, double weight_v, double weight_omega) noexcept {
  if (std::isfinite(lookahead_m) && lookahead_m >= 0.02) {
    params_.cbf_lookahead_m = lookahead_m;
    cbf_filter_.lookahead_m = lookahead_m;
  }
  if (std::isfinite(weight_v) && weight_v > 0.0) {
    params_.cbf_weights[0] = weight_v;
    cbf_filter_.weights[0] = weight_v;
  }
  if (std::isfinite(weight_omega) && weight_omega > 0.0) {
    params_.cbf_weights[1] = weight_omega;
    cbf_filter_.weights[1] = weight_omega;
  }
}

void ControllerEngine::set_external_estop(bool asserted) noexcept {
  if (asserted) {
    estop_latched_ = true;
  }
}

bool ControllerEngine::clear_estop() noexcept {
  const bool stopped = std::abs(u_prev_[0]) <= 1.0e-6 && (kNu < 2 || std::abs(u_prev_[1]) <= 1.0e-6);
  const bool tilt_safe = std::abs(pitch_rad_) <= max_tilt_rad_ && std::abs(roll_rad_) <= max_tilt_rad_;
  if (!stopped || !tilt_safe) {
    return false;
  }
  estop_latched_ = false;
  tilt_latched_ = false;
  tilt_exceed_ticks_ = 0;
  tilt_exceed_s_ = 0.0;
  tilt_level_s_ = 0.0;
  return true;
}

void ControllerEngine::set_tilt_imu_guard(bool enable, double timeout_s) noexcept {
  tilt_imu_required_ = enable;
  if (std::isfinite(timeout_s) && timeout_s > 0.0) {
    tilt_imu_timeout_s_ = timeout_s;
  }
}

void ControllerEngine::note_tilt_imu_ok(double stamp_s, double pitch_rad, double roll_rad) noexcept {
  if (!std::isfinite(stamp_s) || !std::isfinite(pitch_rad) || !std::isfinite(roll_rad)) {
    note_tilt_imu_fault("tilt_imu_nan_accel");
    return;
  }
  tilt_imu_seen_ = true;
  tilt_imu_ok_ = true;
  tilt_imu_stamp_s_ = stamp_s;
  tilt_imu_sample_pitch_rad_ = pitch_rad;
  tilt_imu_sample_roll_rad_ = roll_rad;
  set_filtered_tilt(pitch_rad, roll_rad);
  const bool imu_health_fault =
      tilt_fault_reason_ != nullptr && std::strncmp(tilt_fault_reason_, "tilt_imu_", 9) == 0;
  if (tilt_latched_ && imu_health_fault && stamp_s + 1.0e-12 >= tilt_fault_stamp_s_ &&
      std::abs(pitch_rad) <= max_tilt_rad_ && std::abs(roll_rad) <= max_tilt_rad_) {
    tilt_latched_ = false;
    tilt_fault_reason_ = "tilt_exceeded";
    tilt_exceed_ticks_ = 0;
    tilt_exceed_s_ = 0.0;
  }
}

void ControllerEngine::note_tilt_imu_fault(const char* reason) noexcept {
  tilt_imu_ok_ = false;
  tilt_latched_ = true;
  tilt_fault_reason_ = (reason != nullptr && reason[0] != '\0') ? reason : "tilt_imu_missing";
  if (has_last_tilt_step_s_) {
    tilt_fault_stamp_s_ = last_tilt_step_s_;
  }
}

void ControllerEngine::clear_tilt_fault() noexcept {
  if (tilt_imu_required_) {
    const bool fresh_ok =
        tilt_imu_ok_ && tilt_imu_seen_ && tilt_imu_stamp_s_ + 1.0e-12 >= tilt_fault_stamp_s_ &&
        std::abs(tilt_imu_sample_pitch_rad_) <= max_tilt_rad_ &&
        std::abs(tilt_imu_sample_roll_rad_) <= max_tilt_rad_;
    if (!fresh_ok) {
      return;
    }
  }
  tilt_latched_ = false;
  tilt_exceed_ticks_ = 0;
  tilt_exceed_s_ = 0.0;
  tilt_level_s_ = 0.0;
  has_last_tilt_step_s_ = false;
  tilt_fault_reason_ = "tilt_exceeded";
}

void ControllerEngine::set_body_velocity_eso(bool enable) noexcept {
  enable_body_velocity_eso_ = kSupportsBodyVelocityEso && enable;
  if (!enable_body_velocity_eso_) {
    body_eso_.reset();
    eso_has_prev_ = false;
    eso_has_pose_ = false;
    eso_prev_v_cmd_ = 0.0;
    eso_prev_w_cmd_ = 0.0;
    eso_prev_pose_.fill(0.0);
  }
}

void ControllerEngine::set_goal_tolerances(
    double pos_tol_m,
    double yaw_tol_rad,
    bool ignore_goal_yaw,
    double reengage_factor) noexcept {
  if (std::isfinite(pos_tol_m) && pos_tol_m > 0.0) {
    params_.goal_pos_tol = pos_tol_m;
  }
  if (std::isfinite(yaw_tol_rad) && yaw_tol_rad > 0.0) {
    params_.goal_yaw_tol = yaw_tol_rad;
  }
  params_.ignore_goal_yaw = ignore_goal_yaw;
  if (std::isfinite(reengage_factor) && reengage_factor >= 1.0) {
    params_.goal_reengage_factor = reengage_factor;
  }
}

void ControllerEngine::set_enable_goal_latch(bool enable) noexcept {
  params_.enable_goal_latch = enable;
  if (!enable) {
    goal_latched_ = false;
  }
}

void ControllerEngine::set_max_tilt_rad(double max_tilt_rad) noexcept {
  if (std::isfinite(max_tilt_rad) && max_tilt_rad > 0.0) {
    max_tilt_rad_ = max_tilt_rad;
  }
}

void ControllerEngine::set_tilt_guard_params(
    double max_tilt_rad,
    double sustain_s,
    int min_sustain_ticks,
    double accel_norm_tol_mps2,
    double lpf_tau_s) noexcept {
  if (std::isfinite(max_tilt_rad) && max_tilt_rad > 0.0) {
    max_tilt_rad_ = max_tilt_rad;
  }
  if (std::isfinite(sustain_s) && sustain_s >= 0.0) {
    tilt_sustain_s_ = sustain_s;
  }
  if (min_sustain_ticks >= 1) {
    tilt_min_sustain_ticks_ = min_sustain_ticks;
  }
  if (std::isfinite(accel_norm_tol_mps2) && accel_norm_tol_mps2 > 0.0) {
    tilt_accel_norm_tol_mps2_ = accel_norm_tol_mps2;
  }
  if (std::isfinite(lpf_tau_s) && lpf_tau_s >= 0.0) {
    tilt_lpf_tau_s_ = lpf_tau_s;
  }
}

void ControllerEngine::set_filtered_tilt(double pitch_rad, double roll_rad) noexcept {
  if (std::isfinite(pitch_rad)) {
    pitch_rad_ = pitch_rad;
  }
  if (std::isfinite(roll_rad)) {
    roll_rad_ = roll_rad;
  }
  solver_.set_slope(pitch_rad_, roll_rad_, enable_slope_compensation_);
}

void ControllerEngine::set_tilt_auto_clear_on_level(bool enable) noexcept {
  tilt_auto_clear_on_level_ = enable;
  if (!enable) {
    tilt_level_s_ = 0.0;
  }
}

void ControllerEngine::on_imu_tilt_sample(
    double ax_mps2,
    double ay_mps2,
    double az_mps2,
    double gx_radps,
    double gy_radps,
    double dt_s) noexcept {
  const double dt = (std::isfinite(dt_s) && dt_s > 0.0) ? std::min(dt_s, 0.25) : 0.0;
  double roll_pred = roll_rad_ + ((std::isfinite(gx_radps) && dt > 0.0) ? (gx_radps * dt) : 0.0);
  double pitch_pred = pitch_rad_ + ((std::isfinite(gy_radps) && dt > 0.0) ? (gy_radps * dt) : 0.0);
  if (!std::isfinite(roll_pred)) {
    roll_pred = 0.0;
  }
  if (!std::isfinite(pitch_pred)) {
    pitch_pred = 0.0;
  }

  // Gate accelerometer gravity updates on ||a|| near 1g to reject free-fall / gravel-rut impacts.
  const double a_norm = std::sqrt(ax_mps2 * ax_mps2 + ay_mps2 * ay_mps2 + az_mps2 * az_mps2);
  const bool accel_ok =
      std::isfinite(ax_mps2) && std::isfinite(ay_mps2) && std::isfinite(az_mps2) &&
      std::isfinite(a_norm) && a_norm > 1.0e-3 &&
      std::abs(a_norm - 9.81) <= tilt_accel_norm_tol_mps2_;
  if (accel_ok) {
    const double roll_acc = std::atan2(ay_mps2, az_mps2);
    const double pitch_acc = std::atan2(-ax_mps2, std::hypot(ay_mps2, az_mps2));
    const double alpha =
        (tilt_lpf_tau_s_ > 1.0e-6 && dt > 0.0) ? (dt / (tilt_lpf_tau_s_ + dt)) : 1.0;
    roll_rad_ = roll_pred + alpha * (roll_acc - roll_pred);
    pitch_rad_ = pitch_pred + alpha * (pitch_acc - pitch_pred);
  } else {
    roll_rad_ = roll_pred;
    pitch_rad_ = pitch_pred;
  }
  solver_.set_slope(pitch_rad_, roll_rad_, enable_slope_compensation_);
}

StepOutput ControllerEngine::step(double now_s, double pitch_rad, double roll_rad) noexcept {
  set_slope(pitch_rad, roll_rad, enable_slope_compensation_);
  return step(now_s);
}

void ControllerEngine::clear_corridors() noexcept {
  safe_A_.fill(0.0);
  safe_b_.fill(1.0e6);
}

void ControllerEngine::set_corridors(const CorridorA& safe_A, const CorridorB& safe_b) noexcept {
  for (double v : safe_A) {
    if (!std::isfinite(v)) {
      return;
    }
  }
  for (double v : safe_b) {
    if (!std::isfinite(v)) {
      return;
    }
  }
  safe_A_ = safe_A;
  safe_b_ = safe_b;
}

void ControllerEngine::set_kkt_limits(
    bool enable,
    double eq_tol,
    double ineq_tol,
    double stat_tol,
    double comp_tol) noexcept {
  if (!enable ||
      !std::isfinite(eq_tol) || eq_tol <= 0.0 ||
      !std::isfinite(ineq_tol) || ineq_tol <= 0.0 ||
      !std::isfinite(stat_tol) || stat_tol <= 0.0 ||
      !std::isfinite(comp_tol) || comp_tol <= 0.0) {
    return;
  }
  params_.enable_kkt_check = true;
  params_.kkt_eq_tol = eq_tol;
  params_.kkt_ineq_tol = ineq_tol;
  params_.kkt_stat_tol = stat_tol;
  params_.kkt_comp_tol = comp_tol;
  solver_.set_kkt_limits(true, eq_tol, ineq_tol, stat_tol, comp_tol);
}

void ControllerEngine::set_live_input_bounds(const InputVec& lo, const InputVec& hi) noexcept {
  for (std::size_t i = 0; i < kNu; ++i) {
    if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] > hi[i]) {
      return;
    }
  }
  InputVec clamped_lo = lo;
  InputVec clamped_hi = hi;
  clamp_eval_input_bounds(clamped_lo, clamped_hi);
  params_.u_min = clamped_lo;
  params_.u_max = clamped_hi;
  solver_.update_input_bounds(clamped_lo, clamped_hi);
}

void ControllerEngine::set_live_state_bounds(const StateVec& lo, const StateVec& hi) noexcept {
  for (std::size_t i = 0; i < kNx; ++i) {
    if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] > hi[i]) {
      return;
    }
  }
  StateVec clamped_lo = lo;
  StateVec clamped_hi = hi;
  clamp_eval_state_bounds(clamped_lo, clamped_hi);
  live_x_min_ = clamped_lo;
  live_x_max_ = clamped_hi;
  solver_.update_state_bounds(clamped_lo, clamped_hi);
}

void ControllerEngine::set_applied_control(const ControlVec& u_applied) noexcept {
  if (!all_finite_input(u_applied)) {
    return;
  }
  for (std::size_t i = 0; i < kNu; ++i) {
    u_prev_[i] = std::clamp(u_applied[i], params_.u_min[i], params_.u_max[i]);
  }
}

ControlVec ControllerEngine::predicted_control(int stage) const noexcept {
  constexpr int kMaxStage = static_cast<int>(kPlanControlStages) - 1;
  const int clamped = std::clamp(stage, 0, kMaxStage);
  return u_plan_[static_cast<std::size_t>(clamped)];
}

bool ControllerEngine::on_odom(
    double now_s,
    double header_stamp_s,
    bool has_nonzero_stamp,
    const StateVec& pose,
    const std::array<double, 3>& twist,
    bool has_twist) noexcept {
  if (!watchdog_.on_odom(now_s, header_stamp_s, has_nonzero_stamp, pose, twist, has_twist)) {
    return false;
  }
  x_ = pose;
  if (has_nonzero_stamp && std::isfinite(header_stamp_s)) {
    last_odom_stamp_s_ = header_stamp_s;
  } else {
    last_odom_stamp_s_ = now_s;
  }
  if (has_twist && std::isfinite(twist[0]) && std::isfinite(twist[2])) {
    last_odom_vx_ = twist[0];
    last_odom_wz_ = twist[2];
    has_odom_twist_ = true;
  }
  last_odom_dt_s_ = watchdog_.last_odom_dt_s();
  pending_odom_dt_s_ = std::min(0.25, pending_odom_dt_s_ + last_odom_dt_s_);
  return true;
}

void ControllerEngine::on_imu_sample(double omega_z, double a_z_mps2, bool has_omega) noexcept {
  if (has_omega && std::isfinite(omega_z)) {
    last_imu_wz_ = omega_z;
    has_imu_omega_ = true;
  }
  if (std::isfinite(a_z_mps2)) {
    last_imu_az_ = a_z_mps2;
    has_imu_az_ = true;
  }
}

void ControllerEngine::set_alpha_terrain(double alpha_terrain) noexcept {
  alpha_terrain_ = clamp_alpha_terrain(alpha_terrain);
  terrain_adapter_.set_alpha_terrain(alpha_terrain_);
  offset_.set_alpha_terrain(alpha_terrain_);
}

void ControllerEngine::update_auxiliary_state(const StateVec& s) noexcept {
  if constexpr (kNx > 3) {
    for (std::size_t i = 3; i < kNx; ++i) {
      if (!std::isfinite(s[i])) {
        return;
      }
    }
    for (std::size_t i = 3; i < kNx; ++i) {
      x_[i] = s[i];
    }
  } else {
    (void)s;
  }
}

void ControllerEngine::set_goal(const StateVec& goal) noexcept {
  if (!all_finite(goal)) {
    return;
  }
  x_ref_ = goal;
  goal_latched_ = false;
  plan_count_ = 0;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
  has_ref_window_ = false;
}

void ControllerEngine::set_plan(const StateVec* poses, std::size_t count) noexcept {
  if (poses == nullptr || count < 2) {
    plan_count_ = 0;
    has_last_plan_s_ = false;
    last_plan_s_ = 0.0;
    return;
  }
  const std::size_t out_n = std::min(count, kMaxPlanPoses);
  // Pre-validate all selected poses before mutating plan_poses_ so a trailing NaN/Inf
  // never leaves a partially overwritten spliced plan.
  for (std::size_t i = 0; i < out_n; ++i) {
    const std::size_t src_idx =
        (count <= kMaxPlanPoses)
            ? i
            : ((i + 1 == out_n) ? (count - 1) : ((i * (count - 1)) / (out_n - 1)));
    if (!all_finite(poses[src_idx])) {
      return;
    }
  }
  for (std::size_t i = 0; i < out_n; ++i) {
    const std::size_t src_idx =
        (count <= kMaxPlanPoses)
            ? i
            : ((i + 1 == out_n) ? (count - 1) : ((i * (count - 1)) / (out_n - 1)));
    plan_poses_[i] = poses[src_idx];
  }
  plan_count_ = out_n;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
  has_ref_window_ = false;
}

void ControllerEngine::clear_plan() noexcept {
  plan_count_ = 0;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
}

StateVec ControllerEngine::terminal_reference() const noexcept {
  if (plan_count_ < 2) {
    return unwrap_reference(x_, x_ref_);
  }
  const StateVec& end_ref = plan_poses_[plan_count_ - 1];
  constexpr std::size_t kWidth = kHoverSafe ? (kNx >= 3 ? 3 : kNx) : (kNx >= 2 ? 2 : kNx);
  double dist_sq = 0.0;
  for (std::size_t i = 0; i < kWidth; ++i) {
    const double d = x_ref_[i] - end_ref[i];
    dist_sq += d * d;
  }
  if (std::sqrt(dist_sq) <= 0.6) {
    return unwrap_reference(x_, x_ref_);
  }
  return unwrap_reference(x_, end_ref);
}

ControllerEngine::BlendedYaw ControllerEngine::terminal_blended_yaw(
    const StateVec& state0,
    const StateVec& terminal) const noexcept {
  if constexpr (
      kIsUnicycleLike && !kHoverSafe && kHeadingIndex >= 0 &&
      static_cast<std::size_t>(kHeadingIndex) < kNx && kNx >= 3 && kNu >= 2) {
    const double v_lo_check = (kIsAccelInputDiffDrive && kNx >= 5) ? kXMin[3] : params_.u_min[0];
    const double dx_g = terminal[0] - state0[0];
    const double dy_g = terminal[1] - state0[1];
    const double pos_err = std::hypot(dx_g, dy_g);
    if (v_lo_check < -1.0e-6 && pos_err <= 0.35) {
      return BlendedYaw{};
    }
    const double pos_gate = std::max(0.03, params_.goal_pos_tol);
    if (pos_err <= pos_gate) {
      return BlendedYaw{};
    }
    constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
    const double cur_yaw = state0[h_idx];
    const double bearing = std::atan2(dy_g, dx_g);
    const double b_err = wrap_angle(bearing - cur_yaw);
    if (std::abs(b_err) > 1.35 && pos_err < 0.045) {
      return BlendedYaw{};
    }
    return BlendedYaw{true, cur_yaw + b_err, b_err, pos_err};
  } else {
    (void)state0;
    (void)terminal;
    return BlendedYaw{};
  }
}

void ControllerEngine::build_plan_window(
    const StateVec& state0,
    HorizonStates& x_win,
    HorizonInputs& u_win) const noexcept {
  const InputVec stop_cmd = safe_stop_command();
  if (plan_count_ < 2) {
    const StateVec unwrapped = unwrap_reference(state0, x_ref_);
    x_win.fill(unwrapped);
    u_win.fill(stop_cmd);
    return;
  }

  const StateVec terminal = terminal_reference();
  double prev_yaw = 0.0;
  if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    prev_yaw = state0[static_cast<std::size_t>(kHeadingIndex)];
  }

  const double dt_plan = std::max(kDt, 1.0e-3);
  double v_max_pos = 0.55;
  if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
    v_max_pos = std::max(0.05, kXMax[3]);
  } else if constexpr (kNu >= 1) {
    v_max_pos = std::max(0.05, params_.u_max[0]);
  }
  const double v_cruise = std::clamp(0.85 * v_max_pos, std::min(0.15, v_max_pos), v_max_pos);
  const double ds_resample = std::max(1.0e-4, v_cruise * dt_plan);
  const double dense_thresh = v_max_pos * dt_plan * 1.05;

  double max_seg_len = 0.0;
  double total_s = 0.0;
  if constexpr (kNx >= 2) {
    for (std::size_t i = 0; i + 1 < plan_count_; ++i) {
      const double seg_len = std::hypot(
          plan_poses_[i + 1][0] - plan_poses_[i][0],
          plan_poses_[i + 1][1] - plan_poses_[i][1]);
      if (seg_len > max_seg_len) {
        max_seg_len = seg_len;
      }
      total_s += seg_len;
    }
  }
  const bool use_arclength_resample = (kNx >= 2 && total_s > 1.0e-6 && max_seg_len > dense_thresh);

  std::size_t best = 0;
  bool reached_end = false;
  bool near_end = false;
  if (use_arclength_resample) {
    if constexpr (kNx >= 2) {
      bool all_intermediate_unoriented = true;
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
        for (std::size_t i = 0; i + 1 < plan_count_; ++i) {
          if (std::abs(plan_poses_[i][h_idx]) > 1.0e-6) {
            all_intermediate_unoriented = false;
            break;
          }
        }
      }
      const double v_lo_plan = (kIsAccelInputDiffDrive && kNx >= 5) ? kXMin[3] : params_.u_min[0];
      const bool can_reverse = (v_lo_plan < -1.0e-6);

      auto project_window = [&](double s_lo, double s_hi, double& out_s, std::size_t& out_best, double& out_d2) noexcept {
        out_d2 = 1.0e18;
        out_s = 0.0;
        out_best = 0;
        double accum_s = 0.0;
        for (std::size_t i = 0; i + 1 < plan_count_; ++i) {
          const double sx = plan_poses_[i + 1][0] - plan_poses_[i][0];
          const double sy = plan_poses_[i + 1][1] - plan_poses_[i][1];
          const double len2 = sx * sx + sy * sy;
          const double seg_len = std::sqrt(len2);
          const double seg_s0 = accum_s;
          const double seg_s1 = accum_s + seg_len;
          accum_s = seg_s1;
          if (seg_s1 < s_lo - 1.0e-9 || seg_s0 > s_hi + 1.0e-9) {
            continue;
          }
          double t_lo = 0.0;
          double t_hi = 1.0;
          if (seg_len > 1.0e-9) {
            t_lo = std::clamp((s_lo - seg_s0) / seg_len, 0.0, 1.0);
            t_hi = std::clamp((s_hi - seg_s0) / seg_len, 0.0, 1.0);
          }
          double t = t_lo;
          if (len2 > 1.0e-12) {
            t = std::clamp(((state0[0] - plan_poses_[i][0]) * sx + (state0[1] - plan_poses_[i][1]) * sy) / len2, t_lo, t_hi);
          }
          const double px = plan_poses_[i][0] + t * sx;
          const double py = plan_poses_[i][1] + t * sy;
          const double d2 = (px - state0[0]) * (px - state0[0]) + (py - state0[1]) * (py - state0[1]);
          if (d2 <= out_d2 + 1.0e-6) {
            out_d2 = d2;
            out_best = i;
            out_s = seg_s0 + t * seg_len;
          }
        }
      };

      double best_d2 = 1.0e18;
      double s_start = 0.0;
      if (has_last_plan_s_) {
        const double w_lo = std::max(0.0, last_plan_s_ - 0.5);
        const double w_hi = std::min(total_s, last_plan_s_ + 2.5);
        project_window(w_lo, w_hi, s_start, best, best_d2);
      }
      if (!has_last_plan_s_ || best_d2 > 1.0) {
        project_window(0.0, total_s, s_start, best, best_d2);
      }
      last_plan_s_ = s_start;
      has_last_plan_s_ = true;

      std::size_t seg_idx = 0;
      double seg_s0 = 0.0;
      double seg_len_cur = std::hypot(
          plan_poses_[1][0] - plan_poses_[0][0],
          plan_poses_[1][1] - plan_poses_[0][1]);
      for (std::size_t knot = 0; knot <= kHorizon; ++knot) {
        const double s_target = std::min(total_s, s_start + static_cast<double>(knot) * ds_resample);
        while (seg_idx + 2 < plan_count_ && s_target > seg_s0 + seg_len_cur) {
          seg_s0 += seg_len_cur;
          ++seg_idx;
          seg_len_cur = std::hypot(
              plan_poses_[seg_idx + 1][0] - plan_poses_[seg_idx][0],
              plan_poses_[seg_idx + 1][1] - plan_poses_[seg_idx][1]);
        }
        StateVec row{};
        if (s_target >= total_s - 1.0e-6) {
          row = terminal;
        } else {
          const double alpha = (seg_len_cur > 1.0e-9)
                                   ? std::clamp((s_target - seg_s0) / seg_len_cur, 0.0, 1.0)
                                   : 0.0;
          for (std::size_t j = 0; j < kNx; ++j) {
            row[j] = plan_poses_[seg_idx][j] + alpha * (plan_poses_[seg_idx + 1][j] - plan_poses_[seg_idx][j]);
          }
          if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
            constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
            const double dx_seg = plan_poses_[seg_idx + 1][0] - plan_poses_[seg_idx][0];
            const double dy_seg = plan_poses_[seg_idx + 1][1] - plan_poses_[seg_idx][1];
            const double seg_yaw = (seg_len_cur > 1.0e-6) ? std::atan2(dy_seg, dx_seg) : plan_poses_[seg_idx][h_idx];
            const double wp_yaw0 = plan_poses_[seg_idx][h_idx];
            const bool reverse_unoriented_x =
                all_intermediate_unoriented && can_reverse &&
                (std::abs(wrap_angle(seg_yaw - wp_yaw0)) > 2.35);
            if (!all_intermediate_unoriented || reverse_unoriented_x) {
              row[h_idx] = wp_yaw0 + alpha * wrap_angle(plan_poses_[seg_idx + 1][h_idx] - wp_yaw0);
            } else {
              row[h_idx] = seg_yaw;
            }
          }
        }
        if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
          constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
          const double delta = wrap_angle(row[h_idx] - prev_yaw);
          row[h_idx] = prev_yaw + delta;
          prev_yaw = row[h_idx];
        }
        x_win[knot] = row;
      }
      reached_end = (s_start + static_cast<double>(kHorizon) * ds_resample >= total_s - 1.0e-6);
      near_end = (total_s - s_start <= 4.0 * ds_resample);
    }
  } else {
    double best_d2 = 1.0e18;
    for (std::size_t i = 0; i < plan_count_; ++i) {
      const double dx = plan_poses_[i][0] - state0[0];
      double dy = 0.0;
      if constexpr (kNx >= 2) {
        dy = plan_poses_[i][1] - state0[1];
      }
      const double d2 = dx * dx + dy * dy;
      if (d2 <= best_d2 + 1.0e-6) {
        best = i;
        best_d2 = d2;
      }
    }
    for (std::size_t knot = 0; knot <= kHorizon; ++knot) {
      const std::size_t idx = std::min(plan_count_ - 1, best + knot);
      StateVec row = (idx >= plan_count_ - 1) ? terminal : plan_poses_[idx];
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
        const double delta = wrap_angle(row[h_idx] - prev_yaw);
        row[h_idx] = prev_yaw + delta;
        prev_yaw = row[h_idx];
      }
      x_win[knot] = row;
    }
    reached_end = (best + kHorizon >= plan_count_ - 1);
    near_end = (best + 4 >= plan_count_);
  }

  if constexpr (kHoverSafe) {
    u_win.fill(kHoverCommand);
  } else if constexpr (kIsAccelInputDiffDrive && kNx >= 5 && kNu >= 2) {
    const double dt_val = std::max(kDt, 1.0e-3);
    for (std::size_t knot = 0; knot < kHorizon; ++knot) {
      const double dx = x_win[knot + 1][0] - x_win[knot][0];
      const double dy = x_win[knot + 1][1] - x_win[knot][1];
      double speed = std::hypot(dx, dy) / dt_val;
      double yaw_rate = 0.0;
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
        const double yaw = x_win[knot][h_idx];
        if (dx * std::cos(yaw) + dy * std::sin(yaw) < 0.0) {
          speed = -speed;
        }
        yaw_rate = (x_win[knot + 1][h_idx] - yaw) / dt_val;
      }
      x_win[knot][3] = std::clamp(speed, kXMin[3], kXMax[3]);
      x_win[knot][4] = std::clamp(yaw_rate, kXMin[4], kXMax[4]);
    }
    if (kHorizon > 0 && !reached_end) {
      x_win[kHorizon][3] = x_win[kHorizon - 1][3];
      x_win[kHorizon][4] = x_win[kHorizon - 1][4];
    } else {
      x_win[kHorizon][3] = 0.0;
      x_win[kHorizon][4] = 0.0;
    }
    for (std::size_t knot = 0; knot < kHorizon; ++knot) {
      InputVec acc{};
      acc.fill(0.0);
      acc[0] = std::clamp((x_win[knot + 1][3] - x_win[knot][3]) / dt_val, params_.u_min[0], params_.u_max[0]);
      acc[1] = std::clamp((x_win[knot + 1][4] - x_win[knot][4]) / dt_val, params_.u_min[1], params_.u_max[1]);
      u_win[knot] = acc;
    }
  } else if constexpr (kNx >= 2 && kNu >= 1) {
    const double dt_val = std::max(kDt, 1.0e-3);
    for (std::size_t knot = 0; knot < kHorizon; ++knot) {
      const double dx = x_win[knot + 1][0] - x_win[knot][0];
      const double dy = x_win[knot + 1][1] - x_win[knot][1];
      double speed = std::hypot(dx, dy) / dt_val;
      double yaw_rate = 0.0;
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
        const double yaw = x_win[knot][h_idx];
        if (dx * std::cos(yaw) + dy * std::sin(yaw) < 0.0) {
          speed = -speed;
        }
        yaw_rate = (x_win[knot + 1][h_idx] - yaw) / dt_val;
      }
      InputVec cmd{};
      cmd.fill(0.0);
      if constexpr (kIsIcrSkidSteer && kNu >= 2) {
        const double chi_lim = std::max(0.5, icr_effective_chi(speed, yaw_rate, alpha_terrain_));
        const double w_eff = (kIsIcrLagged && kNx >= 5)
                                 ? std::clamp(yaw_rate, live_x_min_[4], live_x_max_[4])
                                 : std::clamp(yaw_rate, params_.u_min[1] / chi_lim, params_.u_max[1] / chi_lim);
        cmd[0] = std::clamp(icr_v_cmd_feedforward(speed, w_eff), params_.u_min[0], params_.u_max[0]);
        cmd[1] = std::clamp(icr_w_cmd_feedforward(speed, w_eff, alpha_terrain_), params_.u_min[1], params_.u_max[1]);
        if constexpr (kIsIcrLagged && kNx >= 5) {
          x_win[knot][3] = std::clamp(speed - kYIcrBias * w_eff, live_x_min_[3], live_x_max_[3]);
          x_win[knot][4] = w_eff;
        }
      } else {
        cmd[0] = std::clamp(speed, params_.u_min[0], params_.u_max[0]);
        if constexpr (kNu >= 2) {
          double steer_or_omega = yaw_rate;
          if constexpr (kIsAckermann) {
            if (std::abs(speed) >= 0.05) {
              steer_or_omega = ackermann_steer_from_curvature(yaw_rate / speed, speed);
            } else {
              steer_or_omega = 0.0;
            }
          }
          cmd[1] = std::clamp(steer_or_omega, params_.u_min[1], params_.u_max[1]);
        }
        if constexpr (kIsAckermannLagged && kNx >= 5 && kNu >= 2) {
          x_win[knot][3] = cmd[0];
          x_win[knot][4] = cmd[1];
        }
      }
      u_win[knot] = cmd;
    }
    if constexpr (kIsAckermannLagged && kNx >= 5) {
      if (kHorizon > 0 && kNu >= 2 && !reached_end) {
        x_win[kHorizon][3] = u_win[kHorizon - 1][0];
        x_win[kHorizon][4] = u_win[kHorizon - 1][1];
      } else {
        x_win[kHorizon][3] = 0.0;
        x_win[kHorizon][4] = 0.0;
      }
    } else if constexpr (kIsIcrLagged && kNx >= 5) {
      if (kHorizon > 0 && kNu >= 2 && !reached_end) {
        x_win[kHorizon][3] = x_win[kHorizon - 1][3];
        x_win[kHorizon][4] = x_win[kHorizon - 1][4];
      } else {
        x_win[kHorizon][3] = 0.0;
        x_win[kHorizon][4] = 0.0;
      }
    }
  } else {
    u_win.fill(stop_cmd);
  }

  if constexpr (
      kIsUnicycleLike && !kHoverSafe && kHeadingIndex >= 0 &&
      static_cast<std::size_t>(kHeadingIndex) < kNx && kNx >= 3 && kNu >= 2) {
    constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
    const double end_gap = std::hypot(x_win[kHorizon][0] - terminal[0], x_win[kHorizon][1] - terminal[1]);
    const double cur_gap = std::hypot(state0[0] - terminal[0], state0[1] - terminal[1]);
    if (near_end || (end_gap <= 0.06 && cur_gap <= 0.22)) {
      const BlendedYaw blended = terminal_blended_yaw(state0, terminal);
      if (blended.active) {
        const double align_xy =
            (blended.pos_err < 0.35)
                ? std::clamp((0.70 - std::abs(blended.bearing_err)) / 0.40, 0.0, 1.0)
                : 1.0;
        const double tx = state0[0] + align_xy * (terminal[0] - state0[0]);
        const double ty = state0[1] + align_xy * (terminal[1] - state0[1]);
        for (std::size_t knot = 0; knot <= kHorizon; ++knot) {
          x_win[knot][0] = tx;
          x_win[knot][1] = ty;
          x_win[knot][h_idx] = blended.target_yaw;
        }
        const double v_lo_lim = (kIsAccelInputDiffDrive && kNx >= 5) ? kXMin[3] : params_.u_min[0];
        const double v_hi_lim = (kIsAccelInputDiffDrive && kNx >= 5) ? kXMax[3] : params_.u_max[0];
        const double w_lo_lim = (kIsAccelInputDiffDrive && kNx >= 5) ? kXMin[4] : params_.u_min[1];
        const double w_hi_lim = (kIsAccelInputDiffDrive && kNx >= 5) ? kXMax[4] : params_.u_max[1];
        const double v_ff = std::clamp(
            std::min(0.55, blended.pos_err / std::max(kDt * 3.5, 0.15)) * align_xy,
            v_lo_lim,
            v_hi_lim);
        const double w_ff = std::clamp(2.0 * blended.bearing_err, w_lo_lim, w_hi_lim);
        if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
          for (std::size_t knot = 0; knot <= kHorizon; ++knot) {
            x_win[knot][3] = (knot < kHorizon) ? v_ff : 0.0;
            x_win[knot][4] = (knot < kHorizon) ? w_ff : 0.0;
          }
          for (std::size_t knot = 0; knot < kHorizon; ++knot) {
            u_win[knot][0] = 0.0;
            u_win[knot][1] = 0.0;
          }
        } else {
          for (std::size_t knot = 0; knot < kHorizon; ++knot) {
            u_win[knot][0] = v_ff;
            u_win[knot][1] = w_ff;
          }
        }
      }
    } else if (end_gap <= 0.08 && cur_gap > 0.18 && cur_gap <= 0.70) {
      const BlendedYaw blended = terminal_blended_yaw(state0, terminal);
      if (blended.active && std::abs(blended.bearing_err) < 0.70) {
        const double denom = static_cast<double>(std::max<std::size_t>(kHorizon, 1));
        for (std::size_t knot = 0; knot <= kHorizon; ++knot) {
          const double w_bias = 0.45 * (1.0 - static_cast<double>(knot) / denom);
          const double d_yaw = wrap_angle(blended.target_yaw - x_win[knot][h_idx]);
          x_win[knot][h_idx] += w_bias * d_yaw;
        }
      }
    }
  }
}

void ControllerEngine::set_reference_window(const HorizonStates& states, const HorizonInputs& inputs) noexcept {
  for (std::size_t k = 0; k <= kHorizon; ++k) {
    if (!all_finite(states[k])) {
      return;
    }
  }
  for (std::size_t k = 0; k < kHorizon; ++k) {
    if (!all_finite_input(inputs[k])) {
      return;
    }
  }
  ref_states_ = states;
  ref_inputs_ = inputs;
  has_ref_window_ = true;
}

void ControllerEngine::clear_reference_window() noexcept {
  has_ref_window_ = false;
}

void ControllerEngine::set_plan_ok(bool plan_ok) noexcept {
  plan_ok_ = plan_ok;
}

void ControllerEngine::reset_estimators() noexcept {
  offset_.reset();
  body_eso_.reset();
  eso_has_prev_ = false;
  eso_has_pose_ = false;
  eso_prev_v_cmd_ = 0.0;
  eso_prev_w_cmd_ = 0.0;
  eso_prev_pose_.fill(0.0);
  has_last_timer_ = false;
  has_conformal_prev_ = false;
  pending_odom_dt_s_ = 0.0;
  has_last_ref_ = false;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
  solver_.reset_warm_start();
}

void ControllerEngine::record_solve_ms(double ms) noexcept {
  if (!(ms > 0.0) || !std::isfinite(ms)) {
    return;
  }
  solve_window_[solve_window_head_] = ms;
  solve_window_head_ = (solve_window_head_ + 1U) % kWindowSize;
  if (solve_window_count_ < kWindowSize) {
    ++solve_window_count_;
  }
  if (ms > wcet_ms_) {
    wcet_ms_ = ms;
  }
}

double ControllerEngine::compute_p95_ms() const noexcept {
  if (solve_window_count_ == 0) {
    return 0.0;
  }
  std::array<double, kWindowSize> sorted{};
  for (std::size_t i = 0; i < solve_window_count_; ++i) {
    sorted[i] = solve_window_[i];
  }
  std::sort(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(solve_window_count_));
  const std::size_t idx = std::min(
      solve_window_count_ - 1,
      static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(solve_window_count_))) - 1);
  return sorted[idx];
}

StepOutput ControllerEngine::step(double now_s) noexcept {
  StepOutput out{};
  const InputVec stop_cmd = safe_stop_command();
  ++heartbeat_seq_;
  out.safety.heartbeat_seq = heartbeat_seq_;
  const double dt_tilt =
      (has_last_tilt_step_s_ && std::isfinite(now_s) && now_s > last_tilt_step_s_)
          ? std::clamp(now_s - last_tilt_step_s_, 0.0, 0.25)
          : period_s_;
  if (std::isfinite(now_s)) {
    last_tilt_step_s_ = now_s;
    has_last_tilt_step_s_ = true;
  }
  if (tilt_imu_required_) {
    const char* imu_fault = nullptr;
    if (!tilt_imu_ok_ && tilt_fault_reason_ != nullptr &&
        std::strncmp(tilt_fault_reason_, "tilt_imu_", 9) == 0) {
      imu_fault = tilt_fault_reason_;
    } else if (!tilt_imu_seen_) {
      imu_fault = "tilt_imu_missing";
    } else if (!tilt_imu_ok_) {
      imu_fault = (tilt_fault_reason_ != nullptr && tilt_fault_reason_[0] != '\0')
                      ? tilt_fault_reason_
                      : "tilt_imu_missing";
    } else if (std::isfinite(now_s) && (now_s - tilt_imu_stamp_s_) > tilt_imu_timeout_s_) {
      imu_fault = "tilt_imu_stale";
    }
    if (imu_fault != nullptr) {
      note_tilt_imu_fault(imu_fault);
    }
  }
  const bool tilt_exceeded_now =
      (enable_slope_compensation_ || std::abs(pitch_rad_) > 0.0 || std::abs(roll_rad_) > 0.0) &&
      (std::abs(pitch_rad_) > max_tilt_rad_ || std::abs(roll_rad_) > max_tilt_rad_);
  if (tilt_exceeded_now) {
    ++tilt_exceed_ticks_;
    tilt_exceed_s_ += dt_tilt;
    tilt_level_s_ = 0.0;
    if (tilt_exceed_ticks_ >= tilt_min_sustain_ticks_ &&
        tilt_exceed_s_ + 1.0e-9 >= tilt_sustain_s_) {
      tilt_latched_ = true;
      tilt_fault_reason_ = "tilt_exceeded";
      if (std::isfinite(now_s)) {
        tilt_fault_stamp_s_ = now_s;
      }
    }
  } else {
    tilt_exceed_ticks_ = 0;
    tilt_exceed_s_ = 0.0;
    if (tilt_latched_ && tilt_auto_clear_on_level_ && !estop_latched_) {
      const double clear_thresh = 0.5 * max_tilt_rad_;
      if (std::abs(pitch_rad_) <= clear_thresh && std::abs(roll_rad_) <= clear_thresh) {
        tilt_level_s_ += dt_tilt;
        if (tilt_level_s_ + 1.0e-9 >= 1.0) {
          tilt_latched_ = false;
          tilt_level_s_ = 0.0;
        }
      } else {
        tilt_level_s_ = 0.0;
      }
    } else {
      tilt_level_s_ = 0.0;
    }
  }
  if (estop_latched_ || tilt_latched_) {
    u_prev_ = stop_cmd;
    out.command = stop_cmd;
    out.health.state = HealthState::ESTOP;
    out.health.reason = estop_latched_ ? "estop_latched" : tilt_fault_reason_;
    out.safety.safe_to_actuate = false;
    out.safety.fault_mask = (estop_latched_ ? kFaultEstopLatched : 0u) | (tilt_latched_ ? kFaultTiltExceeded : 0u);
    ++ticks_;
    return out;
  }
  out.health.budget_ms = period_s_ * 1000.0;
  out.health.backend = solver_.backend_name();
  out.health.base_frame = params_.base_frame();
  out.health.alpha_terrain = alpha_terrain_;
  out.health.terrain_adaptation_active = terrain_adapter_.enabled();
  out.health.tick = ticks_;
  const double stamp_age_s = watchdog_.stamp_age_at(now_s);
  last_stamp_age_s_ = stamp_age_s;
  out.health.stamp_age_ms = stamp_age_s * 1000.0;
  last_cbf_result_ = CbfResult{};
  last_cbf_extra_margin_m_ = 0.0;

  // 1. Blocked plan: slew-limited ramp-down to safe stop.
  if (!plan_ok_) {
    const InputVec cmd = slew_toward(u_prev_, stop_cmd, params_.u_min, params_.u_max, kDuMin, kDuMax);
    u_prev_ = all_finite_input(cmd) ? cmd : stop_cmd;
    u_plan_.fill(u_prev_);
    fallback_.clear_horizon();
    if (offset_.active()) {
      offset_.push(x_, u_prev_, u_prev_);
    }
    eso_has_prev_ = false;
    eso_has_pose_ = false;
    eso_prev_v_cmd_ = 0.0;
    eso_prev_w_cmd_ = 0.0;
    eso_prev_pose_ = x_;
    if (std::isfinite(now_s)) {
      has_last_timer_ = true;
      last_timer_s_ = now_s;
    }
    out.command = u_prev_;
    out.d_hat.fill(0.0);
    out.health.state = HealthState::BLOCKED;
    out.health.odom_age_ms =
        (watchdog_.has_last_valid() && std::isfinite(now_s)) ? (std::max(0.0, now_s - watchdog_.last_valid_s()) * 1000.0) : -1.0;
    out.health.fallback_count = fallback_.total_fallbacks();
    out.health.consecutive_fallbacks = fallback_.consecutive_fallbacks();
    out.health.solve_ms_p95 = compute_p95_ms();
    out.health.wcet_ms = wcet_ms_;
    out.health.reason = "plan_blocked";
    ++ticks_;
    return out;
  }

  // 2. Relocalization reset before estimator updates.
  if (watchdog_.consume_relocalized()) {
    reset_estimators();
  }

  // 3. Odometry watchdog evaluation (timeout / degradation / hysteresis).
  const auto wd = watchdog_.evaluate(
      now_s, u_prev_, stop_cmd, params_.u_min, params_.u_max, kDuMin, kDuMax);
  if (!wd.ok) {
    reset_estimators();
    fallback_.clear_horizon();
    u_prev_ = all_finite_input(wd.command) ? wd.command : stop_cmd;
    u_plan_.fill(u_prev_);
    out.command = u_prev_;
    out.d_hat.fill(0.0);
    out.health.state = HealthState::ODOM_TIMEOUT;
    out.health.odom_age_ms = std::isfinite(wd.age_s) ? (wd.age_s * 1000.0) : -1.0;
    out.health.fallback_count = fallback_.total_fallbacks();
    out.health.consecutive_fallbacks = fallback_.consecutive_fallbacks();
    out.health.solve_ms_p95 = compute_p95_ms();
    out.health.wcet_ms = wcet_ms_;
    out.health.reason = watchdog_.degraded() ? "sensor_degraded" : "odom_stale";
    ++ticks_;
    return out;
  }

  // 4. Online terrain adaptation (before DOB so DOB and NMPC share identical alpha_terrain),
  //    followed by elapsed-dt gated OffsetFreePredictor + DelayCompensator + ConformalTubeCalibrator.
  const double elapsed_s = has_last_timer_ ? std::max(0.0, now_s - last_timer_s_) : 0.0;
  const double dt_step = (pending_odom_dt_s_ > 1.0e-6) ? pending_odom_dt_s_ : elapsed_s;
  pending_odom_dt_s_ = 0.0;
  if constexpr (kIsIcrSkidSteer && kNu >= 2) {
    if (terrain_adapter_.enabled()) {
      const double dt_adapt = (dt_step > 1.0e-5) ? dt_step : kDt;
      const double v_meas = (kIsIcrLagged && kNx >= 5) ? x_[3] : (has_odom_twist_ ? last_odom_vx_ : u_prev_[0]);
      const double w_meas = has_imu_omega_
                                ? last_imu_wz_
                                : ((kIsIcrLagged && kNx >= 5) ? x_[4] : (has_odom_twist_ ? last_odom_wz_ : 0.0));
      const double az_meas = has_imu_az_ ? last_imu_az_ : 9.81;
      alpha_terrain_ = terrain_adapter_.update(v_meas, u_prev_[1], w_meas, az_meas, dt_adapt, true);
      offset_.set_alpha_terrain(alpha_terrain_);
    }
  }
  // Evaluate goal stop-latch before BodyVelocityEso update so parked/latched
  // early returns never wind up body_eso_ against stale pre-latch commands.
  GoalLatchResult goal_latch_res{};
  if (params_.enable_goal_latch) {
    const StateVec terminal_ref = has_ref_window_ ? ref_states_[kHorizon] : terminal_reference();
    goal_latch_res = evaluate_goal_latch(
        x_,
        terminal_ref,
        goal_latched_,
        params_.goal_pos_tol,
        params_.goal_yaw_tol,
        params_.goal_reengage_factor,
        stop_cmd,
        params_.ignore_goal_yaw);
  }
  if constexpr (kSupportsBodyVelocityEso && kNu >= 2 && kNx >= 3) {
    if (enable_body_velocity_eso_ && eso_has_prev_ && !goal_latch_res.latched) {
      const double dt_eso = (dt_step > 1.0e-5) ? dt_step : kDt;
      const double dt_nom = std::max(kDt, 1.0e-5);
      double v_meas = eso_prev_v_cmd_;
      double w_meas = eso_prev_w_cmd_;
      double lat_meas = 0.0;
      double v_model = eso_prev_v_cmd_;
      double w_model = eso_prev_w_cmd_;
      double lat_model = 0.0;
      InputVec prev_u{};
      prev_u.fill(0.0);
      prev_u[0] = eso_prev_v_cmd_;
      prev_u[1] = eso_prev_w_cmd_;
      if (eso_has_pose_) {
        const StateVec pred_eso = nominal_step(eso_prev_pose_, prev_u, kNominalDisturbance, alpha_terrain_);
        const double dx = x_[0] - eso_prev_pose_[0];
        const double dy = x_[1] - eso_prev_pose_[1];
        const double d_yaw = wrap_angle(x_[2] - eso_prev_pose_[2]);
        const double yaw_mid = eso_prev_pose_[2] + 0.5 * d_yaw;
        const double dx_m = pred_eso[0] - eso_prev_pose_[0];
        const double dy_m = pred_eso[1] - eso_prev_pose_[1];
        const double d_yaw_m = wrap_angle(pred_eso[2] - eso_prev_pose_[2]);
        const double yaw_mid_m = eso_prev_pose_[2] + 0.5 * d_yaw_m;
        lat_meas = (-dx * std::sin(yaw_mid) + dy * std::cos(yaw_mid)) / dt_eso;
        lat_model = (-dx_m * std::sin(yaw_mid_m) + dy_m * std::cos(yaw_mid_m)) / dt_nom;
        if constexpr (kNx >= 5) {
          v_meas = x_[3];
          w_meas = x_[4];
          v_model = pred_eso[3];
          w_model = pred_eso[4];
        } else {
          v_meas = (dx * std::cos(yaw_mid) + dy * std::sin(yaw_mid)) / dt_eso;
          w_meas = d_yaw / dt_eso;
          v_model = (dx_m * std::cos(yaw_mid_m) + dy_m * std::sin(yaw_mid_m)) / dt_nom;
          w_model = d_yaw_m / dt_nom;
          // Suppress CasADi smooth forward-speed floor (~5.5e-4 m/s) at commanded standstill.
          if (std::abs(eso_prev_v_cmd_) <= 1.0e-4 && std::abs(v_meas) <= 1.0e-4) {
            v_model = 0.0;
          }
        }
      } else if constexpr (kNx >= 5) {
        v_meas = x_[3];
        w_meas = x_[4];
        v_model = eso_prev_v_cmd_;
        w_model = eso_prev_w_cmd_;
      } else if (has_odom_twist_) {
        v_meas = last_odom_vx_;
        w_meas = last_odom_wz_;
        if constexpr (kIsIcrSkidSteer) {
          const double chi_eso = std::max(0.5, icr_effective_chi(eso_prev_v_cmd_, w_meas, alpha_terrain_));
          w_model = eso_prev_w_cmd_ / chi_eso;
          v_model = (eso_prev_v_cmd_ / (1.0 + kTurnDrag * w_model * w_model)) + kYIcrBias * w_model;
          lat_model = kLateralSlip * w_model;
        } else if constexpr (kIsAckermann) {
          v_model = eso_prev_v_cmd_;
          w_model = ackermann_yaw_rate(eso_prev_v_cmd_, eso_prev_w_cmd_);
        }
      }
      body_eso_.update(v_meas, w_meas, v_model, w_model, lat_meas, lat_model);
    }
  }
  if (params_.enable_conformal_tube && has_conformal_prev_) {
    if constexpr (kNx >= 2) {
      const StateVec per_step_err = offset_.residual(conformal_prev_state_, conformal_prev_u_, x_, dt_step);
      const double scale_ratio = (dt_step > 1.0e-6) ? (dt_step / std::max(kDt, 1.0e-6)) : 1.0;
      const double rx = per_step_err[0] * scale_ratio;
      const double ry = per_step_err[1] * scale_ratio;
      if (std::isfinite(rx) && std::isfinite(ry)) {
        conformal_tube_.update(std::hypot(rx, ry));
      }
    }
  }
  StateVec solve_state = x_;
  InputVec solve_prev = u_prev_;
  StateVec solve_bias{};
  solve_bias.fill(0.0);
  if (offset_.active()) {
    const auto corr = offset_.correct(x_, dt_step);
    solve_state = corr.state_pred;
    solve_prev = (offset_.delay_steps() > 0) ? corr.u_prev : u_prev_;
    if (offset_.observe()) {
      solve_bias = corr.d_hat;
    }
  }
  if constexpr (kSupportsBodyVelocityEso && kNx >= 3) {
    if (enable_body_velocity_eso_ && !offset_.observe()) {
      const double yaw = x_[2];
      if constexpr (kNx >= 5) {
        solve_bias[3] = body_eso_.d_v();
        solve_bias[4] = body_eso_.d_omega();
      } else {
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);
        solve_bias[0] = kDt * (body_eso_.d_v() * c - body_eso_.d_lat() * s);
        solve_bias[1] = kDt * (body_eso_.d_v() * s + body_eso_.d_lat() * c);
        solve_bias[2] = kDt * body_eso_.d_omega();
      }
    }
  }
  const double eff_transport_s =
      (params_.transport_delay_s > 0.0)
          ? params_.transport_delay_s
          : (params_.enable_stamp_latency_comp ? stamp_age_s : 0.0);
  if (enable_command_ring_ && cmd_hist_count_ > 0) {
    const double t_from = (last_odom_stamp_s_ > 0.0) ? last_odom_stamp_s_ : (now_s - stamp_age_s);
    const double t_to = now_s + actuation_delay_s_;
    StateVec rolled = solve_state;
    double cursor = t_from;
    int guard = 0;
    while (cursor < t_to - 1.0e-9 && guard < 64) {
      ++guard;
      InputVec held = cmd_hist_u_[(cmd_hist_head_ + kCmdHistorySize - cmd_hist_count_) % kCmdHistorySize];
      const std::size_t start = (cmd_hist_head_ + kCmdHistorySize - cmd_hist_count_) % kCmdHistorySize;
      for (std::size_t i = 0; i < cmd_hist_count_; ++i) {
        const std::size_t idx = (start + i) % kCmdHistorySize;
        if (cmd_hist_t_[idx] <= cursor + 1.0e-12) {
          held = cmd_hist_u_[idx];
        }
      }
      const double slice = std::min(kDt, t_to - cursor);
      rolled = predict_solve_state(rolled, held, slice, alpha_terrain_);
      cursor += slice;
    }
    solve_state = rolled;
  } else if ((last_solve_s_ + eff_transport_s) > 1.0e-9) {
    // Continuous stamp/solve latency now rolls even when the discrete FIFO is non-empty.
    solve_state = predict_solve_state(solve_state, solve_prev, last_solve_s_ + eff_transport_s, alpha_terrain_);
  }

  // 5. Goal stop-latch check (keeps observer state synchronized while parked/braking).
  //    Disabled inside MpcNav2Controller so Nav2's GoalChecker owns terminal stopping.
  if (params_.enable_goal_latch && goal_latch_res.latched) {
    goal_latched_ = true;
    const InputVec cmd = slew_toward(u_prev_, goal_latch_res.command, params_.u_min, params_.u_max, kDuMin, kDuMax);
    u_prev_ = all_finite_input(cmd) ? cmd : stop_cmd;
    u_plan_.fill(u_prev_);
    if (offset_.active()) {
      offset_.push(x_, u_prev_, u_prev_);
    }
    eso_has_prev_ = false;
    eso_has_pose_ = false;
    eso_prev_v_cmd_ = 0.0;
    eso_prev_w_cmd_ = 0.0;
    eso_prev_pose_ = x_;
    has_last_timer_ = true;
    last_timer_s_ = now_s;
    out.command = u_prev_;
    out.d_hat = offset_.d_hat();
    out.health.state = HealthState::OK;
    out.health.goal_latched = true;
    out.health.odom_age_ms = wd.age_s * 1000.0;
    out.health.fallback_count = fallback_.total_fallbacks();
    out.health.consecutive_fallbacks = fallback_.consecutive_fallbacks();
    out.health.solve_ms_p95 = compute_p95_ms();
    out.health.wcet_ms = wcet_ms_;
    out.health.reason = "goal_latched";
    ++ticks_;
    return out;
  }
  goal_latched_ = false;

  // 6. Build horizon reference window (zero heap allocation).
  HorizonStates x_win{};
  HorizonInputs u_win{};
  if (has_ref_window_) {
    x_win = ref_states_;
    u_win = ref_inputs_;
  } else if (plan_count_ >= 2) {
    build_plan_window(solve_state, x_win, u_win);
  } else {
    StateVec unwrapped = unwrap_reference(solve_state, x_ref_);
    InputVec u_ff = stop_cmd;
    if constexpr (
        kIsUnicycleLike && !kHoverSafe && kHeadingIndex >= 0 &&
        static_cast<std::size_t>(kHeadingIndex) < kNx && kNx >= 3 && kNu >= 2) {
      const BlendedYaw blended = terminal_blended_yaw(solve_state, unwrapped);
      if (blended.active && blended.pos_err > std::max(0.055, params_.goal_pos_tol * 1.4)) {
        constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
        if (std::abs(blended.bearing_err) <= 0.95 || blended.pos_err >= 0.10) {
          unwrapped[h_idx] = blended.target_yaw;
          const double align_xy =
              (blended.pos_err < 0.35)
                  ? std::clamp((0.70 - std::abs(blended.bearing_err)) / 0.40, 0.0, 1.0)
                  : 1.0;
          unwrapped[0] = solve_state[0] + align_xy * (x_ref_[0] - solve_state[0]);
          unwrapped[1] = solve_state[1] + align_xy * (x_ref_[1] - solve_state[1]);
          if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
            unwrapped[3] = std::clamp(
                std::min(0.55, blended.pos_err / std::max(kDt * 3.5, 0.15)) * align_xy,
                kXMin[3],
                kXMax[3]);
            unwrapped[4] = std::clamp(2.0 * blended.bearing_err, kXMin[4], kXMax[4]);
            u_ff[0] = 0.0;
            u_ff[1] = 0.0;
          } else {
            u_ff[0] = std::clamp(
                std::min(0.55, blended.pos_err / std::max(kDt * 3.5, 0.15)) * align_xy,
                params_.u_min[0],
                params_.u_max[0]);
            u_ff[1] = std::clamp(2.0 * blended.bearing_err, params_.u_min[1], params_.u_max[1]);
          }
        }
      }
    }
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      x_win[k] = unwrapped;
    }
    for (std::size_t k = 0; k < kHorizon; ++k) {
      u_win[k] = u_ff;
    }
  }

  // 7. P0-12 context-scheduled Q softening / Rd boost + real-time solve + post-solve watchdog.
  double q_scale = 1.0;
  double rd_scale = 1.0;
  const double q_soft = std::clamp(params_.obstacle_q_soften, 0.1, 1.0);
  const double rd_boost = std::clamp(params_.curvature_rd_boost, 1.0, 5.0);
  if (q_soft < 1.0 - 1.0e-9 && cbf_obs_count_ > 0U) {
    if constexpr (kNx >= 2) {
      constexpr double kBand = 0.53;
      double min_gap = 1.0e9;
      for (std::size_t i = 0; i < cbf_obs_count_; ++i) {
        if (!cbf_obs_[i].active) {
          continue;
        }
        const double dx = solve_state[0] - cbf_obs_[i].cx;
        const double dy = solve_state[1] - cbf_obs_[i].cy;
        const double dist = std::hypot(dx, dy);
        double hull_r = cbf_hull_radius_m();
        if constexpr (kNx >= 3) {
          if (cbf_filter_.has_oriented_hull()) {
            const double nx_o = (dist > 1.0e-9) ? (dx / dist) : std::cos(solve_state[2]);
            const double ny_o = (dist > 1.0e-9) ? (dy / dist) : std::sin(solve_state[2]);
            hull_r = cbf_filter_.oriented_hull_radius(solve_state[2], nx_o, ny_o);
          }
        }
        const double gap = dist - (cbf_obs_[i].radius + hull_r);
        if (gap < min_gap) {
          min_gap = gap;
        }
      }
      if (min_gap < kBand) {
        const double prox = std::clamp((kBand - min_gap) / kBand, 0.0, 1.0);
        q_scale = 1.0 - (1.0 - q_soft) * prox;
      }
    }
  }
  if (rd_boost > 1.0 + 1.0e-9) {
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
      double dth = 0.0;
      if (kHorizon >= 1U) {
        dth = std::abs(wrap_angle(x_win[1][h_idx] - x_win[0][h_idx]));
      }
      if (has_last_ref_) {
        dth = std::max(dth, std::abs(wrap_angle(x_win[kHorizon][h_idx] - last_ref_state_[h_idx])));
      }
      const double turn_norm = std::clamp(dth / 0.25, 0.0, 1.0);
      if (turn_norm > 0.0) {
        const double rate_atten = std::min(1.0, 0.05 / std::max(0.05, kDt));
        rd_scale = 1.0 + (rd_boost - 1.0) * turn_norm * rate_atten;
      }
    }
  }
  last_ref_state_ = x_win[kHorizon];
  has_last_ref_ = true;
  last_q_scale_ = q_scale;
  last_rd_scale_ = rd_scale;

  if (sync_ocp_from_cbf_ && cbf_obs_count_ > kMaxOcpObstacles) {
    set_ocp_obstacles(cbf_obs_, cbf_obs_count_);
  }
  solver_.set_measured_speed(has_odom_twist_ ? last_odom_vx_ : 0.0);
  const SolveResult res = solver_.solve(
      solve_state, x_win, u_win, solve_prev, solve_bias, safe_A_, safe_b_, q_scale, rd_scale, alpha_terrain_);
  last_solve_s_ = res.solve_time_ms * 1.0e-3;

  const auto wd_after = watchdog_.evaluate(
      now_s + last_solve_s_, u_prev_, stop_cmd, params_.u_min, params_.u_max, kDuMin, kDuMax);
  if (!wd_after.ok) {
    reset_estimators();
    fallback_.clear_horizon();
    u_prev_ = all_finite_input(wd_after.command) ? wd_after.command : stop_cmd;
    u_plan_.fill(u_prev_);
    out.command = u_prev_;
    out.d_hat.fill(0.0);
    out.health.state = HealthState::ODOM_TIMEOUT;
    out.health.solve_ms = res.solve_time_ms;
    out.health.solver_status = res.status;
    out.health.fallback_used = false;
    out.health.odom_age_ms = std::isfinite(wd_after.age_s) ? (wd_after.age_s * 1000.0) : -1.0;
    out.health.fallback_count = fallback_.total_fallbacks();
    out.health.consecutive_fallbacks = fallback_.consecutive_fallbacks();
    out.health.solve_ms_p95 = compute_p95_ms();
    out.health.wcet_ms = wcet_ms_;
    out.health.reason = "odom_stale_post_solve";
    ++ticks_;
    return out;
  }

  record_solve_ms(res.solve_time_ms);

  const double overrun_limit_s =
      (params_.solve_overrun_s > 0.0) ? params_.solve_overrun_s : std::max(1.5 * period_s_, kDt);
  const bool overrun = last_solve_s_ > overrun_limit_s;
  const bool valid = res.success && all_finite_input(res.u0) && !overrun;

  HealthState h_state = HealthState::OK;
  const char* h_reason = "";
  bool stopped = false;
  InputVec command{};

  if (valid) {
    fallback_.update_valid(res.control_horizon);
    command = slew_toward(u_prev_, res.u0, params_.u_min, params_.u_max, kDuMin, kDuMax);
    out.prediction = res.state_prediction;
    out.has_prediction = res.has_prediction;
  } else {
    const char* reason = overrun ? "solver_overrun" : ((!res.kkt_ok && res.kkt_checked) ? "kkt_residual_exceeded" : "infeasible");
    const auto fb = fallback_.step_fallback(
        u_prev_, stop_cmd, params_.u_min, params_.u_max, kDuMin, kDuMax, params_.max_fallback_steps, reason);
    command = fb.command;
    h_state = fb.health_state;
    h_reason = reason;
    stopped = fb.stopped;
  }

  // Body Velocity ESO feedforward runs strictly BEFORE CBF safety filter,
  // rollover guard, scrub envelope, and final input saturation so ESO can never
  // push a CBF-stopped command back into an obstacle or violate scrub caps.
  if constexpr (kSupportsBodyVelocityEso && kNu >= 2) {
    if (enable_body_velocity_eso_ && !stopped) {
      const double v_span = std::max(std::abs(params_.u_min[0]), std::abs(params_.u_max[0]));
      const double w_span = std::max(std::abs(params_.u_min[1]), std::abs(params_.u_max[1]));
      double v_comp = body_eso_.d_v();
      double w_comp = body_eso_.d_omega();
      if constexpr (kIsIcrSkidSteer) {
        const double w_body_ref = (kIsIcrLagged && kNx >= 5)
                                      ? x_[4]
                                      : (command[1] / std::max(0.5, kTrackWidthFactor));
        const double drag_gain = 1.0 + kTurnDrag * w_body_ref * w_body_ref;
        v_comp = std::clamp(body_eso_.d_v() * drag_gain, -0.5 * v_span, 0.5 * v_span);
        const double chi_ff = std::max(0.5, icr_effective_chi(command[0], w_body_ref, alpha_terrain_));
        const double w_comp_lim = 0.5 * w_span;
        w_comp = std::clamp(body_eso_.d_omega() * chi_ff, -w_comp_lim, w_comp_lim);
      } else if constexpr (kIsAckermann && !kIsAckermannLagged) {
        // On 3-state Ackermann, body_eso_.d_omega() is yaw-rate disturbance [rad/s] while
        // command[1] is front-wheel steering angle delta [rad]; map via exact inverse Jacobian.
        const double v_eff = command[0];
        if (std::abs(v_eff) >= 0.15 && kWheelbase > 1.0e-6) {
          const double delta_c = std::clamp(command[1], -1.2, 1.2);
          const double cos_d = std::cos(delta_c);
          const double d_delta = body_eso_.d_omega() * kWheelbase *
                                 (1.0 + kUndersteerGradient * v_eff * v_eff) * (cos_d * cos_d) / v_eff;
          const double d_lim = 0.5 * w_span;
          w_comp = std::clamp(d_delta, -d_lim, d_lim);
        } else {
          w_comp = 0.0;
        }
      }
      command[0] = std::clamp(command[0] - v_comp, params_.u_min[0], params_.u_max[0]);
      command[1] = std::clamp(command[1] - w_comp, params_.u_min[1], params_.u_max[1]);
    }
  }
  if (enable_slope_compensation_ && kIsAccelInputDiffDrive && kNu >= 1 && !stopped) {
    command[0] = std::clamp(command[0] - 9.81 * std::sin(pitch_rad_), params_.u_min[0], params_.u_max[0]);
  }

  if (params_.enable_cbf_safety_filter && cbf_obs_count_ > 0U && !stopped) {
    if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
      const bool use_rect_hull = cbf_filter_.has_oriented_hull();
      double extra_margin =
          (use_rect_hull ? 0.0 : cbf_hull_radius_m()) +
          std::max(0.0, params_.cbf_extra_margin_m) +
          (params_.enable_conformal_tube ? conformal_tube_.pad_m() : 0.0);
      if (enable_braking_margin_) {
        const double yaw = x_[2];
        double speed = 0.0;
        if constexpr (kNx >= 5) {
          speed = x_[3];
        } else {
          const double meas_v = has_odom_twist_ ? last_odom_vx_ : 0.0;
          speed = std::max(std::max(0.0, meas_v), std::abs(command[0]));
        }
        const double vx = speed * std::cos(yaw);
        const double vy = speed * std::sin(yaw);
        const double pitch = enable_slope_compensation_ ? pitch_rad_ : 0.0;
        const double a_brake = std::max(0.4, max_brake_decel_mps2_ - 9.81 * std::sin(-pitch));
        double brake_margin = 0.0;
        for (std::size_t i = 0; i < cbf_obs_count_; ++i) {
          if (!cbf_obs_[i].active) {
            continue;
          }
          const double dx = x_[0] - cbf_obs_[i].cx;
          const double dy = x_[1] - cbf_obs_[i].cy;
          const double dist = std::hypot(dx, dy);
          const double nx_ = dist > 1.0e-6 ? dx / dist : 1.0;
          const double ny_ = dist > 1.0e-6 ? dy / dist : 0.0;
          const double v_toward = std::max(0.0, -((vx - cbf_obs_[i].vx) * nx_ + (vy - cbf_obs_[i].vy) * ny_));
          brake_margin = std::max(brake_margin, (v_toward * v_toward) / (2.0 * a_brake) + v_toward * braking_delay_s_);
        }
        extra_margin += brake_margin;
      }
      last_cbf_extra_margin_m_ = extra_margin;
      CompositeCbfFilter live_cbf = cbf_filter_;
      if constexpr (kIsIcrSkidSteer) {
        const double v_cbf = (kIsIcrLagged && kNx >= 5) ? x_[3] : command[0];
        const double w_cbf = (kIsIcrLagged && kNx >= 5) ? x_[4] : (command[1] / std::max(0.5, kTrackWidthFactor));
        live_cbf.track_width_factor = icr_effective_chi(v_cbf, w_cbf, alpha_terrain_);
        live_cbf.slip = icr_effective_slip(v_cbf, w_cbf);
      }
      if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
        const double dt_c = std::max(kDt, 1.0e-4);
        double v_lo = std::max(live_x_min_[3], x_[3] + params_.u_min[0] * dt_c);
        double v_hi = std::min(live_x_max_[3], x_[3] + params_.u_max[0] * dt_c);
        if (v_lo > v_hi) {
          v_lo = live_x_min_[3];
          v_hi = live_x_max_[3];
        }
        double w_lo = std::max(live_x_min_[4], x_[4] + params_.u_min[1] * dt_c);
        double w_hi = std::min(live_x_max_[4], x_[4] + params_.u_max[1] * dt_c);
        if (w_lo > w_hi) {
          w_lo = live_x_min_[4];
          w_hi = live_x_max_[4];
        }
        live_cbf.u_min = {v_lo, w_lo};
        live_cbf.u_max = {v_hi, w_hi};
        const double v_nom =
            (out.has_prediction && std::isfinite(out.prediction[1][3]))
                ? out.prediction[1][3]
                : (x_[3] + command[0] * dt_c);
        const double w_nom =
            (out.has_prediction && std::isfinite(out.prediction[1][4]))
                ? out.prediction[1][4]
                : (x_[4] + command[1] * dt_c);
        last_cbf_result_ = live_cbf.filter(
            x_[0], x_[1], x_[2], {v_nom, w_nom}, cbf_obs_, cbf_obs_count_, extra_margin);
        if (last_cbf_result_.intervened) {
          command[0] = std::clamp((last_cbf_result_.u_safe[0] - x_[3]) / dt_c, params_.u_min[0], params_.u_max[0]);
          command[1] = std::clamp((last_cbf_result_.u_safe[1] - x_[4]) / dt_c, params_.u_min[1], params_.u_max[1]);
          if (out.has_prediction) {
            out.prediction[1][3] = last_cbf_result_.u_safe[0];
            out.prediction[1][4] = last_cbf_result_.u_safe[1];
          }
        }
      } else {
        live_cbf.u_min = {params_.u_min[0], params_.u_min[1]};
        live_cbf.u_max = {params_.u_max[0], params_.u_max[1]};
        last_cbf_result_ = live_cbf.filter(
            x_[0], x_[1], x_[2], {command[0], command[1]}, cbf_obs_, cbf_obs_count_, extra_margin);
        if (last_cbf_result_.intervened) {
          command[0] = last_cbf_result_.u_safe[0];
          command[1] = last_cbf_result_.u_safe[1];
        }
      }
    }
  }

  if (enable_actuator_deadband_ && !stopped && !last_cbf_result_.intervened) {
    const double floor_eps = std::max(0.0, params_.deadband_noise_floor);
    for (std::size_t i = 0; i < kNu; ++i) {
      const double band = std::abs(u_deadband_[i]);
      if (band > 0.0 && std::abs(command[i]) > floor_eps && std::abs(command[i]) < band) {
        command[i] = std::copysign(band, command[i]);
      }
    }
  }
  if constexpr ((kIsUnicycleLike || kIsAckermann) && kNu >= 2) {
    if ((enable_rollover_cap_ || enable_scrub_envelope_) && !stopped) {
      const double speed = (kNx >= 5) ? x_[3] : command[0];
      if constexpr (kIsAckermann) {
        if (enable_rollover_cap_ && std::abs(speed) > 1.0e-3 && kWheelbase > 1.0e-6) {
          const double roll = enable_slope_compensation_ ? roll_rad_ : 0.0;
          const double a_y = std::max(0.4, max_lateral_accel_mps2_ - 9.81 * std::abs(std::sin(roll)));
          const double v2 = speed * speed;
          const double tan_lim = a_y * kWheelbase * (1.0 + kUndersteerGradient * v2) / v2;
          const double delta_lim = std::atan(std::max(0.0, tan_lim));
          command[1] = std::clamp(command[1], -delta_lim, delta_lim);
        }
      } else if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
        const double dt_c = std::max(kDt, 1.0e-4);
        double w_next = x_[4] + command[1] * dt_c;
        if (enable_rollover_cap_ && std::abs(speed) > 1.0e-6) {
          const double roll = enable_slope_compensation_ ? roll_rad_ : 0.0;
          const double a_y = std::max(0.4, max_lateral_accel_mps2_ - 9.81 * std::abs(std::sin(roll)));
          const double lim = a_y / std::abs(speed);
          w_next = std::clamp(w_next, -lim, lim);
        }
        if (enable_scrub_envelope_) {
          const double cap = std::abs(max_spot_turn_radps_) + scrub_speed_gain_ * std::abs(speed);
          w_next = std::clamp(w_next, -cap, cap);
        }
        command[1] = std::clamp((w_next - x_[4]) / dt_c, params_.u_min[1], params_.u_max[1]);
      } else {
        double yaw_rate = command[1];
        if (enable_rollover_cap_ && std::abs(speed) > 1.0e-6) {
          const double roll = enable_slope_compensation_ ? roll_rad_ : 0.0;
          const double a_y = std::max(0.4, max_lateral_accel_mps2_ - 9.81 * std::abs(std::sin(roll)));
          const double lim = a_y / std::abs(speed);
          yaw_rate = std::clamp(yaw_rate, -lim, lim);
        }
        if (enable_scrub_envelope_) {
          const double cap = std::abs(max_spot_turn_radps_) + scrub_speed_gain_ * std::abs(speed);
          yaw_rate = std::clamp(yaw_rate, -cap, cap);
        }
        command[1] = yaw_rate;
      }
    }
  }
  for (std::size_t i = 0; i < kNu; ++i) {
    if (std::isfinite(command[i])) {
      command[i] = std::clamp(command[i], params_.u_min[i], params_.u_max[i]);
    }
  }

  u_prev_ = all_finite_input(command) ? command : stop_cmd;
  if (valid) {
    u_plan_[0] = u_prev_;
    for (std::size_t k = 1; k < kPlanControlStages; ++k) {
      const ControlVec& uk = res.control_horizon[k];
      u_plan_[k] = all_finite_input(uk) ? uk : u_plan_[k - 1];
    }
  } else {
    u_plan_.fill(u_prev_);
  }
  if (offset_.active()) {
    const InputVec applied = offset_.oldest_delayed(u_prev_);
    offset_.push(x_, applied, u_prev_);
  }
  if (params_.enable_conformal_tube && !stopped) {
    conformal_prev_state_ = x_;
    conformal_prev_u_ = offset_.active() ? offset_.oldest_delayed(u_prev_) : u_prev_;
    has_conformal_prev_ = true;
  }
  if (stopped) {
    reset_estimators();
  } else if constexpr (kSupportsBodyVelocityEso && kNu >= 2) {
    if (enable_body_velocity_eso_) {
      eso_prev_v_cmd_ = u_prev_[0];
      eso_prev_w_cmd_ = u_prev_[1];
      eso_has_prev_ = true;
      eso_prev_pose_ = x_;
      eso_has_pose_ = true;
    }
  }
  if (std::isfinite(now_s)) {
    has_last_timer_ = true;
    last_timer_s_ = now_s;
    if (enable_command_ring_) {
      cmd_hist_t_[cmd_hist_head_] = now_s;
      cmd_hist_u_[cmd_hist_head_] = u_prev_;
      cmd_hist_head_ = (cmd_hist_head_ + 1) % kCmdHistorySize;
      cmd_hist_count_ = std::min(kCmdHistorySize, cmd_hist_count_ + 1);
    }
  }

  out.command = u_prev_;
  out.d_hat = solve_bias;
  out.health.state = h_state;
  out.health.solve_ms = res.solve_time_ms;
  out.health.solve_ms_p95 = compute_p95_ms();
  out.health.wcet_ms = wcet_ms_;
  out.health.odom_age_ms = wd.age_s * 1000.0;
  out.health.stamp_age_ms = stamp_age_s * 1000.0;
  out.health.cbf_intervened = last_cbf_result_.intervened;
  out.health.cbf_feasible = last_cbf_result_.feasible;
  out.health.cbf_slack = last_cbf_result_.slack;
  out.health.conformal_pad_m = params_.enable_conformal_tube ? conformal_tube_.pad_m() : 0.0;
  out.health.alpha_terrain = alpha_terrain_;
  out.health.terrain_adaptation_active = terrain_adapter_.enabled();
  out.health.fallback_count = fallback_.total_fallbacks();
  out.health.consecutive_fallbacks = fallback_.consecutive_fallbacks();
  out.health.solver_status = res.status;
  out.health.fallback_used = !valid;
  out.health.zoro_prop_us = res.zoro_prop_us;
  out.health.seeder_us = res.seeder_us;
  out.health.feedback_ms = res.feedback_ms;
  out.health.obs_beta_early_0 = res.obs_beta_early_0;
  out.health.obs_beta_early_1 = res.obs_beta_early_1;
  out.health.obs_slack_peak = res.obs_slack_peak;
  out.health.kkt_res_stat = res.kkt_res_stat;
  out.health.kkt_res_eq = res.kkt_res_eq;
  out.health.kkt_res_ineq = res.kkt_res_ineq;
  out.health.kkt_res_comp = res.kkt_res_comp;
  out.health.kkt_max_inf_norm = res.kkt_max_inf_norm;
  out.health.reason = h_reason;
  out.safety.heartbeat_seq = heartbeat_seq_;
  std::uint32_t faults = 0;
  if (h_state == HealthState::ODOM_TIMEOUT) {
    faults |= kFaultOdomStale;
  }
  if (res.kkt_checked && !res.kkt_ok) {
    faults |= kFaultKktExceeded;
  }
  const double overrun_limit_ms = overrun_limit_s * 1000.0;
  if (overrun || (res.solve_time_ms > overrun_limit_ms && overrun_limit_ms > 0.0)) {
    faults |= kFaultSolveOverrun;
  }
  if (estop_latched_) {
    faults |= kFaultEstopLatched;
  }
  if (tilt_latched_) {
    faults |= kFaultTiltExceeded;
  }
  out.safety.fault_mask = faults;
  out.safety.safe_to_actuate = faults == 0 && h_state == HealthState::OK;
  ++ticks_;
  return out;
}

}  // namespace autotunempc
