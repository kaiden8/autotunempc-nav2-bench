// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_CONTROLLER_ENGINE_HPP_
#define AUTOTUNEMPC_CORE_CONTROLLER_ENGINE_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "autotunempc_core/field_guards.hpp"
#include "autotunempc_core/observer.hpp"
#include "autotunempc_core/safety_filter.hpp"
#include "autotunempc_core/solver_adapter.hpp"
#include "autotunempc_core/terrain_adapter.hpp"
#include "autotunempc_core/types.hpp"

namespace autotunempc {

class ControllerEngine {
 public:
  ControllerEngine() noexcept = default;

  bool configure(const ControllerParams& params) noexcept;
  void cleanup() noexcept;

  bool on_odom(
      double now_s,
      double header_stamp_s,
      bool has_nonzero_stamp,
      const StateVec& pose,
      const std::array<double, 3>& twist,
      bool has_twist) noexcept;

  void update_auxiliary_state(const StateVec& s) noexcept;
  void on_imu_sample(double omega_z, double a_z_mps2, bool has_omega = true) noexcept;
  void on_imu_tilt_sample(
      double ax_mps2,
      double ay_mps2,
      double az_mps2,
      double gx_radps = 0.0,
      double gy_radps = 0.0,
      double dt_s = kDt) noexcept;
  void set_filtered_tilt(double pitch_rad, double roll_rad) noexcept;
  void set_tilt_auto_clear_on_level(bool enable) noexcept;
  void set_alpha_terrain(double alpha_terrain) noexcept;
  double alpha_terrain() const noexcept { return alpha_terrain_; }
  const TerrainIcrAdapter& terrain_adapter() const noexcept { return terrain_adapter_; }

  static constexpr std::size_t kMaxPlanPoses = 512;
  static constexpr std::size_t kPlanControlStages =
      (kHorizon == 0U) ? 1U : ((kHorizon < 5U) ? kHorizon : 5U);

  void set_goal(const StateVec& goal) noexcept;
  void set_plan(const StateVec* poses, std::size_t count) noexcept;
  void clear_plan() noexcept;
  void set_reference_window(const HorizonStates& states, const HorizonInputs& inputs) noexcept;
  void clear_reference_window() noexcept;
  void set_plan_ok(bool plan_ok) noexcept;
  void set_corridors(const CorridorA& safe_A, const CorridorB& safe_b) noexcept;
  void clear_corridors() noexcept;
  void set_live_input_bounds(const InputVec& lo, const InputVec& hi) noexcept;
  void set_kkt_limits(bool enable, double eq_tol, double ineq_tol, double stat_tol, double comp_tol) noexcept;
  void set_live_state_bounds(const StateVec& lo, const StateVec& hi) noexcept;
  void set_applied_control(const ControlVec& u_applied) noexcept;
  void set_cbf_obstacles(
      const std::array<CbfObstacle, kMaxCbfObstacles>& obs,
      std::size_t count,
      bool sync_ocp = true) noexcept;
  void clear_cbf_obstacles() noexcept;
  void set_ocp_obstacles(const std::array<CbfObstacle, kMaxCbfObstacles>& obs, std::size_t count) noexcept;
  void clear_ocp_obstacles() noexcept;
  const std::array<CbfObstacle, kMaxCbfObstacles>& cbf_obstacles() const noexcept { return cbf_obs_; }
  std::size_t cbf_obstacle_count() const noexcept { return cbf_obs_count_; }
  double retry_budget_ms() const noexcept { return solver_.retry_budget_ms(); }
  void set_backoff_mode(int mode, double flat_pad_m) noexcept;
  void set_zoro_gains(double kappa, double p0_scale) noexcept;
  void set_zoro_ood_coupling(bool enable, double process_noise_ood = 2.0e-4) noexcept;
  void set_rti_split(bool enable) noexcept;
  void set_homotopy_seed(bool enable) noexcept;
  void set_braking_margin(bool enable, double max_brake_decel_mps2, double braking_delay_s) noexcept;
  void set_slope(double pitch_rad, double roll_rad, bool enable_slope_compensation) noexcept;
  void set_rollover_cap(bool enable, double max_lateral_accel_mps2) noexcept;
  void set_scrub_envelope(bool enable, double max_spot_turn_radps, double scrub_speed_gain) noexcept;
  void set_command_ring(bool enable, double actuation_delay_s) noexcept;
  void set_actuator_deadband(bool enable, const InputVec& deadband) noexcept;
  void set_deadband_noise_floor(double noise_floor) noexcept;
  void set_robot_radius(double robot_radius_m) noexcept;
  void set_hull_dimensions(double half_len_m, double half_wid_m) noexcept;
  void set_cbf_extra_margin(double extra_margin_m) noexcept;
  void set_cbf_tuning(double lookahead_m, double weight_v, double weight_omega) noexcept;
  void set_external_estop(bool asserted) noexcept;
  bool clear_estop() noexcept;
  void clear_tilt_fault() noexcept;
  void set_max_tilt_rad(double max_tilt_rad) noexcept;
  void set_tilt_guard_params(
      double max_tilt_rad,
      double sustain_s = 0.30,
      int min_sustain_ticks = 6,
      double accel_norm_tol_mps2 = 2.5,
      double lpf_tau_s = 0.05) noexcept;
  void set_tilt_imu_guard(bool enable, double timeout_s = 0.5) noexcept;
  void note_tilt_imu_ok(double stamp_s, double pitch_rad, double roll_rad) noexcept;
  void note_tilt_imu_fault(const char* reason) noexcept;
  const char* tilt_fault_reason() const noexcept { return tilt_fault_reason_; }
  double pitch_rad() const noexcept { return pitch_rad_; }
  double roll_rad() const noexcept { return roll_rad_; }
  bool tilt_latched() const noexcept { return tilt_latched_; }
  int tilt_exceed_ticks() const noexcept { return tilt_exceed_ticks_; }
  void set_body_velocity_eso(bool enable) noexcept;
  void set_goal_tolerances(
      double pos_tol_m,
      double yaw_tol_rad,
      bool ignore_goal_yaw = false,
      double reengage_factor = -1.0) noexcept;
  void set_enable_goal_latch(bool enable) noexcept;
  double goal_pos_tol() const noexcept { return params_.goal_pos_tol; }
  double goal_yaw_tol() const noexcept { return params_.goal_yaw_tol; }
  double goal_reengage_factor() const noexcept { return params_.goal_reengage_factor; }
  bool ignore_goal_yaw() const noexcept { return params_.ignore_goal_yaw; }
  double robot_radius_m() const noexcept { return params_.robot_radius_m; }
  double hull_half_len_m() const noexcept { return params_.hull_half_len_m; }
  double hull_half_wid_m() const noexcept { return params_.hull_half_wid_m; }
  bool has_oriented_hull() const noexcept { return cbf_filter_.has_oriented_hull(); }
  double cbf_hull_radius_m() const noexcept {
    if (std::isfinite(params_.inscribed_radius_m) && params_.inscribed_radius_m > 0.0) {
      return params_.inscribed_radius_m;
    }
    return std::max(0.0, params_.robot_radius_m);
  }
  double cbf_lookahead_m() const noexcept { return cbf_filter_.lookahead_m; }
  const std::array<double, 2>& cbf_weights() const noexcept { return cbf_filter_.weights; }
  double deadband_noise_floor() const noexcept { return params_.deadband_noise_floor; }
  const std::array<double, kMaxOcpObstacles * 5>& ocp_obstacles() const noexcept { return solver_.ocp_obstacles(); }
  double ocp_obstacle_clearance_base_m() const noexcept { return solver_.ocp_obstacle_clearance_base_m(); }
  const StateVec& solver_state_min() const noexcept { return solver_.state_min(); }
  const StateVec& solver_state_max() const noexcept { return solver_.state_max(); }
  void compute_reachable_stage_state_bounds(
      const StateVec& x0,
      const InputVec& u_prev,
      const StateVec& state_bias,
      std::array<StateVec, kHorizon + 1>& lbx_out,
      std::array<StateVec, kHorizon + 1>& ubx_out) const noexcept {
    solver_.compute_reachable_stage_state_bounds(x0, u_prev, state_bias, alpha_terrain_, lbx_out, ubx_out);
  }
  double last_plan_s() const noexcept { return last_plan_s_; }
  double period_s() const noexcept { return period_s_; }
  double last_cbf_extra_margin_m() const noexcept { return last_cbf_extra_margin_m_; }
  double body_eso_dv() const noexcept { return body_eso_.d_v(); }
  double body_eso_domega() const noexcept { return body_eso_.d_omega(); }
  double body_eso_dlat() const noexcept { return body_eso_.d_lat(); }

  // Real-time deterministic step: ZERO heap allocation guaranteed after configure().
  StepOutput step(double now_s) noexcept;
  StepOutput step(double now_s, double pitch_rad, double roll_rad) noexcept;

  InputVec stop_command() const noexcept { return safe_stop_command(); }
  const StateVec& state() const noexcept { return x_; }
  const StateVec& goal() const noexcept { return x_ref_; }
  const InputVec& last_command() const noexcept { return u_prev_; }
  const InputVec& live_u_min() const noexcept { return params_.u_min; }
  const InputVec& live_u_max() const noexcept { return params_.u_max; }
  const StateVec& live_x_min() const noexcept { return live_x_min_; }
  const StateVec& live_x_max() const noexcept { return live_x_max_; }
  ControlVec predicted_control(int stage) const noexcept;
  const OdomWatchdog& watchdog() const noexcept { return watchdog_; }
  const ShiftedHorizonFallback& fallback() const noexcept { return fallback_; }
  const OffsetFreePredictor& observer() const noexcept { return offset_; }
  const ConformalTubeCalibrator& conformal_tube() const noexcept { return conformal_tube_; }
  const CbfResult& last_cbf_result() const noexcept { return last_cbf_result_; }
  const char* base_frame() const noexcept { return params_.base_frame(); }
  double last_odom_dt_s() const noexcept { return last_odom_dt_s_; }
  double last_stamp_age_s() const noexcept { return last_stamp_age_s_; }
  double last_q_scale() const noexcept { return last_q_scale_; }
  double last_rd_scale() const noexcept { return last_rd_scale_; }
  const char* backend_name() const noexcept { return solver_.backend_name(); }

 private:
  struct BlendedYaw {
    bool active{false};
    double target_yaw{0.0};
    double bearing_err{0.0};
    double pos_err{0.0};
  };

  StateVec terminal_reference() const noexcept;
  BlendedYaw terminal_blended_yaw(const StateVec& state0, const StateVec& terminal) const noexcept;
  void build_plan_window(const StateVec& state0, HorizonStates& x_win, HorizonInputs& u_win) const noexcept;
  void record_solve_ms(double ms) noexcept;
  double compute_p95_ms() const noexcept;
  void reset_estimators() noexcept;

  ControllerParams params_{};
  double period_s_{kDt};
  SolverAdapter solver_{};
  OdomWatchdog watchdog_{};
  ShiftedHorizonFallback fallback_{};
  OffsetFreePredictor offset_{};
  TerrainIcrAdapter terrain_adapter_{};
  double alpha_terrain_{1.0};
  double last_odom_vx_{0.0};
  double last_odom_wz_{0.0};
  bool has_odom_twist_{false};
  double last_imu_wz_{0.0};
  double last_imu_az_{9.81};
  bool has_imu_omega_{false};
  bool has_imu_az_{false};
  CompositeCbfFilter cbf_filter_{};
  ConformalTubeCalibrator conformal_tube_{};
  std::array<CbfObstacle, kMaxCbfObstacles> cbf_obs_{};
  std::size_t cbf_obs_count_{0};
  bool sync_ocp_from_cbf_{true};
  CbfResult last_cbf_result_{};
  double last_cbf_extra_margin_m_{0.0};
  bool has_conformal_prev_{false};
  StateVec conformal_prev_state_{};
  InputVec conformal_prev_u_{};
  double pending_odom_dt_s_{0.0};
  double last_odom_dt_s_{0.0};
  double last_stamp_age_s_{0.0};
  double last_odom_stamp_s_{0.0};
  bool enable_braking_margin_{false};
  double max_brake_decel_mps2_{2.5};
  double braking_delay_s_{0.08};
  double pitch_rad_{0.0};
  double roll_rad_{0.0};
  bool enable_slope_compensation_{false};
  bool enable_rollover_cap_{false};
  double max_lateral_accel_mps2_{3.0};
  bool enable_scrub_envelope_{false};
  double max_spot_turn_radps_{0.8};
  double scrub_speed_gain_{0.4};
  bool enable_command_ring_{false};
  double actuation_delay_s_{0.0};
  bool enable_actuator_deadband_{false};
  InputVec u_deadband_{};
  bool estop_latched_{false};
  bool tilt_latched_{false};
  bool tilt_imu_required_{false};
  bool tilt_imu_seen_{false};
  bool tilt_imu_ok_{false};
  double tilt_imu_timeout_s_{0.5};
  double tilt_imu_stamp_s_{0.0};
  double tilt_imu_sample_pitch_rad_{0.0};
  double tilt_imu_sample_roll_rad_{0.0};
  double tilt_fault_stamp_s_{0.0};
  const char* tilt_fault_reason_{"tilt_exceeded"};
  bool tilt_auto_clear_on_level_{false};
  double max_tilt_rad_{0.45};
  double tilt_sustain_s_{0.30};
  int tilt_min_sustain_ticks_{6};
  double tilt_accel_norm_tol_mps2_{2.5};
  double tilt_lpf_tau_s_{0.05};
  int tilt_exceed_ticks_{0};
  double tilt_exceed_s_{0.0};
  double tilt_level_s_{0.0};
  bool has_last_tilt_step_s_{false};
  double last_tilt_step_s_{0.0};
  bool enable_body_velocity_eso_{false};
  BodyVelocityEso body_eso_{};
  bool eso_has_prev_{false};
  double eso_prev_v_cmd_{0.0};
  double eso_prev_w_cmd_{0.0};
  bool eso_has_pose_{false};
  StateVec eso_prev_pose_{};
  std::uint32_t heartbeat_seq_{0};
  static constexpr std::size_t kCmdHistorySize = 32;
  std::array<double, kCmdHistorySize> cmd_hist_t_{};
  std::array<InputVec, kCmdHistorySize> cmd_hist_u_{};
  std::size_t cmd_hist_count_{0};
  std::size_t cmd_hist_head_{0};
  double last_q_scale_{1.0};
  double last_rd_scale_{1.0};
  bool has_last_ref_{false};
  StateVec last_ref_state_{};

  StateVec x_{kX0};
  StateVec x_ref_{kXRef};
  StateVec live_x_min_{kXMin};
  StateVec live_x_max_{kXMax};
  InputVec u_prev_{kUPrev};
  std::array<ControlVec, kPlanControlStages> u_plan_{};
  std::array<StateVec, kMaxPlanPoses> plan_poses_{};
  std::size_t plan_count_{0};
  mutable bool has_last_plan_s_{false};
  mutable double last_plan_s_{0.0};
  HorizonStates ref_states_{};
  HorizonInputs ref_inputs_{};
  bool has_ref_window_{false};
  CorridorA safe_A_{};
  CorridorB safe_b_{};

  bool plan_ok_{true};
  bool goal_latched_{false};
  bool has_last_timer_{false};
  double last_timer_s_{0.0};
  double last_solve_s_{0.0};
  std::uint64_t ticks_{0};

  static constexpr std::size_t kWindowSize = 64;
  std::array<double, kWindowSize> solve_window_{};
  std::size_t solve_window_count_{0};
  std::size_t solve_window_head_{0};
  double wcet_ms_{0.0};
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_CONTROLLER_ENGINE_HPP_
