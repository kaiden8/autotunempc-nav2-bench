// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_SOLVER_ADAPTER_HPP_
#define AUTOTUNEMPC_CORE_SOLVER_ADAPTER_HPP_

#include <algorithm>
#include <array>

#include "autotunempc_core/types.hpp"

#ifdef AUTOTUNEMPC_USE_ACADOS
extern "C" {
#include "acados_solver_exported_mpc.h"
}
#endif

namespace autotunempc {

class SolverAdapter {
 public:
  SolverAdapter() noexcept = default;
  ~SolverAdapter() noexcept;

  SolverAdapter(const SolverAdapter&) = delete;
  SolverAdapter& operator=(const SolverAdapter&) = delete;

  bool configure() noexcept;
  void cleanup() noexcept;
  void reset_warm_start() noexcept;
  void update_input_bounds(const InputVec& lo, const InputVec& hi) noexcept;
  void update_state_bounds(const StateVec& lo, const StateVec& hi) noexcept;
  void set_retry_budget_ms(double budget_ms) noexcept;
  double retry_budget_ms() const noexcept { return retry_budget_ms_; }
  const StateVec& state_min() const noexcept { return x_min_; }
  const StateVec& state_max() const noexcept { return x_max_; }
  void compute_reachable_stage_state_bounds(
      const StateVec& x0,
      const InputVec& u_prev,
      const StateVec& state_bias,
      double alpha_terrain,
      std::array<StateVec, kHorizon + 1>& lbx_out,
      std::array<StateVec, kHorizon + 1>& ubx_out) const noexcept;
  void set_kkt_limits(bool enable, double eq_tol, double ineq_tol, double stat_tol, double comp_tol) noexcept;
  void set_ocp_obstacles(const double* obs_xyr, std::size_t count) noexcept;
  void set_obstacle_margins(double robot_radius_m, double extra_margin_m) noexcept;
  const std::array<double, kMaxOcpObstacles * 5>& ocp_obstacles() const noexcept { return ocp_obs_; }
  double ocp_obstacle_clearance_base_m() const noexcept { return robot_radius_m_ + cbf_extra_margin_m_; }
#ifdef AUTOTUNEMPC_USE_ACADOS
  void predicted_obstacle(
      std::size_t obs,
      std::size_t stage,
      double& ox,
      double& oy,
      double& vx,
      double& vy,
      double& radius) const noexcept;
#endif
  void set_backoff_mode(int mode, double flat_pad_m) noexcept;
  void set_zoro_gains(double kappa, double p0_scale) noexcept;
  void set_zoro_ood_coupling(bool enable, double process_noise_ood) noexcept;
  void set_rti_split(bool enable) noexcept;
  void set_homotopy_seed(bool enable) noexcept;
  void set_braking_margin(bool enable, double max_brake_decel_mps2, double braking_delay_s) noexcept;
  void set_measured_speed(double vx_mps) noexcept;
  void set_slope(double pitch_rad, double roll_rad, bool enable_slope_compensation) noexcept;
#ifdef AUTOTUNEMPC_USE_ACADOS
  void apply_ocp_obstacle_bounds(
      const StateVec& x0,
      const HorizonStates& x_ref_window,
      const HorizonInputs& u_ref_window,
      ocp_nlp_config* cfg,
      ocp_nlp_dims* dims,
      ocp_nlp_in* in,
      ocp_nlp_out* nlp_out) noexcept;
  bool seed_homotopy_if_needed(
      const StateVec& x0,
      const HorizonStates& x_ref_window,
      const InputVec& u_prev,
      double alpha_terrain = 1.0) noexcept;
#endif

  SolveResult solve(
      const StateVec& x0,
      const HorizonStates& x_ref_window,
      const HorizonInputs& u_ref_window,
      const InputVec& u_prev,
      const StateVec& state_bias,
      const CorridorA& safe_A,
      const CorridorB& safe_b,
      double q_scale = 1.0,
      double rd_scale = 1.0,
      double alpha_terrain = 1.0) noexcept;

  const char* backend_name() const noexcept;

 private:
  bool configured_{false};
  bool warm_seeded_{false};
  int consec_warm_carry_{0};
  bool kkt_check_enabled_{true};
  double kkt_eq_tol_{5.0e-2};
  double kkt_cold_eq_tol_{kDefaultKktColdEqTol};
  double kkt_ineq_tol_{1.0e-2};
  double kkt_stat_tol_{1.0e2};
  double kkt_comp_tol_{1.0e2};
  InputVec u_min_{kUMin};
  InputVec u_max_{kUMax};
  StateVec x_min_{kXMin};
  StateVec x_max_{kXMax};
  double retry_budget_ms_{std::min(12.0, 0.25 * kDt * 1000.0)};
  std::array<double, kMaxOcpObstacles * 5> ocp_obs_{};
  double robot_radius_m_{kDefaultRobotRadiusM};
  double cbf_extra_margin_m_{kDefaultCbfExtraMarginM};

#ifdef AUTOTUNEMPC_USE_ACADOS
  exported_mpc_solver_capsule* capsule_{nullptr};
  std::array<double, kNx + kNu> x_aug_buf_{};
  std::array<double, kNyAcados> yref_buf_{};
  std::array<double, kNyEAcados> yref_e_buf_{};
  std::array<double, kNpAcados> p_stage_buf_{};
  std::array<double, kNyAcados * kNyAcados> w_base_buf_{};
  std::array<double, kNyAcados * kNyAcados> w_stage_buf_{};
  bool w_base_loaded_{false};
  bool w_scaled_active_{false};
  std::array<std::array<double, kNx + kNu>, kHorizon + 1> warm_x_{};
  HorizonInputs warm_u_{};
  std::array<double, kNhStage> lh_buf_{};
  std::array<double, kNhStage> uh_buf_{};
  int backoff_mode_{0};
  double flat_pad_m_{0.15};
  double zoro_prop_us_{0.0};
  double zoro_kappa_{3.0};
  double zoro_p0_scale_{1.0};
  bool zoro_ood_coupling_{false};
  double zoro_qw_ood_{2.0e-4};
  bool rti_split_{false};
  bool homotopy_seed_{true};
  bool enable_braking_margin_{false};
  double max_brake_decel_mps2_{2.5};
  double braking_delay_s_{0.08};
  double measured_speed_mps_{0.0};
  double pitch_rad_{0.0};
  double roll_rad_{0.0};
  bool enable_slope_compensation_{false};
  bool rti_prep_ready_{false};
  bool stage_bounds_widened_{false};
  double last_goal_dist_{-1.0};
  double last_seeder_us_{0.0};
  double last_feedback_ms_{0.0};
  double last_beta_early_[4]{};
  double last_slack_peak_{0.0};
  double obs_lh_[9][4]{};
#endif
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_SOLVER_ADAPTER_HPP_
