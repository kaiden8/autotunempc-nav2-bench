// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include "autotunempc_core/solver_adapter.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include "autotunempc_core/residual_model.hpp"

#include "autotunempc_core/field_guards.hpp"
#include "autotunempc_core/observer.hpp"

#ifndef AUTOTUNEMPC_USE_ACADOS
extern "C" {
#include "mpc_bundle.h"
}
#endif

namespace autotunempc {

SolverAdapter::~SolverAdapter() noexcept {
  cleanup();
}

const char* SolverAdapter::backend_name() const noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  return "acados_sqp_rti";
#else
  return "c99_fallback";
#endif
}

bool SolverAdapter::configure() noexcept {
  cleanup();
  u_min_ = kUMin;
  u_max_ = kUMax;
  x_min_ = kXMin;
  x_max_ = kXMax;
  for (std::size_t i = 0; i < kNx; ++i) {
    const bool is_heading =
        (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx &&
         i == static_cast<std::size_t>(kHeadingIndex));
    const bool is_world_xy = (kUnboundedWorldXY && kNx >= 2 && i < 2U);
    if (is_heading || is_world_xy) {
      x_min_[i] = -1.0e6;
      x_max_[i] = 1.0e6;
    }
  }
  warm_seeded_ = false;
  set_ocp_obstacles(nullptr, 0);
#ifdef AUTOTUNEMPC_USE_ACADOS
  stage_bounds_widened_ = false;
  capsule_ = exported_mpc_acados_create_capsule();
  if (capsule_ == nullptr) {
    return false;
  }
  const int status = exported_mpc_acados_create(capsule_);
  if (status != 0) {
    exported_mpc_acados_free_capsule(capsule_);
    capsule_ = nullptr;
    return false;
  }
  ocp_nlp_config* cfg = exported_mpc_acados_get_nlp_config(capsule_);
  ocp_nlp_dims* dims = exported_mpc_acados_get_nlp_dims(capsule_);
  ocp_nlp_in* in = exported_mpc_acados_get_nlp_in(capsule_);
  double unit_scale = 1.0;
  for (std::size_t stage = 0; stage <= kHorizon; ++stage) {
    ocp_nlp_cost_model_set(cfg, dims, in, static_cast<int>(stage), "scaling", &unit_scale);
  }
  w_base_loaded_ = false;
  w_scaled_active_ = false;
  if constexpr (!kPvActive) {
    w_base_buf_.fill(0.0);
    if (ocp_nlp_cost_model_get(cfg, dims, in, 0, "W", w_base_buf_.data()) == 0) {
      w_base_loaded_ = true;
    }
  }
#endif
  configured_ = true;
  return true;
}

void SolverAdapter::cleanup() noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  if (capsule_ != nullptr) {
    exported_mpc_acados_free(capsule_);
    exported_mpc_acados_free_capsule(capsule_);
    capsule_ = nullptr;
  }
  w_base_loaded_ = false;
  w_scaled_active_ = false;
#endif
  configured_ = false;
  warm_seeded_ = false;
}

void SolverAdapter::set_kkt_limits(
    bool enable,
    double eq_tol,
    double ineq_tol,
    double stat_tol,
    double comp_tol) noexcept {
  // A bad caller cannot disable or poison the guard. Non-finite or
  // non-positive limits leave the previous finite positive limits in place.
  if (!enable) {
    return;
  }
  if (!std::isfinite(eq_tol) || eq_tol <= 0.0 ||
      !std::isfinite(ineq_tol) || ineq_tol <= 0.0 ||
      !std::isfinite(stat_tol) || stat_tol <= 0.0 ||
      !std::isfinite(comp_tol) || comp_tol <= 0.0) {
    return;
  }
  kkt_check_enabled_ = true;
  kkt_eq_tol_ = eq_tol;
  kkt_ineq_tol_ = ineq_tol;
  kkt_stat_tol_ = stat_tol;
  kkt_comp_tol_ = comp_tol;
}

inline bool kkt_residuals_acceptable(
    const double residuals[4],
    double eq_tol,
    double ineq_tol,
    double stat_tol,
    double comp_tol) noexcept {
  for (int i = 0; i < 4; ++i) {
    if (!std::isfinite(residuals[i])) {
      return false;
    }
  }
  if (residuals[1] > eq_tol || residuals[2] > ineq_tol) {
    return false;
  }
  if (residuals[0] > stat_tol || residuals[3] > comp_tol) {
    return false;
  }
  return true;
}

void SolverAdapter::reset_warm_start() noexcept {
  warm_seeded_ = false;
  consec_warm_carry_ = 0;
#ifdef AUTOTUNEMPC_USE_ACADOS
  if (capsule_ != nullptr) {
    // acados v0.5.5 generated signature:
    //   exported_mpc_acados_reset(capsule, reset_qp_solver_mem,
    //       reset_numerical_values, reset_solver_options, reset_x_to_x0_bar)
    // Flags (1, 0, 0, 0) zero the primal/dual iterate and reset HPIPM QP solver
    // memory in place (no reset_numerical_values/reset_x_to_x0_bar calloc) so
    // barrier state cannot remain poisoned across resets.
    exported_mpc_acados_reset(capsule_, 1, 0, 0, 0);
    rti_prep_ready_ = false;
    last_goal_dist_ = -1.0;
    for (auto& stage : warm_x_) {
      stage.fill(0.0);
    }
    for (auto& stage : warm_u_) {
      stage.fill(0.0);
    }
  }
#endif
}

void SolverAdapter::update_input_bounds(const InputVec& lo, const InputVec& hi) noexcept {
  for (std::size_t i = 0; i < kNu; ++i) {
    if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] > hi[i]) {
      return;
    }
  }
  u_min_ = lo;
  u_max_ = hi;
#ifdef AUTOTUNEMPC_USE_ACADOS
  if (capsule_ != nullptr) {
    ocp_nlp_config* cfg = exported_mpc_acados_get_nlp_config(capsule_);
    ocp_nlp_dims* dims = exported_mpc_acados_get_nlp_dims(capsule_);
    ocp_nlp_in* in = exported_mpc_acados_get_nlp_in(capsule_);
    ocp_nlp_out* out = exported_mpc_acados_get_nlp_out(capsule_);
    for (std::size_t stage = 0; stage < kHorizon; ++stage) {
      ocp_nlp_constraints_model_set(
          cfg, dims, in, out, static_cast<int>(stage), "lbu", u_min_.data());
      ocp_nlp_constraints_model_set(
          cfg, dims, in, out, static_cast<int>(stage), "ubu", u_max_.data());
    }
  }
#endif
}

void SolverAdapter::update_state_bounds(const StateVec& lo, const StateVec& hi) noexcept {
  for (std::size_t i = 0; i < kNx; ++i) {
    if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] > hi[i]) {
      return;
    }
  }
  x_min_ = lo;
  x_max_ = hi;
  for (std::size_t i = 0; i < kNx; ++i) {
    const bool is_heading =
        (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx &&
         i == static_cast<std::size_t>(kHeadingIndex));
    const bool is_world_xy = (kUnboundedWorldXY && kNx >= 2 && i < 2U);
    if (is_heading || is_world_xy) {
      x_min_[i] = -1.0e6;
      x_max_[i] = 1.0e6;
    }
  }
#ifdef AUTOTUNEMPC_USE_ACADOS
  if constexpr (kNbx > 0) {
    if (capsule_ != nullptr) {
      ocp_nlp_config* cfg = exported_mpc_acados_get_nlp_config(capsule_);
      ocp_nlp_dims* dims = exported_mpc_acados_get_nlp_dims(capsule_);
      ocp_nlp_in* in = exported_mpc_acados_get_nlp_in(capsule_);
      ocp_nlp_out* out = exported_mpc_acados_get_nlp_out(capsule_);
      std::array<double, kNbx> lbx_pack{};
      std::array<double, kNbx> ubx_pack{};
      for (std::size_t j = 0; j < kNbx; ++j) {
        const std::size_t idx = kIdxbx[j];
        lbx_pack[j] = x_min_[idx];
        ubx_pack[j] = x_max_[idx];
      }
      for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
        ocp_nlp_constraints_model_set(
            cfg, dims, in, out, static_cast<int>(stage), "lbx", lbx_pack.data());
        ocp_nlp_constraints_model_set(
            cfg, dims, in, out, static_cast<int>(stage), "ubx", ubx_pack.data());
      }
    }
  }
#endif
}

void SolverAdapter::set_retry_budget_ms(double budget_ms) noexcept {
  if (std::isfinite(budget_ms) && budget_ms > 0.0) {
    const double hard_cap = std::min(12.0, 0.25 * kDt * 1000.0);
    retry_budget_ms_ = std::min(budget_ms, hard_cap);
  }
}

void SolverAdapter::compute_reachable_stage_state_bounds(
    const StateVec& x0,
    const InputVec& u_prev,
    const StateVec& state_bias,
    double alpha_terrain,
    std::array<StateVec, kHorizon + 1>& lbx_out,
    std::array<StateVec, kHorizon + 1>& ubx_out) const noexcept {
  StateVec base_lo = x_min_;
  StateVec base_hi = x_max_;
  for (std::size_t i = 0; i < kNx; ++i) {
    const bool is_heading =
        (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx &&
         i == static_cast<std::size_t>(kHeadingIndex));
    const bool is_world_xy = (kUnboundedWorldXY && kNx >= 2 && i < 2U);
    if (is_heading || is_world_xy) {
      base_lo[i] = -1.0e6;
      base_hi[i] = 1.0e6;
    }
  }
  for (std::size_t stage = 0; stage <= kHorizon; ++stage) {
    lbx_out[stage] = base_lo;
    ubx_out[stage] = base_hi;
  }
  if constexpr (kIsAccelInputDiffDrive && kNx >= 5 && kNu >= 2) {
    (void)alpha_terrain;
    double v_lo_reach = x0[3];
    double v_hi_reach = x0[3];
    double w_lo_reach = x0[4];
    double w_hi_reach = x0[4];
    double av_lo_cur = u_prev[0];
    double av_hi_cur = u_prev[0];
    double aw_lo_cur = u_prev[1];
    double aw_hi_cur = u_prev[1];
    for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
      av_lo_cur = std::clamp(av_lo_cur + kDuMin[0], u_min_[0], u_max_[0]);
      av_hi_cur = std::clamp(av_hi_cur + kDuMax[0], u_min_[0], u_max_[0]);
      aw_lo_cur = std::clamp(aw_lo_cur + kDuMin[1], u_min_[1], u_max_[1]);
      aw_hi_cur = std::clamp(aw_hi_cur + kDuMax[1], u_min_[1], u_max_[1]);
      v_lo_reach += (av_lo_cur + kNominalDisturbance[0]) * kDt + state_bias[3];
      v_hi_reach += (av_hi_cur + kNominalDisturbance[0]) * kDt + state_bias[3];
      w_lo_reach += (aw_lo_cur + kNominalDisturbance[1]) * kDt + state_bias[4];
      w_hi_reach += (aw_hi_cur + kNominalDisturbance[1]) * kDt + state_bias[4];
      lbx_out[stage][3] = std::min(base_lo[3], v_hi_reach - 1.0e-4);
      ubx_out[stage][3] = std::max(base_hi[3], v_lo_reach + 1.0e-4);
      lbx_out[stage][4] = std::min(base_lo[4], w_hi_reach - 1.0e-4);
      ubx_out[stage][4] = std::max(base_hi[4], w_lo_reach + 1.0e-4);
    }
  } else if constexpr (kIsIcrLagged && kNx >= 5 && kNu >= 2) {
    const double a_v = (kIcrTauV > 1.0e-6) ? std::exp(-kDt / kIcrTauV) : 0.0;
    const double a_w = (kIcrTauOmega > 1.0e-6) ? std::exp(-kDt / kIcrTauOmega) : 0.0;
    const double chi_lo = std::max(0.5, icr_effective_chi(x0[3], x0[4], alpha_terrain));
    double v_lo_reach = x0[3];
    double v_hi_reach = x0[3];
    double w_lo_reach = x0[4];
    double w_hi_reach = x0[4];
    double uv_lo = u_prev[0];
    double uv_hi = u_prev[0];
    double uw_lo = u_prev[1];
    double uw_hi = u_prev[1];
    for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
      uv_lo = std::clamp(uv_lo + kDuMin[0], u_min_[0], u_max_[0]);
      uv_hi = std::clamp(uv_hi + kDuMax[0], u_min_[0], u_max_[0]);
      uw_lo = std::clamp(uw_lo + kDuMin[1], u_min_[1], u_max_[1]);
      uw_hi = std::clamp(uw_hi + kDuMax[1], u_min_[1], u_max_[1]);
      v_lo_reach = a_v * v_lo_reach + (1.0 - a_v) * uv_lo + state_bias[3];
      v_hi_reach = a_v * v_hi_reach + (1.0 - a_v) * uv_hi + state_bias[3];
      w_lo_reach = a_w * w_lo_reach + (1.0 - a_w) * (uw_lo / chi_lo) + state_bias[4];
      w_hi_reach = a_w * w_hi_reach + (1.0 - a_w) * (uw_hi / chi_lo) + state_bias[4];
      lbx_out[stage][3] = std::min(base_lo[3], v_hi_reach - 1.0e-3);
      ubx_out[stage][3] = std::max(base_hi[3], v_lo_reach + 1.0e-3);
      lbx_out[stage][4] = std::min(base_lo[4], w_hi_reach - 1.0e-3);
      ubx_out[stage][4] = std::max(base_hi[4], w_lo_reach + 1.0e-3);
    }
  } else if constexpr (kIsAckermannLagged && kNx >= 5 && kNu >= 2) {
    (void)alpha_terrain;
    const double a_v = (kAckermannTauV > 1.0e-6) ? std::exp(-kDt / kAckermannTauV) : 0.0;
    const double a_d = (kAckermannTauDelta > 1.0e-6) ? std::exp(-kDt / kAckermannTauDelta) : 0.0;
    double v_lo_reach = x0[3];
    double v_hi_reach = x0[3];
    double d_lo_reach = x0[4];
    double d_hi_reach = x0[4];
    double uv_lo = u_prev[0];
    double uv_hi = u_prev[0];
    double ud_lo = u_prev[1];
    double ud_hi = u_prev[1];
    for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
      uv_lo = std::clamp(uv_lo + kDuMin[0], u_min_[0], u_max_[0]);
      uv_hi = std::clamp(uv_hi + kDuMax[0], u_min_[0], u_max_[0]);
      ud_lo = std::clamp(ud_lo + kDuMin[1], u_min_[1], u_max_[1]);
      ud_hi = std::clamp(ud_hi + kDuMax[1], u_min_[1], u_max_[1]);
      v_lo_reach = a_v * v_lo_reach + (1.0 - a_v) * uv_lo + state_bias[3];
      v_hi_reach = a_v * v_hi_reach + (1.0 - a_v) * uv_hi + state_bias[3];
      d_lo_reach = a_d * d_lo_reach + (1.0 - a_d) * ud_lo + state_bias[4];
      d_hi_reach = a_d * d_hi_reach + (1.0 - a_d) * ud_hi + state_bias[4];
      lbx_out[stage][3] = std::min(base_lo[3], v_hi_reach - 1.0e-3);
      ubx_out[stage][3] = std::max(base_hi[3], v_lo_reach + 1.0e-3);
      lbx_out[stage][4] = std::min(base_lo[4], d_hi_reach - 1.0e-3);
      ubx_out[stage][4] = std::max(base_hi[4], d_lo_reach + 1.0e-3);
    }
  } else if constexpr (kIsOmniMecanum && kNx >= 6 && kNu >= 3) {
    (void)alpha_terrain;
    const std::array<double, 3> drags{kOmniDragX, kOmniDragY, kOmniDragYaw};
    std::array<double, 3> lo_reach{x0[3], x0[4], x0[5]};
    std::array<double, 3> hi_reach{x0[3], x0[4], x0[5]};
    std::array<double, 3> u_lo_cur{u_prev[0], u_prev[1], u_prev[2]};
    std::array<double, 3> u_hi_cur{u_prev[0], u_prev[1], u_prev[2]};
    for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
      for (std::size_t c = 0; c < 3; ++c) {
        u_lo_cur[c] = std::clamp(u_lo_cur[c] + kDuMin[c], u_min_[c], u_max_[c]);
        u_hi_cur[c] = std::clamp(u_hi_cur[c] + kDuMax[c], u_min_[c], u_max_[c]);
        const double d = std::max(0.0, drags[c]);
        const double decay = (d > 1.0e-6) ? std::exp(-d * kDt) : 1.0;
        const double gain = (d > 1.0e-6) ? ((1.0 - decay) / d) : kDt;
        const double d_nom = (c < kNd) ? kNominalDisturbance[c] : 0.0;
        lo_reach[c] = decay * lo_reach[c] + gain * (u_lo_cur[c] + d_nom) + state_bias[3 + c];
        hi_reach[c] = decay * hi_reach[c] + gain * (u_hi_cur[c] + d_nom) + state_bias[3 + c];
        lbx_out[stage][3 + c] = std::min(base_lo[3 + c], hi_reach[c] - 1.0e-3);
        ubx_out[stage][3 + c] = std::max(base_hi[3 + c], lo_reach[c] + 1.0e-3);
      }
    }
  }
  // Generic zero-alloc feasible rollout widening: whenever any bounded state starts
  // outside [base_lo, base_hi], roll one slew-feasible braking/hover trajectory forward so
  // stages 1..N are guaranteed to contain at least one dynamically feasible primal trajectory.
  bool any_oob = false;
  for (std::size_t i = 0; i < kNx; ++i) {
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      if (i == static_cast<std::size_t>(kHeadingIndex)) {
        continue;
      }
    }
    if constexpr (kUnboundedWorldXY && kNx >= 2) {
      if (i < 2U) {
        continue;
      }
    }
    if (x0[i] < base_lo[i] - 1.0e-6 || x0[i] > base_hi[i] + 1.0e-6) {
      any_oob = true;
      break;
    }
  }
  if (any_oob) {
    StateVec x_feas = x0;
    InputVec u_feas = u_prev;
    const InputVec u_stop = safe_stop_command();
    for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
      u_feas = slew_toward(u_feas, u_stop, u_min_, u_max_, kDuMin, kDuMax);
      x_feas = nominal_step(x_feas, u_feas, kNominalDisturbance, alpha_terrain);
      for (std::size_t i = 0; i < kNx; ++i) {
        x_feas[i] += state_bias[i];
        if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
          if (i == static_cast<std::size_t>(kHeadingIndex)) {
            continue;
          }
        }
        if constexpr (kUnboundedWorldXY && kNx >= 2) {
          if (i < 2U) {
            continue;
          }
        }
        if (std::isfinite(x_feas[i])) {
          lbx_out[stage][i] = std::min(lbx_out[stage][i], x_feas[i] - 1.0e-3);
          ubx_out[stage][i] = std::max(ubx_out[stage][i], x_feas[i] + 1.0e-3);
        }
      }
    }
  }
}

#ifdef AUTOTUNEMPC_USE_ACADOS
void SolverAdapter::predicted_obstacle(
    std::size_t obs,
    std::size_t stage,
    double& ox,
    double& oy,
    double& vx,
    double& vy,
    double& radius) const noexcept {
  const std::size_t base = 5 * obs;
  vx = ocp_obs_[base + 2];
  vy = ocp_obs_[base + 3];
  radius = ocp_obs_[base + 4];
  const double t = static_cast<double>(stage) * kDt;
  ox = ocp_obs_[base] + vx * t;
  oy = ocp_obs_[base + 1] + vy * t;
}
#endif

void SolverAdapter::set_ocp_obstacles(const double* obs_xyr, std::size_t count) noexcept {
  for (std::size_t i = 0; i < kMaxOcpObstacles; ++i) {
    ocp_obs_[5 * i] = 1.0e4;
    ocp_obs_[5 * i + 1] = 1.0e4;
    ocp_obs_[5 * i + 2] = 0.0;
    ocp_obs_[5 * i + 3] = 0.0;
    ocp_obs_[5 * i + 4] = 0.0;
  }
  const std::size_t n = std::min(count, kMaxOcpObstacles);
  if (obs_xyr == nullptr) {
    return;
  }
  for (std::size_t i = 0; i < n; ++i) {
    const double ox = obs_xyr[5 * i];
    const double oy = obs_xyr[5 * i + 1];
    const double vx = obs_xyr[5 * i + 2];
    const double vy = obs_xyr[5 * i + 3];
    const double rad = obs_xyr[5 * i + 4];
    if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(rad) || rad <= 0.0) {
      continue;
    }
    ocp_obs_[5 * i] = ox;
    ocp_obs_[5 * i + 1] = oy;
    ocp_obs_[5 * i + 2] = std::isfinite(vx) ? vx : 0.0;
    ocp_obs_[5 * i + 3] = std::isfinite(vy) ? vy : 0.0;
    ocp_obs_[5 * i + 4] = rad;
  }
}

void SolverAdapter::set_obstacle_margins(double robot_radius_m, double extra_margin_m) noexcept {
  if (std::isfinite(robot_radius_m) && robot_radius_m >= 0.0) {
    robot_radius_m_ = robot_radius_m;
  }
  if (std::isfinite(extra_margin_m) && extra_margin_m >= 0.0) {
    cbf_extra_margin_m_ = extra_margin_m;
  }
}

void SolverAdapter::set_zoro_gains(double kappa, double p0_scale) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  if (std::isfinite(kappa) && kappa > 0.0) {
    zoro_kappa_ = kappa;
  }
  if (std::isfinite(p0_scale) && p0_scale > 0.0) {
    zoro_p0_scale_ = p0_scale;
  }
#else
  (void)kappa;
  (void)p0_scale;
#endif
}

void SolverAdapter::set_zoro_ood_coupling(bool enable, double process_noise_ood) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  zoro_ood_coupling_ = enable;
  if (std::isfinite(process_noise_ood) && process_noise_ood >= 0.0) {
    zoro_qw_ood_ = process_noise_ood;
  }
#else
  (void)enable;
  (void)process_noise_ood;
#endif
}

void SolverAdapter::set_braking_margin(bool enable, double max_brake_decel_mps2, double braking_delay_s) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  enable_braking_margin_ = enable;
  if (std::isfinite(max_brake_decel_mps2) && max_brake_decel_mps2 > 0.0) {
    max_brake_decel_mps2_ = max_brake_decel_mps2;
  }
  if (std::isfinite(braking_delay_s) && braking_delay_s >= 0.0) {
    braking_delay_s_ = braking_delay_s;
  }
#else
  (void)enable;
  (void)max_brake_decel_mps2;
  (void)braking_delay_s;
#endif
}

void SolverAdapter::set_measured_speed(double vx_mps) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  measured_speed_mps_ = std::isfinite(vx_mps) ? vx_mps : 0.0;
#else
  (void)vx_mps;
#endif
}

void SolverAdapter::set_slope(double pitch_rad, double roll_rad, bool enable_slope_compensation) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  pitch_rad_ = std::isfinite(pitch_rad) ? pitch_rad : 0.0;
  roll_rad_ = std::isfinite(roll_rad) ? roll_rad : 0.0;
  enable_slope_compensation_ = enable_slope_compensation;
#else
  (void)pitch_rad;
  (void)roll_rad;
  (void)enable_slope_compensation;
#endif
}

void SolverAdapter::set_homotopy_seed(bool enable) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  homotopy_seed_ = enable;
#else
  (void)enable;
#endif
}

void SolverAdapter::set_rti_split(bool enable) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  rti_split_ = enable;
  if (!enable) {
    rti_prep_ready_ = false;
  }
#else
  (void)enable;
#endif
}

void SolverAdapter::set_backoff_mode(int mode, double flat_pad_m) noexcept {
#ifdef AUTOTUNEMPC_USE_ACADOS
  backoff_mode_ = mode;
  if (std::isfinite(flat_pad_m) && flat_pad_m >= 0.0) {
    flat_pad_m_ = flat_pad_m;
  }
#else
  (void)mode;
  (void)flat_pad_m;
#endif
}

#ifdef AUTOTUNEMPC_USE_ACADOS
bool SolverAdapter::seed_homotopy_if_needed(
    const StateVec& x0,
    const HorizonStates& x_ref_window,
    const InputVec& u_prev,
    double alpha_terrain) noexcept {
  last_seeder_us_ = 0.0;
  if (!homotopy_seed_) {
    return false;
  }
  if constexpr (!kEnableOcpObstacles || kNx < 2) {
    return false;
  }
  const auto t0 = std::chrono::steady_clock::now();
  const double gx = x_ref_window[kHorizon][0];
  const double gy = x_ref_window[kHorizon][1];
  const double goal_dist = std::hypot(x0[0] - gx, x0[1] - gy);
  const double base_pad = robot_radius_m_ + cbf_extra_margin_m_;
  const double alpha_eff = (std::isfinite(alpha_terrain) && alpha_terrain > 0.1) ? alpha_terrain : 1.0;
  const bool has_heading = (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx);
  const double path_dx = gx - x0[0];
  const double path_dy = gy - x0[1];
  const double path_len = std::hypot(path_dx, path_dy);
  double path_ux = 1.0;
  double path_uy = 0.0;
  if (path_len > 1.0e-6) {
    path_ux = path_dx / path_len;
    path_uy = path_dy / path_len;
  } else if (has_heading) {
    const double th0 = x0[static_cast<std::size_t>(kHeadingIndex)];
    path_ux = std::cos(th0);
    path_uy = std::sin(th0);
  }

  bool near = false;
  bool dyn_obs_crossing = false;
  for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
    double cx0 = 0.0;
    double cy0 = 0.0;
    double ovx0 = 0.0;
    double ovy0 = 0.0;
    double radius0 = 0.0;
    predicted_obstacle(obs, 0, cx0, cy0, ovx0, ovy0, radius0);
    if (radius0 <= 0.0) {
      continue;
    }
    const double spd0 = std::hypot(ovx0, ovy0);
    const double v_par0 = ovx0 * path_ux + ovy0 * path_uy;
    const double v_perp0 = std::abs(path_ux * ovy0 - path_uy * ovx0);
    const bool is_crossing = (spd0 >= 0.15) && (v_perp0 >= 0.20) && (v_perp0 >= 0.70 * std::abs(v_par0));
    const double denom = path_dx * path_dx + path_dy * path_dy;
    const double near_thresh = radius0 + base_pad + 0.45;
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      double cx = 0.0;
      double cy = 0.0;
      double ovx = 0.0;
      double ovy = 0.0;
      double radius = 0.0;
      predicted_obstacle(obs, k, cx, cy, ovx, ovy, radius);
      double t = 0.0;
      if (denom > 1.0e-12) {
        t = std::clamp(((cx - x0[0]) * path_dx + (cy - x0[1]) * path_dy) / denom, 0.0, 1.0);
      }
      const double seg = std::hypot(cx - (x0[0] + t * path_dx), cy - (x0[1] + t * path_dy));
      if (!near && (seg <= near_thresh || std::hypot(x0[0] - cx, x0[1] - cy) <= near_thresh ||
                    std::hypot(x_ref_window[k][0] - cx, x_ref_window[k][1] - cy) <= near_thresh)) {
        near = true;
      }
      if (is_crossing && !dyn_obs_crossing) {
        const double rx = cx - x0[0];
        const double ry = cy - x0[1];
        const double dist_obs = std::hypot(rx, ry);
        const double along = rx * path_ux + ry * path_uy;
        if (dist_obs <= 2.0 + radius && along >= -0.25) {
          dyn_obs_crossing = true;
        }
      }
      if (near && (dyn_obs_crossing || !is_crossing)) {
        break;
      }
    }
  }
  bool corridor_blocked = false;
  if (warm_seeded_) {
    for (std::size_t k = 0; k <= kHorizon && !corridor_blocked; ++k) {
      for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
        double cx = 0.0;
        double cy = 0.0;
        double ovx = 0.0;
        double ovy = 0.0;
        double radius = 0.0;
        predicted_obstacle(obs, k, cx, cy, ovx, ovy, radius);
        if (radius <= 0.0) {
          continue;
        }
        const double gap = std::hypot(warm_x_[k][0] - cx, warm_x_[k][1] - cy) - radius;
        if (gap < base_pad) {
          corridor_blocked = true;
          break;
        }
      }
    }
  }
  double v_now = u_prev[0];
  if constexpr (kNx >= 5 && (kIsIcrLagged || kIsAccelInputDiffDrive || kIsAckermannLagged)) {
    v_now = std::min(v_now, x0[3]);
  }
  // Guard progress-stall trigger: do NOT overwrite a valid collision-free warm_x_
  // solely because the robot is intentionally yielding (v < 0.20 m/s) to a
  // dynamic obstacle actively crossing transversely within 2.0 m ahead.
  const bool yielding_to_dyn = warm_seeded_ && !corridor_blocked && dyn_obs_crossing && (v_now < 0.20);
  const bool stalled = !yielding_to_dyn && last_goal_dist_ >= 0.0 && goal_dist > last_goal_dist_ - 0.01 && near;
  last_goal_dist_ = goal_dist;
  if (!stalled && !corridor_blocked && warm_seeded_) {
    last_seeder_us_ = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    return false;
  }
  if (!near && !stalled && !corridor_blocked) {
    last_seeder_us_ = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    return false;
  }

  auto score_traj = [&](const std::array<std::array<double, kNx + kNu>, kHorizon + 1>& traj,
                        bool is_yield_branch) {
    double clearance = 1.0e3;
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
        double cx = 0.0;
        double cy = 0.0;
        double ovx = 0.0;
        double ovy = 0.0;
        double radius = 0.0;
        predicted_obstacle(obs, k, cx, cy, ovx, ovy, radius);
        if (radius <= 0.0) {
          continue;
        }
        clearance = std::min(
            clearance,
            std::hypot(traj[k][0] - cx, traj[k][1] - cy) - (radius + base_pad));
      }
    }
    // For longitudinal yield branches, also check extended lookahead (kHorizon+1 .. 2*kHorizon)
    // against moving obstacles at the held terminal pose so oncoming head-on obstacles reject
    // waiting and trigger early lateral sidestep, while crossing obstacles clear cleanly.
    if (is_yield_branch) {
      for (std::size_t k = kHorizon + 1U; k <= 2U * kHorizon; ++k) {
        for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
          double cx = 0.0;
          double cy = 0.0;
          double ovx = 0.0;
          double ovy = 0.0;
          double radius = 0.0;
          predicted_obstacle(obs, k, cx, cy, ovx, ovy, radius);
          if (radius <= 0.0 || std::hypot(ovx, ovy) <= 0.10) {
            continue;
          }
          clearance = std::min(
              clearance,
              std::hypot(traj[kHorizon][0] - cx, traj[kHorizon][1] - cy) - (radius + base_pad));
        }
      }
    }
    const double progress = -std::hypot(traj[kHorizon][0] - gx, traj[kHorizon][1] - gy);
    const double penalty = clearance >= 0.0 ? 0.0 : 25.0 * clearance;
    return progress + 2.0 * std::min(clearance, 0.60) + penalty;
  };

  double current = -1.0e18;
  if (warm_seeded_) {
    current = score_traj(warm_x_, false);
  }

  const double ref_speed_seed =
      kIsAccelInputDiffDrive
          ? 0.55
          : std::max(0.55, goal_dist / std::max(static_cast<double>(kHorizon) * kDt, 0.1));
  const double v_cmd = std::clamp(ref_speed_seed, u_min_[0], u_max_[0]);
  const std::size_t w_idx = (kNu > 1) ? 1U : 0U;
  const double chi_seed = kIsIcrSkidSteer
      ? std::max(0.5, icr_effective_chi(v_cmd, 0.35, alpha_eff))
      : 1.0;
  const double w_cap = std::max(std::abs(u_min_[w_idx]), std::abs(u_max_[w_idx]));
  const double w_high = std::min(w_cap, 0.90 * chi_seed);
  const double w_mid = std::min(0.50 * w_high, 0.35 * chi_seed);
  const double branch_w[7] = {0.0, w_mid, w_high, -w_mid, -w_high, 0.0, 0.0};
  const double branch_v[7] = {v_cmd, v_cmd, v_cmd, v_cmd, v_cmd, 0.0, 0.15};
  const int n_branches = dyn_obs_crossing ? 7 : 5;
  double best = current;
  int best_branch = -1;
  std::array<std::array<double, kNx + kNu>, kHorizon + 1> best_x{};
  HorizonInputs best_u{};
  const DistVec zero_d = kNominalDisturbance;
  for (int branch = 0; branch < n_branches; ++branch) {
    std::array<std::array<double, kNx + kNu>, kHorizon + 1> traj{};
    HorizonInputs ctrl{};
    for (std::size_t i = 0; i < kNx; ++i) {
      traj[0][i] = x0[i];
    }
    for (std::size_t i = 0; i < kNu; ++i) {
      traj[0][kNx + i] = u_prev[i];
    }
    const bool is_yield = (branch >= 5);
    const double v_target = branch_v[branch];
    const double w_target = std::clamp(branch_w[branch], u_min_[w_idx], u_max_[w_idx]);
    InputVec prev_u = u_prev;
    for (std::size_t k = 0; k < kHorizon; ++k) {
      ctrl[k].fill(0.0);
      double u0_des = v_target;
      if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
        if (is_yield) {
          u0_des = (v_target - traj[k][3]) / std::max(kDt, 1.0e-3);
        }
      }
      u0_des = std::clamp(u0_des, u_min_[0], u_max_[0]);
      ctrl[k][0] = std::clamp(u0_des, prev_u[0] + kDuMin[0], prev_u[0] + kDuMax[0]);
      ctrl[k][0] = std::clamp(ctrl[k][0], u_min_[0], u_max_[0]);
      if constexpr (kNu > 1) {
        ctrl[k][1] = std::clamp(w_target, prev_u[1] + kDuMin[1], prev_u[1] + kDuMax[1]);
        ctrl[k][1] = std::clamp(ctrl[k][1], u_min_[1], u_max_[1]);
      }
      StateVec xs{};
      for (std::size_t i = 0; i < kNx; ++i) {
        xs[i] = traj[k][i];
      }
      const StateVec nxt = nominal_step(xs, ctrl[k], zero_d, alpha_eff);
      for (std::size_t i = 0; i < kNx; ++i) {
        traj[k + 1][i] = nxt[i];
      }
      for (std::size_t i = 0; i < kNu; ++i) {
        traj[k + 1][kNx + i] = ctrl[k][i];
        traj[k][kNx + i] = prev_u[i];
      }
      prev_u = ctrl[k];
    }
    const double score = score_traj(traj, is_yield);
    if (score > best + 1.0e-9) {
      best = score;
      best_branch = branch;
      best_x = traj;
      best_u = ctrl;
    }
  }
  last_seeder_us_ = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
  if (best_branch < 0) {
    return false;
  }
  warm_x_ = best_x;
  warm_u_ = best_u;
  warm_seeded_ = true;
  rti_prep_ready_ = false;
  return true;
}

void SolverAdapter::apply_ocp_obstacle_bounds(
    const StateVec& x0,
    const HorizonStates& x_ref_window,
    const HorizonInputs& u_ref_window,
    ocp_nlp_config* cfg,
    ocp_nlp_dims* dims,
    ocp_nlp_in* in,
    ocp_nlp_out* nlp_out) noexcept {
  std::array<StateVec, kHorizon + 1> traj{};
  std::array<InputVec, kHorizon> ctrl{};
  traj[0] = x0;
  for (std::size_t k = 0; k < kHorizon; ++k) {
    ctrl[k] = warm_seeded_ ? warm_u_[k] : u_ref_window[k];
    traj[k + 1] = warm_seeded_ ? StateVec{} : x_ref_window[k + 1];
    if (warm_seeded_) {
      for (std::size_t i = 0; i < kNx; ++i) {
        traj[k + 1][i] = warm_x_[k + 1][i];
      }
    }
  }
  for (double& beta : last_beta_early_) {
    beta = 0.0;
  }
  bool any_active_obs = false;
  if constexpr (kEnableOcpObstacles) {
    for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
      if (ocp_obs_[5 * obs + 4] > 0.0) {
        any_active_obs = true;
        break;
      }
    }
  }
  const bool need_zoro_cov = any_active_obs && (backoff_mode_ == 2);
  std::array<std::array<double, kNx * kNx>, kHorizon + 1> cov{};
  if (need_zoro_cov) {
    for (auto& stage : cov) {
      stage.fill(0.0);
    }
    const double kSensor = 4.0e-4 * zoro_p0_scale_;
    constexpr double kProcess = 1.0e-4;
    for (std::size_t i = 0; i < kNx; ++i) {
      cov[0][i * kNx + i] = kSensor;
    }
    for (std::size_t k = 0; k < kHorizon; ++k) {
      std::array<double, kNx * kNx> fk{};
      fk.fill(0.0);
      constexpr double kFd = 1.0e-5;
      const DistVec zero_d = kNominalDisturbance;
      for (std::size_t col = 0; col < kNx; ++col) {
        StateVec xp = traj[k];
        StateVec xm = traj[k];
        xp[col] += kFd;
        xm[col] -= kFd;
        const StateVec fp = nominal_step(xp, ctrl[k], zero_d, 1.0);
        const StateVec fm = nominal_step(xm, ctrl[k], zero_d, 1.0);
        for (std::size_t row = 0; row < kNx; ++row) {
          fk[row * kNx + col] = (fp[row] - fm[row]) / (2.0 * kFd);
        }
      }
      std::array<double, kNx * kNx> fp_mat{};
      std::array<double, kNx * kNx> next{};
      fp_mat.fill(0.0);
      next.fill(0.0);
      for (std::size_t r = 0; r < kNx; ++r) {
        for (std::size_t c = 0; c < kNx; ++c) {
          double acc = 0.0;
          for (std::size_t j = 0; j < kNx; ++j) {
            acc += fk[r * kNx + j] * cov[k][j * kNx + c];
          }
          fp_mat[r * kNx + c] = acc;
        }
      }
      for (std::size_t r = 0; r < kNx; ++r) {
        for (std::size_t c = 0; c < kNx; ++c) {
          double acc = 0.0;
          for (std::size_t j = 0; j < kNx; ++j) {
            acc += fp_mat[r * kNx + j] * fk[c * kNx + j];
          }
          next[r * kNx + c] = acc;
        }
        double qw = kProcess;
        if (zoro_ood_coupling_) {
          double gate = 1.0;
          if constexpr (kEnableResidualDynamics) {
            StateVec r_hat{};
            gate = ResidualModel::eval(traj[k].data(), ctrl[k].data(), r_hat.data());
            if (!std::isfinite(gate)) {
              gate = 0.0;
            }
            gate = std::clamp(gate, 0.0, 1.0);
          }
          qw += (1.0 - gate) * zoro_qw_ood_;
        }
        next[r * kNx + r] += qw;
      }
      cov[k + 1] = next;
    }
  }

  // Use +-1e12 (past ACADOS_INFTY = 1e10) for inactive bounds so HPIPM BALANCE
  // mode masks them cleanly instead of burning iterations on 1e8 finite slacks.
  for (std::size_t i = 0; i < kNhStage; ++i) {
    lh_buf_[i] = (i < kNu) ? kDuMin[i] : -1.0e12;
    uh_buf_[i] = (i < kNu) ? kDuMax[i] : 0.0;
  }
  static_assert(!kEnableOcpObstacles || kNhStage >= kObsLhOffset + kMaxOcpObstacles,
                "obstacle rows must fit in the stage constraint vector");
  for (std::size_t obs = 0; obs < 4U; ++obs) {
    obs_lh_[0][obs] = -1.0e12;
  }
  // Stage 0 is strictly slew-only (du_min <= u_0 - u_prev <= du_max); corridor
  // and OCP obstacle bounds apply strictly on stages 1..N.
  for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
    if constexpr (kEnableOcpObstacles) {
    for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
      double backoff = 0.0;
      if (stage > 0 && backoff_mode_ == 1) {
        backoff = flat_pad_m_;
      } else if (stage > 0 && backoff_mode_ == 2) {
        double ox = 0.0;
        double oy = 0.0;
        double ovx = 0.0;
        double ovy = 0.0;
        double radius_z = 0.0;
        predicted_obstacle(obs, stage, ox, oy, ovx, ovy, radius_z);
        const double dx = traj[stage][0] - ox;
        const double dy = traj[stage][1] - oy;
        const double dist = std::hypot(dx, dy);
        const double nx_ = dist > 1.0e-6 ? dx / dist : 1.0;
        const double ny_ = dist > 1.0e-6 ? dy / dist : 0.0;
        const double p00 = cov[stage][0];
        const double p01 = kNx >= 2 ? cov[stage][1] : 0.0;
        const double p10 = kNx >= 2 ? cov[stage][kNx] : 0.0;
        const double p11 = kNx >= 2 ? cov[stage][kNx + 1] : 0.0;
        const double var = nx_ * (p00 * nx_ + p01 * ny_) + ny_ * (p10 * nx_ + p11 * ny_);
        backoff = std::min(0.25, zoro_kappa_ * std::sqrt(std::max(0.0, var)));
      }
      if (stage >= 1 && stage <= 3 && obs < 4) {
        last_beta_early_[obs] = std::max(last_beta_early_[obs], backoff);
      }
      double ox_b = 0.0;
      double oy_b = 0.0;
      double ovx_b = 0.0;
      double ovy_b = 0.0;
      double radius_b = 0.0;
      predicted_obstacle(obs, stage, ox_b, oy_b, ovx_b, ovy_b, radius_b);
      const bool active = radius_b > 0.0;
      double brake_pad = 0.0;
      if (active && enable_braking_margin_ && kNx >= 2) {
        const double yaw = (kNx >= 3) ? traj[stage][2] : 0.0;
        double speed = 0.0;
        if constexpr (kNx >= 5) {
          speed = traj[stage][3];
        } else if (stage == 0) {
          const double cmd_v = (kHorizon > 0) ? ctrl[0][0] : 0.0;
          speed = std::max(std::max(0.0, measured_speed_mps_), std::abs(cmd_v));
        } else if (stage < kHorizon) {
          speed = ctrl[stage][0];
        } else if (kHorizon > 0) {
          speed = ctrl[kHorizon - 1][0];
        }
        const double vx = speed * std::cos(yaw);
        const double vy = speed * std::sin(yaw);
        const double dx = traj[stage][0] - ox_b;
        const double dy = traj[stage][1] - oy_b;
        const double dist = std::hypot(dx, dy);
        const double nx_ = dist > 1.0e-6 ? dx / dist : 1.0;
        const double ny_ = dist > 1.0e-6 ? dy / dist : 0.0;
        const double v_toward = std::max(0.0, -((vx - ovx_b) * nx_ + (vy - ovy_b) * ny_));
        const double pitch = enable_slope_compensation_ ? pitch_rad_ : 0.0;
        const double a_brake = std::max(0.4, max_brake_decel_mps2_ - 9.81 * std::sin(-pitch));
        brake_pad = (v_toward * v_toward) / (2.0 * a_brake) + v_toward * braking_delay_s_;
      }
      lh_buf_[kObsLhOffset + obs] = active ? (robot_radius_m_ + cbf_extra_margin_m_ + backoff + brake_pad) : -1.0e12;
      uh_buf_[kObsLhOffset + obs] = 1.0e12;
      if (stage < 9 && obs < 4) {
        obs_lh_[stage][obs] = lh_buf_[kObsLhOffset + obs];
      }
    }
    }
    if (stage == kHorizon) {
      // Terminal constraint vector has no slew rows.
      std::array<double, kNhStage> lh_e{};
      std::array<double, kNhStage> uh_e{};
      const std::size_t n_e = kNhStage - kNu;
      for (std::size_t i = 0; i < n_e; ++i) {
        lh_e[i] = lh_buf_[kNu + i];
        uh_e[i] = uh_buf_[kNu + i];
      }
      ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, static_cast<int>(stage), "lh", lh_e.data());
      ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, static_cast<int>(stage), "uh", uh_e.data());
    } else {
      ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, static_cast<int>(stage), "lh", lh_buf_.data());
      ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, static_cast<int>(stage), "uh", uh_buf_.data());
    }
  }
}
#endif

SolveResult SolverAdapter::solve(
    const StateVec& x0,
    const HorizonStates& x_ref_window,
    const HorizonInputs& u_ref_window,
    const InputVec& u_prev,
    const StateVec& state_bias,
    const CorridorA& safe_A,
    const CorridorB& safe_b,
    double q_scale,
    double rd_scale,
    double alpha_terrain) noexcept {
  SolveResult out{};
  out.backend = backend_name();
  const double alpha_eff = clamp_alpha_terrain(alpha_terrain);
  if (!configured_ || !all_finite(x0) || !all_finite_input(u_prev) || !all_finite(state_bias)) {
    out.success = false;
    out.status = -1;
    out.u0 = u_prev;
    return out;
  }

  const auto started = std::chrono::steady_clock::now();

#ifdef AUTOTUNEMPC_USE_ACADOS
  ocp_nlp_config* cfg = exported_mpc_acados_get_nlp_config(capsule_);
  ocp_nlp_dims* dims = exported_mpc_acados_get_nlp_dims(capsule_);
  ocp_nlp_in* in = exported_mpc_acados_get_nlp_in(capsule_);
  ocp_nlp_out* nlp_out = exported_mpc_acados_get_nlp_out(capsule_);

  // Zero-alloc SPD-preserving congruence scaling W' = D W D for context-scheduled Q softening & Rd boost.
  if constexpr (!kPvActive) {
    const double qs = std::clamp(std::isfinite(q_scale) ? q_scale : 1.0, 0.1, 1.0);
    const double rs = std::clamp(std::isfinite(rd_scale) ? rd_scale : 1.0, 1.0, 5.0);
    const bool need_scale = (std::abs(qs - 1.0) > 1.0e-9) || (std::abs(rs - 1.0) > 1.0e-9);
    if (w_base_loaded_ && (need_scale || w_scaled_active_)) {
      if (need_scale) {
        std::array<double, kNyAcados> diag_s{};
        diag_s.fill(1.0);
        const double sqrt_q = std::sqrt(qs);
        const double sqrt_r = std::sqrt(rs);
        if constexpr (kNx >= 2) {
          diag_s[0] = sqrt_q;
          diag_s[1] = sqrt_q;
        }
        for (std::size_t i = 0; i < kNu; ++i) {
          diag_s[kNx + kNu + i] = sqrt_r;
        }
        for (std::size_t col = 0; col < kNyAcados; ++col) {
          for (std::size_t row = 0; row < kNyAcados; ++row) {
            const std::size_t idx = row + col * kNyAcados;
            w_stage_buf_[idx] = w_base_buf_[idx] * diag_s[row] * diag_s[col];
          }
        }
        for (std::size_t stage = 0; stage < kHorizon; ++stage) {
          ocp_nlp_cost_model_set(cfg, dims, in, static_cast<int>(stage), "W", w_stage_buf_.data());
        }
        w_scaled_active_ = true;
      } else {
        for (std::size_t stage = 0; stage < kHorizon; ++stage) {
          ocp_nlp_cost_model_set(cfg, dims, in, static_cast<int>(stage), "W", w_base_buf_.data());
        }
        w_scaled_active_ = false;
      }
    }
  } else {
    (void)q_scale;
    (void)rd_scale;
  }

  for (std::size_t i = 0; i < kNx; ++i) {
    x_aug_buf_[i] = x0[i];
  }
  for (std::size_t i = 0; i < kNu; ++i) {
    x_aug_buf_[kNx + i] = std::clamp(u_prev[i], u_min_[i], u_max_[i]);
  }
  ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, 0, "lbx", x_aug_buf_.data());
  ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, 0, "ubx", x_aug_buf_.data());

  // Dynamically widen stage 1..N state bounds whenever a bounded state in x0 starts outside
  // the nominal state box (downhill/gravel overshoot, setSpeedLimit() drop, or rate overshoot)
  // so every plant family remains dynamically feasible under HPIPM SQP-RTI.
  if constexpr (kNbx > 0) {
    bool need_reach_bounds =
        ((kIsAccelInputDiffDrive || kIsIcrLagged || kIsAckermannLagged) && kNx >= 5 && kNu >= 2) ||
        (kIsOmniMecanum && kNx >= 6 && kNu >= 3);
    if (!need_reach_bounds) {
      for (std::size_t j = 0; j < kNbx; ++j) {
        const std::size_t i = kIdxbx[j];
        if (x0[i] < x_min_[i] - 1.0e-6 || x0[i] > x_max_[i] + 1.0e-6) {
          need_reach_bounds = true;
          break;
        }
      }
    }
    std::array<double, kNbx> lbx_pack{};
    std::array<double, kNbx> ubx_pack{};
    if (need_reach_bounds) {
      std::array<StateVec, kHorizon + 1> stage_lbx{};
      std::array<StateVec, kHorizon + 1> stage_ubx{};
      compute_reachable_stage_state_bounds(x0, u_prev, state_bias, alpha_eff, stage_lbx, stage_ubx);
      for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
        for (std::size_t j = 0; j < kNbx; ++j) {
          const std::size_t idx = kIdxbx[j];
          lbx_pack[j] = stage_lbx[stage][idx];
          ubx_pack[j] = stage_ubx[stage][idx];
        }
        ocp_nlp_constraints_model_set(
            cfg, dims, in, nlp_out, static_cast<int>(stage), "lbx", lbx_pack.data());
        ocp_nlp_constraints_model_set(
            cfg, dims, in, nlp_out, static_cast<int>(stage), "ubx", ubx_pack.data());
      }
      stage_bounds_widened_ = true;
    } else if (stage_bounds_widened_) {
      for (std::size_t j = 0; j < kNbx; ++j) {
        const std::size_t idx = kIdxbx[j];
        lbx_pack[j] = x_min_[idx];
        ubx_pack[j] = x_max_[idx];
      }
      for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
        ocp_nlp_constraints_model_set(
            cfg, dims, in, nlp_out, static_cast<int>(stage), "lbx", lbx_pack.data());
        ocp_nlp_constraints_model_set(
            cfg, dims, in, nlp_out, static_cast<int>(stage), "ubx", ubx_pack.data());
      }
      stage_bounds_widened_ = false;
    }
  }

  StateVec prev_ref = x0;
  for (std::size_t stage = 0; stage < kHorizon; ++stage) {
    const StateVec ref_s = unwrap_reference(prev_ref, x_ref_window[stage]);
    prev_ref = ref_s;
    if constexpr (kPvActive) {
      std::size_t y_cursor = 0;
      if constexpr (kPvNz > 0) {
        for (std::size_t row = 0; row < kPvNz; ++row) {
          if (kPvHasZRef && kPvZRefMask[row] != 0) {
            yref_buf_[y_cursor++] = kPvZRef[row];
          } else {
            double acc = 0.0;
            for (std::size_t col = 0; col < kNx; ++col) {
              acc += kPvG[row * kNx + col] * ref_s[col];
            }
            for (std::size_t col = 0; col < kNu; ++col) {
              acc += kPvH[row * kNu + col] * u_ref_window[stage][col];
            }
            yref_buf_[y_cursor++] = acc;
          }
        }
      }
      if constexpr (kPvHasRate) {
        for (std::size_t i = 0; i < kPvNy; ++i) {
          yref_buf_[y_cursor++] = 0.0;
        }
      }
      for (std::size_t i = 0; i < kNu; ++i) {
        yref_buf_[y_cursor++] = 0.0;
      }
      if constexpr (kPvAddBase) {
        for (std::size_t i = 0; i < kNx; ++i) {
          yref_buf_[y_cursor++] = ref_s[i];
        }
        for (std::size_t i = 0; i < kNu; ++i) {
          yref_buf_[y_cursor++] = u_ref_window[stage][i];
        }
      }
    } else {
      for (std::size_t i = 0; i < kNx; ++i) {
        yref_buf_[i] = ref_s[i];
      }
      for (std::size_t i = 0; i < kNu; ++i) {
        yref_buf_[kNx + i] = u_ref_window[stage][i];
        yref_buf_[kNx + kNu + i] = 0.0;
      }
    }
    ocp_nlp_cost_model_set(cfg, dims, in, static_cast<int>(stage), "yref", yref_buf_.data());

    std::size_t cursor = 0;
    for (std::size_t i = 0; i < kNdSlot; ++i) {
      p_stage_buf_[cursor++] = kNominalDisturbance[i];
    }
    if constexpr (kEnableResidualDynamics && !kResidualInDynamics) {
      const auto res_t0 = std::chrono::steady_clock::now();
      const double* x_lin = (stage == 0 || !warm_seeded_) ? x0.data() : warm_x_[stage].data();
      const double* u_lin = warm_seeded_
                                ? warm_u_[std::min(stage + 1, kHorizon - 1)].data()
                                : u_prev.data();
      StateVec r_stage{};
      const double g_stage = ResidualModel::eval(x_lin, u_lin, r_stage.data());
      const auto res_t1 = std::chrono::steady_clock::now();
      out.residual_eval_us += std::chrono::duration<double, std::micro>(res_t1 - res_t0).count();
      if (stage == 0) {
        out.residual_gate = g_stage;
      }
      for (std::size_t i = 0; i < kNx; ++i) {
        p_stage_buf_[cursor++] = state_bias[i] + kDt * r_stage[i];
      }
    } else {
      for (std::size_t i = 0; i < kNx; ++i) {
        p_stage_buf_[cursor++] = state_bias[i];
      }
    }
    if constexpr (kSafeCorridors) {
      const std::size_t a_stride = kNSafe * kSafeDim;
      for (std::size_t i = 0; i < a_stride; ++i) {
        p_stage_buf_[cursor++] = safe_A[stage * a_stride + i];
      }
      for (std::size_t i = 0; i < kNSafe; ++i) {
        p_stage_buf_[cursor++] = safe_b[stage * kNSafe + i];
      }
    }
    if constexpr (kHasTerrainParam) {
      p_stage_buf_[cursor++] = alpha_eff;
    }
    if constexpr (kEnableOcpObstacles) {
      for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
        double ox = 0.0;
        double oy = 0.0;
        double ovx = 0.0;
        double ovy = 0.0;
        double radius = 0.0;
        predicted_obstacle(obs, stage, ox, oy, ovx, ovy, radius);
        p_stage_buf_[cursor++] = ox;
        p_stage_buf_[cursor++] = oy;
        p_stage_buf_[cursor++] = radius;
      }
    }
    exported_mpc_acados_update_params(
        capsule_, static_cast<int>(stage), p_stage_buf_.data(), static_cast<int>(kNpAcados));
  }

  // Terminal stage
  const StateVec ref_e = unwrap_reference(prev_ref, x_ref_window[kHorizon]);
  if constexpr (kPvActive) {
    std::size_t ye_cursor = 0;
    if constexpr (kPvNzF > 0) {
      for (std::size_t row = 0; row < kPvNzF; ++row) {
        if (kPvHasZRefF && kPvZRefFMask[row] != 0) {
          yref_e_buf_[ye_cursor++] = kPvZRefF[row];
        } else {
          double acc = 0.0;
          for (std::size_t col = 0; col < kNx; ++col) {
            acc += kPvGf[row * kNx + col] * ref_e[col];
          }
          yref_e_buf_[ye_cursor++] = acc;
        }
      }
    }
    if constexpr (kPvAddBase || kPvNzF == 0) {
      for (std::size_t i = 0; i < kNx; ++i) {
        yref_e_buf_[ye_cursor++] = ref_e[i];
      }
    }
  } else {
    for (std::size_t i = 0; i < kNx; ++i) {
      yref_e_buf_[i] = ref_e[i];
    }
  }
  ocp_nlp_cost_model_set(cfg, dims, in, static_cast<int>(kHorizon), "yref", yref_e_buf_.data());
  {
    std::size_t cursor = 0;
    for (std::size_t i = 0; i < kNdSlot; ++i) {
      p_stage_buf_[cursor++] = kNominalDisturbance[i];
    }
    for (std::size_t i = 0; i < kNx; ++i) {
      p_stage_buf_[cursor++] = state_bias[i];
    }
    if constexpr (kSafeCorridors) {
      const std::size_t a_stride = kNSafe * kSafeDim;
      for (std::size_t i = 0; i < a_stride; ++i) {
        p_stage_buf_[cursor++] = safe_A[kHorizon * a_stride + i];
      }
      for (std::size_t i = 0; i < kNSafe; ++i) {
        p_stage_buf_[cursor++] = safe_b[kHorizon * kNSafe + i];
      }
    }
    if constexpr (kHasTerrainParam) {
      p_stage_buf_[cursor++] = alpha_eff;
    }
    if constexpr (kEnableOcpObstacles) {
      for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
        double ox = 0.0;
        double oy = 0.0;
        double ovx = 0.0;
        double ovy = 0.0;
        double radius = 0.0;
        predicted_obstacle(obs, kHorizon, ox, oy, ovx, ovy, radius);
        p_stage_buf_[cursor++] = ox;
        p_stage_buf_[cursor++] = oy;
        p_stage_buf_[cursor++] = radius;
      }
    }
    exported_mpc_acados_update_params(
        capsule_, static_cast<int>(kHorizon), p_stage_buf_.data(), static_cast<int>(kNpAcados));
  }

  seed_homotopy_if_needed(x0, x_ref_window, u_prev, alpha_eff);
  out.seeder_us = last_seeder_us_;

  // Warm-start with +-pi heading continuity and teleport/non-finite cold-reset guard (zero heap allocation).
  // Note: under single-iteration SQP-RTI with real actuator/odometry lag, keeping stage-indexed warm_x_[stage]
  // avoids introducing a 2-step forward shooting defect at stage 0->1 while warm_u_[stage+1] advances controls.
  bool use_warm = warm_seeded_;
  if (use_warm) {
    double jump_sq = 0.0;
    for (std::size_t i = 0; i < kNx; ++i) {
      double d = x_aug_buf_[i] - warm_x_[0][i];
      if constexpr (kHeadingIndex >= 0) {
        if (static_cast<int>(i) == kHeadingIndex) {
          d = wrap_angle(d);
        }
      }
      if (!std::isfinite(d)) {
        use_warm = false;
        break;
      }
      jump_sq += d * d;
    }
    if (jump_sq > 1.5625) {  // > 1.25 norm jump -> cold reset
      use_warm = false;
      warm_seeded_ = false;
    }
  }
  if (use_warm) {
    ocp_nlp_out_set(cfg, dims, nlp_out, in, 0, "x", x_aug_buf_.data());
    ocp_nlp_out_set(cfg, dims, nlp_out, in, 0, "u", warm_u_[std::min<std::size_t>(1, kHorizon - 1)].data());
    [[maybe_unused]] double prev_th = 0.0;
    if constexpr (kHeadingIndex >= 0) {
      prev_th = x_aug_buf_[static_cast<std::size_t>(kHeadingIndex)];
    }
    for (std::size_t stage = 1; stage < kHorizon; ++stage) {
      std::array<double, kNx + kNu> x_stage = warm_x_[stage];
      if constexpr (kHeadingIndex >= 0) {
        const std::size_t hi = static_cast<std::size_t>(kHeadingIndex);
        x_stage[hi] = prev_th + wrap_angle(x_stage[hi] - prev_th);
        prev_th = x_stage[hi];
      }
      ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(stage), "x", x_stage.data());
      ocp_nlp_out_set(
          cfg, dims, nlp_out, in, static_cast<int>(stage), "u", warm_u_[std::min(stage + 1, kHorizon - 1)].data());
    }
    std::array<double, kNx + kNu> x_term = warm_x_[kHorizon];
    if constexpr (kHeadingIndex >= 0) {
      const std::size_t hi = static_cast<std::size_t>(kHeadingIndex);
      x_term[hi] = prev_th + wrap_angle(x_term[hi] - prev_th);
    }
    ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(kHorizon), "x", x_term.data());
  } else {
    InputVec u_init = slew_toward(u_prev, safe_stop_command(), u_min_, u_max_, kDuMin, kDuMax);
    for (std::size_t stage = 0; stage < kHorizon; ++stage) {
      ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(stage), "x", x_aug_buf_.data());
      ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(stage), "u", u_init.data());
    }
    ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(kHorizon), "x", x_aug_buf_.data());
  }

  if constexpr (kEnableOcpObstacles) {
    const auto zoro_t0 = std::chrono::steady_clock::now();
    apply_ocp_obstacle_bounds(x0, x_ref_window, u_ref_window, cfg, dims, in, nlp_out);
    const auto zoro_t1 = std::chrono::steady_clock::now();
    out.zoro_prop_us = std::chrono::duration<double, std::micro>(zoro_t1 - zoro_t0).count();
    out.obs_beta_early_0 = last_beta_early_[0];
    out.obs_beta_early_1 = last_beta_early_[1];
  }

  int status = 0;
  void* nlp_opts = exported_mpc_acados_get_nlp_opts(capsule_);
  if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    constexpr std::size_t hi = static_cast<std::size_t>(kHeadingIndex);
    if (rti_prep_ready_ && std::abs(x_aug_buf_[hi] - warm_x_[1][hi]) > 1.0) {
      rti_prep_ready_ = false;
    }
  }
  const auto feedback_t0 = std::chrono::steady_clock::now();
  if (rti_split_ && rti_prep_ready_ && use_warm && nlp_opts != nullptr) {
    int phase_feedback = 2;
    ocp_nlp_solver_opts_set(cfg, nlp_opts, "rti_phase", &phase_feedback);
    status = exported_mpc_acados_solve(capsule_);
    last_feedback_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - feedback_t0).count();
  } else {
    int phase_full = 0;
    if (nlp_opts != nullptr) {
      ocp_nlp_solver_opts_set(cfg, nlp_opts, "rti_phase", &phase_full);
    }
    status = exported_mpc_acados_solve(capsule_);
    last_feedback_ms_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - feedback_t0).count();
  }
  out.feedback_ms = last_feedback_ms_;
  if constexpr (kEnableOcpObstacles) {
    double slack_peak = 0.0;
    for (std::size_t stage = 1; stage <= kHorizon; ++stage) {
      std::array<double, kNx + kNu> x_stage{};
      ocp_nlp_out_get(cfg, dims, nlp_out, static_cast<int>(stage), "x", x_stage.data());
      for (std::size_t obs = 0; obs < kMaxOcpObstacles; ++obs) {
        double ox = 0.0;
        double oy = 0.0;
        double ovx = 0.0;
        double ovy = 0.0;
        double radius = 0.0;
        predicted_obstacle(obs, stage, ox, oy, ovx, ovy, radius);
        if (radius <= 0.0 || stage >= 9) {
          continue;
        }
        const double dx = x_stage[0] - ox;
        const double dy = x_stage[1] - oy;
        const double h = std::sqrt(dx * dx + dy * dy + 1.0e-6) - radius;
        slack_peak = std::max(slack_peak, obs_lh_[stage][obs] - h);
      }
    }
    out.obs_slack_peak = slack_peak;
    last_slack_peak_ = slack_peak;
  }
  const auto finished = std::chrono::steady_clock::now();
  out.solve_time_ms = std::chrono::duration<double, std::milli>(finished - started).count();
  out.status = status;

  // acados v0.5.5 C API, confirmed in /tmp/acados-dist/include/acados_c/ocp_nlp_interface.h:
  //   void ocp_nlp_get(ocp_nlp_solver *solver, const char *field, void *return_value_);
  //   void ocp_nlp_eval_residuals(ocp_nlp_solver *solver, ocp_nlp_in *nlp_in, ocp_nlp_out *nlp_out);
  // Fields: "res_stat", "res_eq", "res_ineq", "res_comp". There is no "residuals" array field.
  double residuals[4] = {0.0, 0.0, 0.0, 0.0};
  ocp_nlp_solver* nlp_solver = exported_mpc_acados_get_nlp_solver(capsule_);
  if (nlp_solver != nullptr) {
    ocp_nlp_eval_residuals(nlp_solver, in, nlp_out);
    ocp_nlp_get(nlp_solver, "res_stat", &residuals[0]);
    ocp_nlp_get(nlp_solver, "res_eq", &residuals[1]);
    ocp_nlp_get(nlp_solver, "res_ineq", &residuals[2]);
    ocp_nlp_get(nlp_solver, "res_comp", &residuals[3]);
    double eq_tol_retry = warm_seeded_ ? kkt_eq_tol_ : std::max(kkt_eq_tol_, kkt_cold_eq_tol_);
    double max_attempt_ms = std::max(1.4, last_feedback_ms_);
    bool lm_bumped = false;
    bool qp_iter_capped = false;
    int hard_resets = 0;
    int minstep_retries = 0;
    constexpr int kMaxMinstepRetries = 1;
    constexpr int kMaxHardResets = 3;
    constexpr int kMaxSqpRetries = 6;
    auto all_res_finite = [](const double r[4]) noexcept {
      return std::isfinite(r[0]) && std::isfinite(r[1]) && std::isfinite(r[2]) && std::isfinite(r[3]);
    };
    for (int retry = 0; retry < kMaxSqpRetries && (status != 0 || (kkt_check_enabled_ &&
         !kkt_residuals_acceptable(residuals, eq_tol_retry, kkt_ineq_tol_, kkt_stat_tol_, kkt_comp_tol_))); ++retry) {
      const double elapsed_retry_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
      const bool hard_reset_next = (status != 0 || !all_res_finite(residuals));
      const double next_est_ms = (hard_reset_next ? 2.0 : 1.65) * max_attempt_ms;
      if (retry_budget_ms_ > 0.0 && (elapsed_retry_ms + next_est_ms) >= retry_budget_ms_) {
        break;
      }
      if (retry_budget_ms_ > 0.0 && nlp_opts != nullptr && elapsed_retry_ms > 0.45 * retry_budget_ms_) {
        const double rem_ms = retry_budget_ms_ - elapsed_retry_ms;
        if (rem_ms < 2.2) {
          break;
        }
        int qp_cap = std::clamp(static_cast<int>((rem_ms - 1.4) / 0.14), 12, 80);
        ocp_nlp_solver_opts_set(cfg, nlp_opts, "qp_iter_max", &qp_cap);
        qp_iter_capped = true;
      }
      if (status == 3) {
        if (minstep_retries >= kMaxMinstepRetries || hard_resets >= kMaxHardResets) {
          break;
        }
        ++minstep_retries;
        ++hard_resets;
        exported_mpc_acados_reset(capsule_, 1, 0, 0, 0);
        warm_seeded_ = false;
        eq_tol_retry = std::max(kkt_eq_tol_, kkt_cold_eq_tol_);
        InputVec u_cold = slew_toward(u_prev, safe_stop_command(), u_min_, u_max_, kDuMin, kDuMax);
        for (std::size_t st = 0; st < kHorizon; ++st) {
          ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(st), "x", x_aug_buf_.data());
          ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(st), "u", u_cold.data());
        }
        ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(kHorizon), "x", x_aug_buf_.data());
        if (nlp_opts != nullptr) {
          double lm_minstep = 1.0e-2;
          ocp_nlp_solver_opts_set(cfg, nlp_opts, "levenberg_marquardt", &lm_minstep);
          lm_bumped = true;
        }
      } else if (status != 0 || !all_res_finite(residuals)) {
        if (hard_resets >= kMaxHardResets) {
          break;
        }
        ++hard_resets;
        exported_mpc_acados_reset(capsule_, 1, 0, 0, 0);
        warm_seeded_ = false;
        eq_tol_retry = std::max(kkt_eq_tol_, kkt_cold_eq_tol_);
        InputVec u_cold = slew_toward(u_prev, safe_stop_command(), u_min_, u_max_, kDuMin, kDuMax);
        for (std::size_t st = 0; st < kHorizon; ++st) {
          ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(st), "x", x_aug_buf_.data());
          ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(st), "u", u_cold.data());
        }
        ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(kHorizon), "x", x_aug_buf_.data());
        if (nlp_opts != nullptr && !lm_bumped) {
          double lm_high = 1.0e-3;
          ocp_nlp_solver_opts_set(cfg, nlp_opts, "levenberg_marquardt", &lm_high);
          lm_bumped = true;
        }
      } else if (
          retry == (kMaxSqpRetries / 2) && status == 0 && kkt_check_enabled_ &&
          !kkt_residuals_acceptable(residuals, eq_tol_retry, kkt_ineq_tol_, kkt_stat_tol_, kkt_comp_tol_)) {
        InputVec u_seed = u_prev;
        StateVec x_seed = x0;
        const InputVec u_stop = safe_stop_command();
        for (std::size_t st = 0; st < kHorizon; ++st) {
          u_seed = slew_toward(u_seed, u_stop, u_min_, u_max_, kDuMin, kDuMax);
          std::array<double, kNx + kNu> x_aug{};
          for (std::size_t i = 0; i < kNx; ++i) {
            x_aug[i] = x_seed[i];
          }
          for (std::size_t i = 0; i < kNu; ++i) {
            x_aug[kNx + i] = u_seed[i];
          }
          ocp_nlp_out_set(
              cfg, dims, nlp_out, in, static_cast<int>(st), "x", (st == 0) ? x_aug_buf_.data() : x_aug.data());
          ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(st), "u", u_seed.data());
          x_seed = nominal_step(x_seed, u_seed, kNominalDisturbance, alpha_eff);
        }
        std::array<double, kNx + kNu> x_term{};
        for (std::size_t i = 0; i < kNx; ++i) {
          x_term[i] = x_seed[i];
        }
        ocp_nlp_out_set(cfg, dims, nlp_out, in, static_cast<int>(kHorizon), "x", x_term.data());
        if (nlp_opts != nullptr) {
          double lm_high = 1.0e-3;
          ocp_nlp_solver_opts_set(cfg, nlp_opts, "levenberg_marquardt", &lm_high);
          lm_bumped = true;
        }
      }
      int phase_full_retry = 0;
      if (nlp_opts != nullptr) {
        ocp_nlp_solver_opts_set(cfg, nlp_opts, "rti_phase", &phase_full_retry);
      }
      const auto retry_t0 = std::chrono::steady_clock::now();
      status = exported_mpc_acados_solve(capsule_);
      const double attempt_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - retry_t0).count();
      max_attempt_ms = std::max(max_attempt_ms, attempt_ms);
      out.status = status;
      ocp_nlp_eval_residuals(nlp_solver, in, nlp_out);
      ocp_nlp_get(nlp_solver, "res_stat", &residuals[0]);
      ocp_nlp_get(nlp_solver, "res_eq", &residuals[1]);
      ocp_nlp_get(nlp_solver, "res_ineq", &residuals[2]);
      ocp_nlp_get(nlp_solver, "res_comp", &residuals[3]);
    }
    if (lm_bumped && nlp_opts != nullptr) {
      double lm_base = 1.0e-6;
      ocp_nlp_solver_opts_set(cfg, nlp_opts, "levenberg_marquardt", &lm_base);
    }
    if (qp_iter_capped && nlp_opts != nullptr) {
      int qp_iter_default = 80;
      ocp_nlp_solver_opts_set(cfg, nlp_opts, "qp_iter_max", &qp_iter_default);
    }
  } else {
    residuals[0] = std::numeric_limits<double>::quiet_NaN();
  }
  out.solve_time_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
  out.kkt_res_stat = residuals[0];
  out.kkt_res_eq = residuals[1];
  out.kkt_res_ineq = residuals[2];
  out.kkt_res_comp = residuals[3];
  out.kkt_max_inf_norm = 0.0;
  for (int i = 0; i < 4; ++i) {
    if (std::isfinite(residuals[i])) {
      out.kkt_max_inf_norm = std::max(out.kkt_max_inf_norm, std::abs(residuals[i]));
    } else {
      out.kkt_max_inf_norm = std::numeric_limits<double>::infinity();
      break;
    }
  }
  out.kkt_checked = kkt_check_enabled_;
  // Warm-started ticks keep the tight equality limit. A cold SQP-RTI tick
  // (including the tick after a warm-start reset) uses the separate cold limit.
  const double eq_tol_now = warm_seeded_ ? kkt_eq_tol_ : std::max(kkt_eq_tol_, kkt_cold_eq_tol_);
  out.kkt_ok = (!kkt_check_enabled_) || kkt_residuals_acceptable(
      residuals, eq_tol_now, kkt_ineq_tol_, kkt_stat_tol_, kkt_comp_tol_);

  for (std::size_t stage = 0; stage <= kHorizon; ++stage) {
    ocp_nlp_out_get(cfg, dims, nlp_out, static_cast<int>(stage), "x", warm_x_[stage].data());
    for (std::size_t i = 0; i < kNx; ++i) {
      out.state_prediction[stage][i] = warm_x_[stage][i];
    }
  }
  for (std::size_t stage = 0; stage < kHorizon; ++stage) {
    ocp_nlp_out_get(cfg, dims, nlp_out, static_cast<int>(stage), "u", warm_u_[stage].data());
    out.control_horizon[stage] = warm_u_[stage];
  }
  out.u0 = out.control_horizon[0];
  out.has_prediction = true;
  out.success = (status == 0) && all_finite_input(out.u0) && out.kkt_ok;
  if (out.success) {
    out.u0 = slew_toward(u_prev, out.u0, u_min_, u_max_, kDuMin, kDuMax);
    out.control_horizon[0] = out.u0;
    warm_seeded_ = true;
    consec_warm_carry_ = 0;
    if (rti_split_ && nlp_opts != nullptr && kHorizon >= 1) {
      // Preparation on the predicted next state. The following tick only runs feedback.
      std::array<double, kNx + kNu> x_pred = warm_x_[1];
      ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, 0, "lbx", x_pred.data());
      ocp_nlp_constraints_model_set(cfg, dims, in, nlp_out, 0, "ubx", x_pred.data());
      ocp_nlp_out_set(cfg, dims, nlp_out, in, 0, "x", x_pred.data());
      int phase_prep = 1;
      ocp_nlp_solver_opts_set(cfg, nlp_opts, "rti_phase", &phase_prep);
      exported_mpc_acados_solve(capsule_);
      int phase_full = 0;
      ocp_nlp_solver_opts_set(cfg, nlp_opts, "rti_phase", &phase_full);
      rti_prep_ready_ = true;
    }
  } else if (status == 0 && all_finite_input(out.u0) && std::isfinite(out.kkt_max_inf_norm) &&
             std::abs(residuals[1]) <= std::min(2.0 * kkt_eq_tol_, 0.10) &&
             std::abs(residuals[2]) <= std::min(2.0 * kkt_ineq_tol_, 0.02) &&
             consec_warm_carry_ < 1) {
    // Finite SQP iterate that missed the tight KKT gate: keep the warm start for at most
    // one consecutive failed tick so the next solve can finish stationarity.
    bool warm_finite = true;
    for (std::size_t stage = 0; stage <= kHorizon && warm_finite; ++stage) {
      for (double v : warm_x_[stage]) {
        if (!std::isfinite(v)) {
          warm_finite = false;
          break;
        }
      }
    }
    for (std::size_t stage = 0; stage < kHorizon && warm_finite; ++stage) {
      if (!all_finite_input(warm_u_[stage])) {
        warm_finite = false;
        break;
      }
    }
    if (warm_finite) {
      warm_seeded_ = true;
      rti_prep_ready_ = false;
      ++consec_warm_carry_;
    } else {
      reset_warm_start();
    }
  } else {
    reset_warm_start();
  }
  return out;
#else
  (void)u_ref_window;
  (void)safe_A;
  (void)safe_b;
  (void)q_scale;
  (void)rd_scale;
  const StateVec ref_target = unwrap_reference(x0, x_ref_window[kHorizon]);
  InputVec raw_u0{};
#if AUTOTUNEMPC_HAS_TERRAIN_PARAM
  mpc_compute_u0_terrain(
      x0.data(), kNominalDisturbance.data(), ref_target.data(), u_prev.data(), alpha_eff, raw_u0.data());
#else
  mpc_compute_u0(x0.data(), kNominalDisturbance.data(), ref_target.data(), u_prev.data(), raw_u0.data());
#endif
  const auto finished = std::chrono::steady_clock::now();
  out.solve_time_ms = std::chrono::duration<double, std::milli>(finished - started).count();
  out.status = all_finite_input(raw_u0) ? 0 : 1;
  out.success = (out.status == 0);
  out.u0 = slew_toward(u_prev, raw_u0, u_min_, u_max_, kDuMin, kDuMax);
  StateVec sim = x0;
  out.state_prediction[0] = sim;
  for (std::size_t stage = 0; stage < kHorizon; ++stage) {
    out.control_horizon[stage] = out.u0;
    sim = augmented_step(sim, out.u0, kNominalDisturbance, alpha_eff);
    for (std::size_t i = 0; i < kNx; ++i) {
      sim[i] += state_bias[i];
    }
    out.state_prediction[stage + 1] = sim;
  }
  out.has_prediction = true;
  return out;
#endif
}

}  // namespace autotunempc
