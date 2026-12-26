// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_TERRAIN_ADAPTER_HPP_
#define AUTOTUNEMPC_CORE_TERRAIN_ADAPTER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "autotunempc_core/types.hpp"

namespace autotunempc {

// Zero-allocation, observability-gated bounded exponential-forgetting RLS adapter for
// online skid-steer terrain scrub multiplier alpha_terrain in [0.6, 2.0].
//
// Estimates beta = 1 / alpha_terrain from noise-free delay-aligned & lag-filtered regressor
//   r_k = LPF_tau_omega( w_cmd_{k - d} / chi_nom(v_k, w_imu_k) )
// against measured body yaw rate w_imu_k = beta * r_k, avoiding errors-in-variables bias.
// Strictly freezes covariance P_k and alpha_terrain on straightaways, bumps, or inconsistent motion.
class TerrainIcrAdapter {
 public:
  struct Config {
    bool enabled{false};
    int delay_steps{kDefaultActuatorDelaySteps};
    double omega_min{0.15};
    double bump_thresh_mps2{2.5};
    double forgetting_factor{0.985};
    double max_step_rate{0.08};
    double p_min{0.01};
    double p_max{2.0};
    double huber_delta_radps{0.35};
    double track_width_factor{kTrackWidthFactor};
    double roc_delta_chi{kRocDeltaChi};
    double roc_transition_radius_m{kRocTransitionRadiusM};
    double tau_omega{kIcrTauOmega};
  };

  TerrainIcrAdapter() noexcept = default;

  void configure(const Config& cfg) noexcept {
    cfg_ = cfg;
    cfg_.delay_steps = std::clamp(cfg.delay_steps, 0, static_cast<int>(kMaxDelaySteps));
    cfg_.omega_min = std::max(0.05, std::isfinite(cfg.omega_min) ? cfg.omega_min : 0.15);
    cfg_.bump_thresh_mps2 = std::max(0.25, std::isfinite(cfg.bump_thresh_mps2) ? cfg.bump_thresh_mps2 : 2.5);
    cfg_.forgetting_factor = std::clamp(
        std::isfinite(cfg.forgetting_factor) ? cfg.forgetting_factor : 0.985, 0.90, 0.999);
    cfg_.max_step_rate = std::clamp(
        std::isfinite(cfg.max_step_rate) ? cfg.max_step_rate : 0.08, 0.005, 0.50);
    cfg_.p_min = std::clamp(std::isfinite(cfg.p_min) ? cfg.p_min : 0.01, 1.0e-4, 1.0);
    cfg_.p_max = std::clamp(std::isfinite(cfg.p_max) ? cfg.p_max : 2.0, cfg_.p_min, 20.0);
    cfg_.huber_delta_radps = std::max(0.05, std::isfinite(cfg.huber_delta_radps) ? cfg.huber_delta_radps : 0.35);
    cfg_.track_width_factor = std::clamp(
        std::isfinite(cfg.track_width_factor) ? cfg.track_width_factor : 1.0, 0.5, 8.0);
    cfg_.roc_delta_chi = std::clamp(
        std::isfinite(cfg.roc_delta_chi) ? cfg.roc_delta_chi : 0.0, -1.0, 3.0);
    cfg_.roc_transition_radius_m = std::clamp(
        std::isfinite(cfg.roc_transition_radius_m) ? cfg.roc_transition_radius_m : 1.5, 0.1, 20.0);
    cfg_.tau_omega = std::max(0.0, std::isfinite(cfg.tau_omega) ? cfg.tau_omega : 0.0);
    reset();
  }

  void reset() noexcept {
    alpha_terrain_ = 1.0;
    beta_ = 1.0;
    p_cov_ = std::clamp(0.5, cfg_.p_min, cfg_.p_max);
    r_filt_ = 0.0;
    cmd_w_ring_.fill(0.0);
    ring_count_ = 0U;
    updates_accepted_ = 0U;
    updates_rejected_ = 0U;
    last_gate_passed_ = false;
  }

  void set_alpha_terrain(double alpha) noexcept {
    alpha_terrain_ = clamp_alpha_terrain(alpha);
    beta_ = 1.0 / alpha_terrain_;
  }

  // Advance delay-aligned nominal regressor and update alpha_terrain when all observability gates hold.
  // Call once per control tick with the command issued on the previous tick and current (v, w_imu, a_z).
  double update(
      double v_meas,
      double w_cmd_issued,
      double w_imu,
      double a_z_mps2,
      double dt_s,
      bool wheel_cmd_consistent = true) noexcept {
    if (!cfg_.enabled) {
      last_gate_passed_ = false;
      return alpha_terrain_;
    }
    if (!std::isfinite(v_meas) || !std::isfinite(w_cmd_issued) || !std::isfinite(w_imu) ||
        !std::isfinite(a_z_mps2) || !std::isfinite(dt_s) || !(dt_s > 1.0e-5)) {
      last_gate_passed_ = false;
      ++updates_rejected_;
      return alpha_terrain_;
    }

    // 1. Delay-align commanded yaw rate using fixed-size ring buffer (zero heap).
    double w_cmd_eff = w_cmd_issued;
    const std::size_t d_steps = static_cast<std::size_t>(cfg_.delay_steps);
    if (d_steps > 0U) {
      if (ring_count_ >= d_steps) {
        w_cmd_eff = cmd_w_ring_[0];
        for (std::size_t i = 0; i + 1U < d_steps; ++i) {
          cmd_w_ring_[i] = cmd_w_ring_[i + 1U];
        }
        cmd_w_ring_[d_steps - 1U] = w_cmd_issued;
      } else {
        cmd_w_ring_[ring_count_++] = w_cmd_issued;
        w_cmd_eff = 0.0;
      }
    }

    // 2. Compute nominal ROC scrub and advance lag-filtered yaw-rate regressor r_k.
    const double chi_nom = icr_effective_chi(
        v_meas,
        w_imu,
        1.0,
        cfg_.track_width_factor,
        cfg_.roc_delta_chi,
        cfg_.roc_transition_radius_m);
    const double r_target = w_cmd_eff / std::max(kIcrChiFloor, chi_nom);
    r_filt_ = evolve_first_order_lag(r_filt_, r_target, cfg_.tau_omega, dt_s);

    // 3. Strict observability, bump-shock, sign, and wheel/command consistency gates.
    const bool exc_ok = (std::abs(r_filt_) > cfg_.omega_min) && (std::abs(w_imu) > cfg_.omega_min);
    const bool sign_ok = (r_filt_ * w_imu) > 0.0;
    const bool bump_ok = std::abs(a_z_mps2 - 9.81) < cfg_.bump_thresh_mps2;
    const double ratio = std::abs(w_imu) / std::max(std::abs(r_filt_), 1.0e-4);
    const bool ratio_ok = wheel_cmd_consistent && (ratio >= 0.25) && (ratio <= 3.0);

    if (!(exc_ok && sign_ok && bump_ok && ratio_ok)) {
      last_gate_passed_ = false;
      ++updates_rejected_;
      return alpha_terrain_;
    }

    // 4. Bounded exponential-forgetting 1D RLS on beta = 1 / alpha_terrain.
    const double r = r_filt_;
    const double raw_err = w_imu - beta_ * r;
    const double err = std::clamp(raw_err, -cfg_.huber_delta_radps, cfg_.huber_delta_radps);
    const double denom = cfg_.forgetting_factor + r * p_cov_ * r;
    if (!(denom > 1.0e-12) || !std::isfinite(denom)) {
      last_gate_passed_ = false;
      ++updates_rejected_;
      return alpha_terrain_;
    }
    const double gain = (p_cov_ * r) / denom;
    constexpr double kBetaMin = 1.0 / kAlphaTerrainMax;
    constexpr double kBetaMax = 1.0 / kAlphaTerrainMin;
    beta_ = std::clamp(beta_ + gain * err, kBetaMin, kBetaMax);
    p_cov_ = std::clamp((p_cov_ - gain * r * p_cov_) / cfg_.forgetting_factor, cfg_.p_min, cfg_.p_max);

    const double alpha_target = clamp_alpha_terrain(1.0 / beta_);
    const double delta = std::clamp(alpha_target - alpha_terrain_, -cfg_.max_step_rate, cfg_.max_step_rate);
    alpha_terrain_ = clamp_alpha_terrain(alpha_terrain_ + delta);
    last_gate_passed_ = true;
    ++updates_accepted_;
    return alpha_terrain_;
  }

  bool enabled() const noexcept { return cfg_.enabled; }
  double alpha_terrain() const noexcept { return alpha_terrain_; }
  double covariance() const noexcept { return p_cov_; }
  double filtered_regressor() const noexcept { return r_filt_; }
  bool last_gate_passed() const noexcept { return last_gate_passed_; }
  std::uint64_t updates_accepted() const noexcept { return updates_accepted_; }
  std::uint64_t updates_rejected() const noexcept { return updates_rejected_; }

 private:
  Config cfg_{};
  double alpha_terrain_{1.0};
  double beta_{1.0};
  double p_cov_{0.5};
  double r_filt_{0.0};
  std::array<double, kMaxDelaySteps + 1U> cmd_w_ring_{};
  std::size_t ring_count_{0U};
  std::uint64_t updates_accepted_{0U};
  std::uint64_t updates_rejected_{0U};
  bool last_gate_passed_{false};
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_TERRAIN_ADAPTER_HPP_
