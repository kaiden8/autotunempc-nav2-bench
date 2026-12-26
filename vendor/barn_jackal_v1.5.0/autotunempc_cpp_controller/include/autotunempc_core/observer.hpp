// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_OBSERVER_HPP_
#define AUTOTUNEMPC_CORE_OBSERVER_HPP_

#include <array>
#include <cstddef>

#include "autotunempc_core/types.hpp"

namespace autotunempc {

// Evaluates CasADi-generated discrete dynamics f_disc(x, u, d) (or f_disc_terrain when kHasTerrainParam) with zero heap allocation.
StateVec nominal_step(
    const StateVec& state,
    const InputVec& control,
    const DistVec& disturbance,
    double alpha_terrain = 1.0) noexcept;

// Evaluates nominal_step + optional OOD-gated residual dt * r_hat(x, u) when kEnableResidualDynamics is true.
StateVec augmented_step(
    const StateVec& state,
    const InputVec& control,
    const DistVec& disturbance,
    double alpha_terrain = 1.0) noexcept;

// Rolls state forward by transport/solve latency seconds using augmented_step.
StateVec predict_solve_state(
    const StateVec& state,
    const InputVec& held_command,
    double seconds,
    double alpha_terrain = 1.0) noexcept;

class DelayCompensator {
 public:
  DelayCompensator() noexcept = default;

  void configure(int delay_steps) noexcept;
  void reset() noexcept;
  void set_alpha_terrain(double alpha_terrain) noexcept { alpha_terrain_ = clamp_alpha_terrain(alpha_terrain); }
  double alpha_terrain() const noexcept { return alpha_terrain_; }

  struct Prediction {
    StateVec state{};
    InputVec previous_input{};
  };

  Prediction predict(const StateVec& measured, const DistVec& disturbance) const noexcept;
  void push(const InputVec& command) noexcept;
  InputVec oldest_command(const InputVec& fallback) const noexcept;
  int delay_steps() const noexcept { return delay_steps_; }

 private:
  int delay_steps_{0};
  double alpha_terrain_{1.0};
  std::array<InputVec, kMaxDelaySteps> buffer_{};
};

class DisturbanceObserver {
 public:
  DisturbanceObserver() noexcept = default;

  void configure(
      double gain,
      double lpf_alpha,
      bool has_d_hat_max,
      double d_hat_max,
      const StateVec& observer_clip = kObserverClip) noexcept;
  void reset() noexcept;
  void set_alpha_terrain(double alpha_terrain) noexcept { alpha_terrain_ = clamp_alpha_terrain(alpha_terrain); }
  double alpha_terrain() const noexcept { return alpha_terrain_; }

  StateVec residual(
      const StateVec& previous_state,
      const InputVec& previous_command,
      const StateVec& measured,
      double elapsed_s) const noexcept;

  StateVec update(
      const StateVec& previous_state,
      const InputVec& previous_command,
      const StateVec& measured,
      double elapsed_s) noexcept;

  const StateVec& d_hat() const noexcept { return d_hat_; }

 private:
  double gain_{kDefaultObserverGain};
  double lpf_alpha_{kDefaultObserverLpfAlpha};
  bool has_d_hat_max_{kDefaultHasDhatMax};
  double d_hat_max_{kDefaultDhatMax};
  double alpha_terrain_{1.0};
  StateVec observer_clip_{kObserverClip};
  StateVec d_hat_{};
};

class BodyVelocityEso {
 public:
  BodyVelocityEso() noexcept = default;

  void configure(double gain, double lpf_alpha, double clip_v, double clip_w) noexcept {
    gain_ = std::clamp(gain, 0.05, 0.8);
    lpf_alpha_ = std::clamp(lpf_alpha, 1.0e-3, 1.0);
    clip_v_ = std::max(0.0, clip_v);
    clip_w_ = std::max(0.0, clip_w);
    reset();
  }
  void reset() noexcept {
    d_v_ = 0.0;
    d_omega_ = 0.0;
    d_lat_ = 0.0;
  }
  void update(
      double v_meas,
      double omega_meas,
      double v_model,
      double omega_model,
      double lat_meas = 0.0,
      double lat_model = 0.0) noexcept {
    if (!std::isfinite(v_meas) || !std::isfinite(omega_meas) || !std::isfinite(v_model) || !std::isfinite(omega_model) ||
        !std::isfinite(lat_meas) || !std::isfinite(lat_model)) {
      return;
    }
    const double innov_v = v_meas - v_model - d_v_;
    const double innov_w = omega_meas - omega_model - d_omega_;
    const double innov_lat = lat_meas - lat_model - d_lat_;
    const double raw_v = d_v_ + gain_ * innov_v;
    const double raw_w = d_omega_ + gain_ * innov_w;
    const double raw_lat = d_lat_ + gain_ * innov_lat;
    d_v_ = std::clamp((1.0 - lpf_alpha_) * d_v_ + lpf_alpha_ * raw_v, -clip_v_, clip_v_);
    d_omega_ = std::clamp((1.0 - lpf_alpha_) * d_omega_ + lpf_alpha_ * raw_w, -clip_w_, clip_w_);
    d_lat_ = std::clamp((1.0 - lpf_alpha_) * d_lat_ + lpf_alpha_ * raw_lat, -clip_v_, clip_v_);
  }
  double d_v() const noexcept { return d_v_; }
  double d_omega() const noexcept { return d_omega_; }
  double d_lat() const noexcept { return d_lat_; }

 private:
  double gain_{0.35};
  double lpf_alpha_{0.45};
  double clip_v_{0.8};
  double clip_w_{1.2};
  double d_v_{0.0};
  double d_omega_{0.0};
  double d_lat_{0.0};
};

class OffsetFreePredictor {
 public:
  OffsetFreePredictor() noexcept = default;

  void configure(
      int delay_steps,
      bool observe,
      double gain,
      double lpf_alpha,
      bool has_d_hat_max,
      double d_hat_max,
      const StateVec& observer_clip = kObserverClip) noexcept;

  void reset() noexcept;
  void set_alpha_terrain(double alpha_terrain) noexcept {
    const double a = clamp_alpha_terrain(alpha_terrain);
    delay_.set_alpha_terrain(a);
    observer_.set_alpha_terrain(a);
  }
  double alpha_terrain() const noexcept { return observer_.alpha_terrain(); }

  struct Correction {
    StateVec state_pred{};
    InputVec u_prev{};
    StateVec d_hat{};
  };

  // elapsed_s <= 0.0 uses single-step dt cadence; elapsed_s > 0.0 gates/scales for arbitrary loop rates.
  Correction correct(const StateVec& measured, double elapsed_s) noexcept;
  void push(const StateVec& measured, const InputVec& applied, const InputVec& issued) noexcept;

  bool active() const noexcept { return delay_.delay_steps() > 0 || observe_; }
  bool observe() const noexcept { return observe_; }
  int delay_steps() const noexcept { return delay_.delay_steps(); }
  InputVec oldest_delayed(const InputVec& fallback) const noexcept { return delay_.oldest_command(fallback); }
  const StateVec& d_hat() const noexcept { return observer_.d_hat(); }
  StateVec residual(
      const StateVec& previous_state,
      const InputVec& previous_command,
      const StateVec& measured,
      double elapsed_s) const noexcept {
    return observer_.residual(previous_state, previous_command, measured, elapsed_s);
  }

 private:
  bool observe_{false};
  DelayCompensator delay_{};
  DisturbanceObserver observer_{};

  bool has_previous_state_{false};
  StateVec previous_state_{};
  bool has_applied_{false};
  InputVec applied_{};
  double accum_s_{0.0};
  InputVec u_accum_{};
  double u_weight_{0.0};
  int delay_due_{0};
  bool using_elapsed_{false};
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_OBSERVER_HPP_
