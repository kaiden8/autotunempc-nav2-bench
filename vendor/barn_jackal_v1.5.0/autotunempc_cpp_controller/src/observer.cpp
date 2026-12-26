// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include "autotunempc_core/observer.hpp"

#include <algorithm>
#include <cmath>

#include "autotunempc_core/field_guards.hpp"
#include "autotunempc_core/residual_model.hpp"

extern "C" {
#include "mpc_f_disc.h"
#if AUTOTUNEMPC_HAS_TERRAIN_PARAM
#include "mpc_f_disc_terrain.h"
#endif
}

namespace autotunempc {

StateVec nominal_step(
    const StateVec& state,
    const InputVec& control,
    const DistVec& disturbance,
    double alpha_terrain) noexcept {
  StateVec next{};
#if AUTOTUNEMPC_HAS_TERRAIN_PARAM
  const double alpha_clamped = clamp_alpha_terrain(alpha_terrain);
  const casadi_real* arg[4];
  casadi_real* res[1];
  arg[0] = state.data();
  arg[1] = control.data();
  arg[2] = (kNd > 0) ? disturbance.data() : nullptr;
  arg[3] = &alpha_clamped;
  res[0] = next.data();
  f_disc_terrain(arg, res, nullptr, nullptr, 0);
#else
  (void)alpha_terrain;
  const casadi_real* arg[3];
  casadi_real* res[1];
  arg[0] = state.data();
  arg[1] = control.data();
  arg[2] = (kNd > 0) ? disturbance.data() : nullptr;
  res[0] = next.data();
  f_disc(arg, res, nullptr, nullptr, 0);
#endif
  if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    next[static_cast<std::size_t>(kHeadingIndex)] = wrap_angle(next[static_cast<std::size_t>(kHeadingIndex)]);
  }
  return next;
}

StateVec augmented_step(
    const StateVec& state,
    const InputVec& control,
    const DistVec& disturbance,
    double alpha_terrain) noexcept {
  StateVec next = nominal_step(state, control, disturbance, alpha_terrain);
  if constexpr (kEnableResidualDynamics) {
    StateVec r_hat{};
    ResidualModel::eval(state.data(), control.data(), r_hat.data());
    for (std::size_t i = 0; i < kNx; ++i) {
      next[i] += kDt * r_hat[i];
    }
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      next[static_cast<std::size_t>(kHeadingIndex)] = wrap_angle(next[static_cast<std::size_t>(kHeadingIndex)]);
    }
  }
  return next;
}

StateVec predict_solve_state(
    const StateVec& state,
    const InputVec& held_command,
    double seconds,
    double alpha_terrain) noexcept {
  StateVec predicted = state;
  if (seconds <= 1.0e-9 || kDt <= 1.0e-9) {
    return predicted;
  }
  const int count = static_cast<int>(std::floor(seconds / kDt + 0.5));
  DistVec zero_d{};
  zero_d.fill(0.0);
  for (int i = 0; i < std::max(0, count); ++i) {
    predicted = augmented_step(predicted, held_command, zero_d, alpha_terrain);
  }
  return predicted;
}

void DelayCompensator::configure(int delay_steps) noexcept {
  delay_steps_ = std::clamp(delay_steps, 0, static_cast<int>(kMaxDelaySteps));
  alpha_terrain_ = 1.0;
  reset();
}

void DelayCompensator::reset() noexcept {
  for (auto& cmd : buffer_) {
    cmd.fill(0.0);
  }
}

DelayCompensator::Prediction DelayCompensator::predict(
    const StateVec& measured,
    const DistVec& disturbance) const noexcept {
  StateVec state = measured;
  for (int i = 0; i < delay_steps_; ++i) {
    state = augmented_step(state, buffer_[static_cast<std::size_t>(i)], disturbance, alpha_terrain_);
  }
  InputVec prev{};
  prev.fill(0.0);
  if (delay_steps_ > 0) {
    prev = buffer_[static_cast<std::size_t>(delay_steps_ - 1)];
  }
  return Prediction{state, prev};
}

void DelayCompensator::push(const InputVec& command) noexcept {
  if (delay_steps_ <= 0) {
    return;
  }
  for (int i = 0; i + 1 < delay_steps_; ++i) {
    buffer_[static_cast<std::size_t>(i)] = buffer_[static_cast<std::size_t>(i + 1)];
  }
  buffer_[static_cast<std::size_t>(delay_steps_ - 1)] = command;
}

InputVec DelayCompensator::oldest_command(const InputVec& fallback) const noexcept {
  if (delay_steps_ <= 0) {
    return fallback;
  }
  return buffer_[0];
}

void DisturbanceObserver::configure(
    double gain,
    double lpf_alpha,
    bool has_d_hat_max,
    double d_hat_max,
    const StateVec& observer_clip) noexcept {
  gain_ = std::clamp(gain, 0.05, 0.6);
  lpf_alpha_ = std::clamp(lpf_alpha, 1.0e-4, 1.0);
  has_d_hat_max_ = has_d_hat_max;
  d_hat_max_ = std::max(0.0, d_hat_max);
  for (std::size_t i = 0; i < kNx; ++i) {
    observer_clip_[i] = (std::isfinite(observer_clip[i]) && observer_clip[i] > 0.0)
                            ? observer_clip[i]
                            : kObserverClip[i];
  }
  reset();
}

void DisturbanceObserver::reset() noexcept {
  d_hat_.fill(0.0);
}

StateVec DisturbanceObserver::residual(
    const StateVec& previous_state,
    const InputVec& previous_command,
    const StateVec& measured,
    double elapsed_s) const noexcept {
  DistVec zero_d{};
  zero_d.fill(0.0);
  StateVec predicted = previous_state;
  double ratio = 1.0;
  if (elapsed_s > 0.0) {
    ratio = elapsed_s / std::max(kDt, 1.0e-6);
    const double nearest = std::round(ratio);
    if (nearest >= 1.0 && std::abs(ratio - nearest) <= 0.05) {
      ratio = nearest;
    }
    const int whole = static_cast<int>(std::floor(ratio));
    const double frac = ratio - static_cast<double>(whole);
    for (int i = 0; i < std::max(0, whole); ++i) {
      predicted = augmented_step(predicted, previous_command, zero_d, alpha_terrain_);
    }
    if (frac > 1.0e-6) {
      const StateVec nxt = augmented_step(predicted, previous_command, zero_d, alpha_terrain_);
      for (std::size_t i = 0; i < kNx; ++i) {
        double delta = nxt[i] - predicted[i];
        if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
          if (i == static_cast<std::size_t>(kHeadingIndex)) {
            delta = wrap_angle(delta);
          }
        }
        predicted[i] += frac * delta;
      }
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        predicted[static_cast<std::size_t>(kHeadingIndex)] =
            wrap_angle(predicted[static_cast<std::size_t>(kHeadingIndex)]);
      }
    }
  } else {
    predicted = augmented_step(previous_state, previous_command, zero_d, alpha_terrain_);
  }

  StateVec err{};
  for (std::size_t i = 0; i < kNx; ++i) {
    err[i] = measured[i] - predicted[i];
  }
  if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    err[static_cast<std::size_t>(kHeadingIndex)] = wrap_angle(err[static_cast<std::size_t>(kHeadingIndex)]);
  }
  if (ratio > 1.0e-6) {
    for (double& v : err) {
      v /= ratio;
    }
  }
  return err;
}

StateVec DisturbanceObserver::update(
    const StateVec& previous_state,
    const InputVec& previous_command,
    const StateVec& measured,
    double elapsed_s) noexcept {
  const StateVec err = residual(previous_state, previous_command, measured, elapsed_s);
  for (std::size_t i = 0; i < kNx; ++i) {
    const double est = std::isfinite(d_hat_[i]) ? d_hat_[i] : 0.0;
    const double lim = std::max(0.0, observer_clip_[i]);
    const double bound = std::max(0.0, has_d_hat_max_ ? std::min(lim, std::max(0.0, d_hat_max_)) : lim);
    if (!std::isfinite(err[i])) {
      d_hat_[i] = std::clamp(est, -bound, bound);
      continue;
    }
    const double innov = err[i] - est;
    const double delta = 0.5 * bound;
    double gated_innov = 0.0;
    if (delta > 1.0e-12) {
      const double abs_in = std::abs(innov);
      if (abs_in <= delta) {
        gated_innov = innov;
      } else {
        const double excess = (abs_in / delta) - 1.0;
        gated_innov = std::copysign(delta / (1.0 + excess * excess), innov);
      }
    }
    const double updated = std::clamp(est + gain_ * gated_innov, -bound, bound);
    const double filtered = (1.0 - lpf_alpha_) * est + lpf_alpha_ * updated;
    d_hat_[i] = std::clamp(filtered, -bound, bound);
  }
  return d_hat_;
}

void OffsetFreePredictor::configure(
    int delay_steps,
    bool observe,
    double gain,
    double lpf_alpha,
    bool has_d_hat_max,
    double d_hat_max,
    const StateVec& observer_clip) noexcept {
  delay_.configure(delay_steps);
  observe_ = observe;
  observer_.configure(gain, lpf_alpha, has_d_hat_max, d_hat_max, observer_clip);
  reset();
}

void OffsetFreePredictor::reset() noexcept {
  delay_.reset();
  observer_.reset();
  has_previous_state_ = false;
  has_applied_ = false;
  accum_s_ = 0.0;
  u_accum_.fill(0.0);
  u_weight_ = 0.0;
  delay_due_ = 0;
  using_elapsed_ = false;
}

OffsetFreePredictor::Correction OffsetFreePredictor::correct(
    const StateVec& measured,
    double elapsed_s) noexcept {
  if (elapsed_s <= 0.0) {
    using_elapsed_ = false;
    if (observe_ && has_previous_state_ && has_applied_) {
      observer_.update(previous_state_, applied_, measured, 0.0);
    }
  } else {
    using_elapsed_ = true;
    const double dt_model = std::max(kDt, 1.0e-6);
    if (has_previous_state_ && has_applied_ && std::isfinite(elapsed_s)) {
      if (elapsed_s > 10.0 * dt_model) {
        previous_state_ = measured;
        accum_s_ = 0.0;
        u_accum_.fill(0.0);
        u_weight_ = 0.0;
        delay_due_ = 0;
      } else {
        accum_s_ += elapsed_s;
        for (std::size_t i = 0; i < kNu; ++i) {
          u_accum_[i] += applied_[i] * elapsed_s;
        }
        u_weight_ += elapsed_s;
        if (accum_s_ >= 0.85 * dt_model) {
          InputVec u_eff{};
          const double inv_w = 1.0 / std::max(u_weight_, 1.0e-9);
          for (std::size_t i = 0; i < kNu; ++i) {
            u_eff[i] = u_accum_[i] * inv_w;
          }
          if (observe_) {
            observer_.update(previous_state_, u_eff, measured, accum_s_);
          }
          delay_due_ = std::max(1, static_cast<int>(std::round(accum_s_ / dt_model)));
          previous_state_ = measured;
          accum_s_ = 0.0;
          u_accum_.fill(0.0);
          u_weight_ = 0.0;
        }
      }
    }
  }
  DistVec zero_d{};
  zero_d.fill(0.0);
  const auto pred = delay_.predict(measured, zero_d);
  StateVec bias{};
  bias.fill(0.0);
  if (observe_) {
    bias = observer_.d_hat();
  }
  return Correction{pred.state, pred.previous_input, bias};
}

void OffsetFreePredictor::push(
    const StateVec& measured,
    const InputVec& applied,
    const InputVec& issued) noexcept {
  if (!using_elapsed_) {
    previous_state_ = measured;
    has_previous_state_ = true;
    applied_ = applied;
    has_applied_ = true;
    delay_.push(issued);
    return;
  }
  const bool first_push = !has_previous_state_;
  if (first_push) {
    previous_state_ = measured;
    has_previous_state_ = true;
    accum_s_ = 0.0;
    u_accum_.fill(0.0);
    u_weight_ = 0.0;
  }
  applied_ = applied;
  has_applied_ = true;
  if (first_push) {
    delay_.push(issued);
  } else if (delay_due_ > 0) {
    const int count = std::min(delay_due_, std::max(1, delay_.delay_steps()));
    for (int i = 0; i < count; ++i) {
      delay_.push(issued);
    }
    delay_due_ = 0;
  }
}

}  // namespace autotunempc
