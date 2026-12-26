// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include "autotunempc_core/field_guards.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

namespace autotunempc {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
}  // namespace

double wrap_angle(double angle) noexcept {
  if (!std::isfinite(angle)) {
    return 0.0;
  }
  double w = std::fmod(angle + kPi, kTwoPi);
  if (w < 0.0) {
    w += kTwoPi;
  }
  return w - kPi;
}

double yaw_from_quaternion(double x, double y, double z, double w) noexcept {
  const double norm_sq = x * x + y * y + z * z + w * w;
  if (!std::isfinite(norm_sq) || norm_sq < 1.0e-6) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const double sin_yaw = 2.0 * (w * z + x * y);
  const double cos_yaw = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(sin_yaw, cos_yaw);
}

bool all_finite(const StateVec& v) noexcept {
  for (double item : v) {
    if (!std::isfinite(item)) {
      return false;
    }
  }
  return true;
}

bool all_finite_input(const InputVec& v) noexcept {
  for (double item : v) {
    if (!std::isfinite(item)) {
      return false;
    }
  }
  return true;
}

InputVec safe_stop_command() noexcept {
  if constexpr (kHoverSafe) {
    return kHoverCommand;
  } else {
    InputVec z{};
    z.fill(0.0);
    return z;
  }
}

InputVec slew_toward(
    const InputVec& previous,
    const InputVec& target,
    const InputVec& u_min,
    const InputVec& u_max,
    const InputVec& du_min,
    const InputVec& du_max) noexcept {
  InputVec out{};
  for (std::size_t i = 0; i < kNu; ++i) {
    const double goal = std::isfinite(target[i]) ? target[i] : 0.0;
    const double prev = std::isfinite(previous[i]) ? previous[i] : goal;
    const double lo_du = prev + du_min[i];
    const double hi_du = prev + du_max[i];
    const double stepped = std::clamp(goal, lo_du, hi_du);
    out[i] = std::clamp(stepped, u_min[i], u_max[i]);
  }
  return out;
}

StateVec unwrap_reference(const StateVec& state, const StateVec& reference) noexcept {
  StateVec out = reference;
  if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    constexpr std::size_t idx = static_cast<std::size_t>(kHeadingIndex);
    out[idx] = state[idx] + wrap_angle(reference[idx] - state[idx]);
  }
  return out;
}

GoalLatchResult evaluate_goal_latch(
    const StateVec& state,
    const StateVec& reference,
    bool currently_latched,
    double pos_tol,
    double yaw_tol,
    double reengage_factor,
    const InputVec& stop_command,
    bool ignore_goal_yaw) noexcept {
  constexpr std::size_t kPosAxes = kHoverSafe ? (kNx >= 3 ? 3 : kNx) : (kNx >= 2 ? 2 : kNx);
  double dist_sq = 0.0;
  for (std::size_t i = 0; i < kPosAxes; ++i) {
    const double d = state[i] - reference[i];
    dist_sq += d * d;
  }
  const double pos_err = std::sqrt(dist_sq);
  double yaw_err = 0.0;
  if constexpr (!kHoverSafe && kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    if (!ignore_goal_yaw) {
      constexpr std::size_t idx = static_cast<std::size_t>(kHeadingIndex);
      yaw_err = std::abs(wrap_angle(state[idx] - reference[idx]));
    }
  }
  const double safe_pos_tol = (std::isfinite(pos_tol) && pos_tol > 0.0) ? pos_tol : kDefaultGoalPosTol;
  const double safe_yaw_tol = (std::isfinite(yaw_tol) && yaw_tol > 0.0) ? yaw_tol : kDefaultGoalYawTol;
  const double factor = (std::isfinite(reengage_factor) && reengage_factor >= 1.0) ? reengage_factor : 1.0;
  const bool yaw_inside = ignore_goal_yaw || (yaw_err <= safe_yaw_tol);
  const bool yaw_outside = !ignore_goal_yaw && (yaw_err > factor * safe_yaw_tol);
  const bool inside = (pos_err <= safe_pos_tol) && yaw_inside;
  const bool outside = (pos_err > factor * safe_pos_tol) || yaw_outside;
  if ((currently_latched && !outside) || (!currently_latched && inside)) {
    return GoalLatchResult{true, stop_command};
  }
  return GoalLatchResult{false, stop_command};
}

void ShiftedHorizonFallback::update_valid(const HorizonInputs& horizon) noexcept {
  for (std::size_t k = 0; k < kHorizon; ++k) {
    if (!all_finite_input(horizon[k])) {
      consecutive_fallbacks_ = 0;
      last_reason_ = "";
      return;
    }
  }
  horizon_ = horizon;
  has_horizon_ = true;
  consecutive_fallbacks_ = 0;
  last_reason_ = "";
}

void ShiftedHorizonFallback::clear_horizon() noexcept {
  has_horizon_ = false;
  consecutive_fallbacks_ = 0;
}

ShiftedHorizonFallback::FallbackStep ShiftedHorizonFallback::step_fallback(
    const InputVec& previous,
    const InputVec& stop_command,
    const InputVec& u_min,
    const InputVec& u_max,
    const InputVec& du_min,
    const InputVec& du_max,
    int max_steps,
    const char* reason) noexcept {
  ++consecutive_fallbacks_;
  ++total_fallbacks_;
  last_reason_ = (reason != nullptr && reason[0] != '\0') ? reason : "infeasible";
  const std::uint32_t limit = max_steps > 0 ? static_cast<std::uint32_t>(max_steps) : 0U;
  if (consecutive_fallbacks_ <= limit && has_horizon_) {
    const std::size_t idx = std::min<std::size_t>(consecutive_fallbacks_, kHorizon - 1);
    const InputVec& tail = horizon_[idx];
    const double ramp = std::max(
        0.0,
        1.0 - static_cast<double>(consecutive_fallbacks_) / static_cast<double>(limit + 1U));
    InputVec target{};
    for (std::size_t i = 0; i < kNu; ++i) {
      target[i] = stop_command[i] + ramp * (tail[i] - stop_command[i]);
    }
    return FallbackStep{
        slew_toward(previous, target, u_min, u_max, du_min, du_max),
        HealthState::SHIFTED_FALLBACK,
        false};
  }
  return FallbackStep{
      slew_toward(previous, stop_command, u_min, u_max, du_min, du_max),
      HealthState::ESTOP,
      true};
}

void OdomWatchdog::configure(
    double timeout_s,
    int recovery_samples,
    double recovery_ratio,
    double max_twist_jump,
    int spike_limit,
    double max_pose_jump_m,
    double max_speed_mps,
    int frozen_stamp_limit) noexcept {
  timeout_s_ = std::max(1.0e-3, timeout_s);
  recovery_samples_ = std::max(1, recovery_samples);
  recovery_ratio_ = std::clamp(recovery_ratio, 0.25, 0.95);
  max_twist_jump_ = std::max(0.5, max_twist_jump);
  spike_limit_ = std::max(1, spike_limit);
  max_pose_jump_m_ = std::max(0.25, max_pose_jump_m);
  max_speed_mps_ = std::max(0.5, max_speed_mps);
  frozen_stamp_limit_ = std::max(2, frozen_stamp_limit);
}

void OdomWatchdog::reset() noexcept {
  has_last_valid_ = false;
  last_valid_s_ = 0.0;
  has_last_pose_ = false;
  has_last_twist_ = false;
  has_last_stamp_ = false;
  last_header_stamp_s_ = 0.0;
  frozen_stamp_streak_ = 0;
  has_valid_stamp_age_ = false;
  has_aligned_stamp_ = false;
  last_aligned_stamp_s_ = 0.0;
  last_stamp_age_s_ = 0.0;
  last_odom_dt_s_ = 0.0;
  has_candidate_ = false;
  candidate_time_s_ = 0.0;
  candidate_streak_ = 0;
  relocalized_ = false;
  seen_once_ = false;
  timed_out_ = true;
  degraded_ = false;
  consecutive_bad_ = 0;
  recovery_streak_ = 0;
}

bool OdomWatchdog::consume_relocalized() noexcept {
  const bool flag = relocalized_;
  relocalized_ = false;
  return flag;
}

bool OdomWatchdog::record_bad() noexcept {
  ++consecutive_bad_;
  recovery_streak_ = 0;
  if (consecutive_bad_ >= spike_limit_) {
    if (!timed_out_) {
      ++timeout_events_;
    }
    timed_out_ = true;
    degraded_ = true;
  }
  return false;
}

void OdomWatchdog::record_stamp_timing(
    double now_s,
    double header_stamp_s,
    bool has_nonzero_stamp,
    bool had_prev,
    double prev_valid) noexcept {
  const bool has_finite_stamp = has_nonzero_stamp && std::isfinite(header_stamp_s);
  const bool stamp_aligned = has_finite_stamp && (std::abs(now_s - header_stamp_s) <= 1.0);
  if (has_finite_stamp && !stamp_aligned) {
    ++stamp_skew_events_;
  }
  if (stamp_aligned) {
    last_stamp_age_s_ = std::clamp(now_s - header_stamp_s, 0.0, 0.25);
    has_valid_stamp_age_ = true;
    if (has_aligned_stamp_ && header_stamp_s > last_aligned_stamp_s_ + 1.0e-9) {
      last_odom_dt_s_ = std::clamp(header_stamp_s - last_aligned_stamp_s_, 0.0, 0.25);
    } else if (had_prev) {
      last_odom_dt_s_ = std::clamp(now_s - prev_valid, 0.0, 0.25);
    } else {
      last_odom_dt_s_ = 0.0;
    }
    last_aligned_stamp_s_ = header_stamp_s;
    has_aligned_stamp_ = true;
  } else {
    has_valid_stamp_age_ = false;
    last_stamp_age_s_ = had_prev ? std::clamp(now_s - prev_valid, 0.0, 0.25) : 0.0;
    last_odom_dt_s_ = last_stamp_age_s_;
  }
}

double OdomWatchdog::stamp_age_at(double now_s) const noexcept {
  if (!has_last_valid_ || !std::isfinite(now_s)) {
    return 0.0;
  }
  if (has_valid_stamp_age_) {
    return std::clamp(now_s - last_aligned_stamp_s_, 0.0, 0.25);
  }
  return std::clamp(now_s - last_valid_s_, 0.0, 0.25);
}

bool OdomWatchdog::on_odom(
    double now_s,
    double header_stamp_s,
    bool has_nonzero_stamp,
    const StateVec& pose,
    const std::array<double, 3>& twist,
    bool has_twist) noexcept {
  if (!std::isfinite(now_s) || !all_finite(pose)) {
    return record_bad();
  }
  if (has_nonzero_stamp) {
    if (!std::isfinite(header_stamp_s)) {
      return record_bad();
    }
    if (has_last_stamp_ && std::abs(header_stamp_s - last_header_stamp_s_) <= 1.0e-9) {
      ++frozen_stamp_streak_;
      if (frozen_stamp_streak_ >= frozen_stamp_limit_) {
        ++frozen_stamp_events_;
        return record_bad();
      }
    } else {
      frozen_stamp_streak_ = 0;
      last_header_stamp_s_ = header_stamp_s;
      has_last_stamp_ = true;
    }
  }
  if (has_twist) {
    for (double v : twist) {
      if (!std::isfinite(v)) {
        return record_bad();
      }
    }
    if (has_last_twist_) {
      const double dx = twist[0] - last_twist_[0];
      const double dy = twist[1] - last_twist_[1];
      const double dz = twist[2] - last_twist_[2];
      if (std::sqrt(dx * dx + dy * dy + dz * dz) > max_twist_jump_) {
        return record_bad();
      }
    }
  }

  constexpr std::size_t kPosAxes = kNx >= 2 ? 2 : 1;
  if (has_last_pose_) {
    const double dt_gap = has_last_valid_ ? (now_s - last_valid_s_) : 0.0;
    const double dt_eff = std::max(0.0, dt_gap);
    const double jump_limit = std::max(max_pose_jump_m_, max_speed_mps_ * dt_eff + 0.5);
    double jump_sq = 0.0;
    for (std::size_t i = 0; i < kPosAxes; ++i) {
      const double d = pose[i] - last_pose_[i];
      jump_sq += d * d;
    }
    if (std::sqrt(jump_sq) > jump_limit) {
      if (has_candidate_) {
        const double cand_dt = now_s - candidate_time_s_;
        const double cand_eff = std::max(0.0, cand_dt);
        const double cand_limit = std::max(max_pose_jump_m_, max_speed_mps_ * cand_eff + 0.5);
        double cand_sq = 0.0;
        for (std::size_t i = 0; i < kPosAxes; ++i) {
          const double d = pose[i] - candidate_pose_[i];
          cand_sq += d * d;
        }
        const bool cand_gap_ok = (cand_dt >= 0.0) && (cand_dt <= timeout_s_ * recovery_ratio_);
        if (std::sqrt(cand_sq) <= cand_limit && cand_gap_ok) {
          ++candidate_streak_;
          candidate_pose_ = pose;
          candidate_time_s_ = now_s;
        } else {
          candidate_pose_ = pose;
          candidate_time_s_ = now_s;
          candidate_streak_ = 1;
        }
      } else {
        ++teleport_events_;
        candidate_pose_ = pose;
        candidate_time_s_ = now_s;
        has_candidate_ = true;
        candidate_streak_ = 1;
      }
      if (candidate_streak_ >= recovery_samples_ + 1) {
        const bool had_prev_reloc = has_last_valid_;
        const double prev_valid_reloc = last_valid_s_;
        last_pose_ = pose;
        has_last_pose_ = true;
        last_valid_s_ = now_s;
        has_last_valid_ = true;
        record_stamp_timing(now_s, header_stamp_s, has_nonzero_stamp, had_prev_reloc, prev_valid_reloc);
        if (has_twist) {
          last_twist_ = twist;
          has_last_twist_ = true;
        }
        has_candidate_ = false;
        candidate_streak_ = 0;
        consecutive_bad_ = 0;
        timed_out_ = false;
        degraded_ = false;
        recovery_streak_ = recovery_samples_;
        relocalized_ = true;
        return true;
      }
      return record_bad();
    }
  }

  has_candidate_ = false;
  candidate_streak_ = 0;
  if (has_twist) {
    last_twist_ = twist;
    has_last_twist_ = true;
  }
  last_pose_ = pose;
  has_last_pose_ = true;
  consecutive_bad_ = 0;
  const bool had_prev = has_last_valid_;
  const double prev_valid = last_valid_s_;
  last_valid_s_ = now_s;
  has_last_valid_ = true;
  record_stamp_timing(now_s, header_stamp_s, has_nonzero_stamp, had_prev, prev_valid);

  if (!seen_once_) {
    seen_once_ = true;
    timed_out_ = false;
    degraded_ = false;
    recovery_streak_ = recovery_samples_;
    return true;
  }
  if (timed_out_) {
    const double dt_rec = now_s - prev_valid;
    const bool gap_ok = (!had_prev) || (dt_rec >= 0.0 && dt_rec <= timeout_s_ * recovery_ratio_);
    recovery_streak_ = gap_ok ? (recovery_streak_ + 1) : 1;
    if (recovery_streak_ >= recovery_samples_) {
      timed_out_ = false;
      degraded_ = false;
    }
  } else {
    recovery_streak_ = recovery_samples_;
  }
  return true;
}

OdomWatchdog::EvalResult OdomWatchdog::evaluate(
    double now_s,
    const InputVec& previous,
    const InputVec& stop_command,
    const InputVec& u_min,
    const InputVec& u_max,
    const InputVec& du_min,
    const InputVec& du_max) noexcept {
  if (!has_last_valid_ || !std::isfinite(now_s)) {
    timed_out_ = true;
    recovery_streak_ = 0;
    return EvalResult{
        false,
        slew_toward(previous, stop_command, u_min, u_max, du_min, du_max),
        std::numeric_limits<double>::infinity()};
  }
  const double age_s = std::max(0.0, now_s - last_valid_s_);
  if (age_s > timeout_s_) {
    if (!timed_out_) {
      ++timeout_events_;
    }
    timed_out_ = true;
    recovery_streak_ = 0;
  }
  if (timed_out_) {
    return EvalResult{
        false,
        slew_toward(previous, stop_command, u_min, u_max, du_min, du_max),
        age_s};
  }
  return EvalResult{true, previous, age_s};
}

std::size_t format_health_json(const HealthSnapshot& snap, char* out, std::size_t cap) noexcept {
  if (out == nullptr || cap == 0) {
    return 0;
  }
  const double solve_ms = std::isfinite(snap.solve_ms) ? snap.solve_ms : 0.0;
  const double p95_ms = std::isfinite(snap.solve_ms_p95) ? snap.solve_ms_p95 : 0.0;
  const double wcet_ms = std::isfinite(snap.wcet_ms) ? snap.wcet_ms : 0.0;
  const double budget_ms = std::isfinite(snap.budget_ms) ? snap.budget_ms : 0.0;
  const double alpha_terrain = std::isfinite(snap.alpha_terrain) ? snap.alpha_terrain : 1.0;
  const char* backend = (snap.backend != nullptr && snap.backend[0] != '\0') ? snap.backend : "c99";
  const char* reason = (snap.reason != nullptr) ? snap.reason : "";

  int written = 0;
  if (snap.odom_age_ms >= 0.0 && std::isfinite(snap.odom_age_ms)) {
    written = std::snprintf(
        out,
        cap,
        "{\"state\":\"%s\",\"solve_ms\":%.3f,\"solve_ms_p95\":%.3f,\"wcet_ms\":%.3f,"
        "\"budget_ms\":%.3f,\"fallback_count\":%llu,\"consecutive_fallbacks\":%u,"
        "\"odom_age_ms\":%.3f,\"goal_latched\":%s,\"alpha_terrain\":%.4f,\"backend\":\"%s\",\"tick\":%llu,\"reason\":\"%s\"}",
        health_state_name(snap.state),
        solve_ms,
        p95_ms,
        wcet_ms,
        budget_ms,
        static_cast<unsigned long long>(snap.fallback_count),
        static_cast<unsigned int>(snap.consecutive_fallbacks),
        snap.odom_age_ms,
        snap.goal_latched ? "true" : "false",
        alpha_terrain,
        backend,
        static_cast<unsigned long long>(snap.tick),
        reason);
  } else {
    written = std::snprintf(
        out,
        cap,
        "{\"state\":\"%s\",\"solve_ms\":%.3f,\"solve_ms_p95\":%.3f,\"wcet_ms\":%.3f,"
        "\"budget_ms\":%.3f,\"fallback_count\":%llu,\"consecutive_fallbacks\":%u,"
        "\"odom_age_ms\":null,\"goal_latched\":%s,\"alpha_terrain\":%.4f,\"backend\":\"%s\",\"tick\":%llu,\"reason\":\"%s\"}",
        health_state_name(snap.state),
        solve_ms,
        p95_ms,
        wcet_ms,
        budget_ms,
        static_cast<unsigned long long>(snap.fallback_count),
        static_cast<unsigned int>(snap.consecutive_fallbacks),
        snap.goal_latched ? "true" : "false",
        alpha_terrain,
        backend,
        static_cast<unsigned long long>(snap.tick),
        reason);
  }
  if (written < 0) {
    out[0] = '\0';
    return 0;
  }
  const std::size_t n = static_cast<std::size_t>(written);
  return n < cap ? n : (cap - 1);
}

}  // namespace autotunempc
