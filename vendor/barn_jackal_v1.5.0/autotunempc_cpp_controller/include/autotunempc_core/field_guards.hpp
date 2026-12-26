// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_FIELD_GUARDS_HPP_
#define AUTOTUNEMPC_CORE_FIELD_GUARDS_HPP_

#include <array>
#include <cstddef>
#include <cstdint>

#include "autotunempc_core/types.hpp"

namespace autotunempc {

double wrap_angle(double angle) noexcept;

// Returns NaN if norm_sq < 1e-6 or any quaternion component is non-finite.
double yaw_from_quaternion(double x, double y, double z, double w) noexcept;

bool all_finite(const StateVec& v) noexcept;
bool all_finite_input(const InputVec& v) noexcept;

InputVec safe_stop_command() noexcept;

InputVec slew_toward(
    const InputVec& previous,
    const InputVec& target,
    const InputVec& u_min,
    const InputVec& u_max,
    const InputVec& du_min,
    const InputVec& du_max) noexcept;

StateVec unwrap_reference(const StateVec& state, const StateVec& reference) noexcept;

struct GoalLatchResult {
  bool latched{false};
  InputVec command{};
};

GoalLatchResult evaluate_goal_latch(
    const StateVec& state,
    const StateVec& reference,
    bool currently_latched,
    double pos_tol,
    double yaw_tol,
    double reengage_factor,
    const InputVec& stop_command,
    bool ignore_goal_yaw = false) noexcept;

class ShiftedHorizonFallback {
 public:
  ShiftedHorizonFallback() noexcept = default;

  void update_valid(const HorizonInputs& horizon) noexcept;
  void clear_horizon() noexcept;

  struct FallbackStep {
    InputVec command{};
    HealthState health_state{HealthState::ESTOP};
    bool stopped{true};
  };

  FallbackStep step_fallback(
      const InputVec& previous,
      const InputVec& stop_command,
      const InputVec& u_min,
      const InputVec& u_max,
      const InputVec& du_min,
      const InputVec& du_max,
      int max_steps,
      const char* reason) noexcept;

  std::uint32_t consecutive_fallbacks() const noexcept { return consecutive_fallbacks_; }
  std::uint64_t total_fallbacks() const noexcept { return total_fallbacks_; }
  const char* last_reason() const noexcept { return last_reason_; }

 private:
  HorizonInputs horizon_{};
  bool has_horizon_{false};
  std::uint32_t consecutive_fallbacks_{0};
  std::uint64_t total_fallbacks_{0};
  const char* last_reason_{""};
};

class OdomWatchdog {
 public:
  OdomWatchdog() noexcept = default;

  void configure(
      double timeout_s,
      int recovery_samples,
      double recovery_ratio,
      double max_twist_jump,
      int spike_limit,
      double max_pose_jump_m,
      double max_speed_mps,
      int frozen_stamp_limit) noexcept;

  void reset() noexcept;

  // Returns true if the packet was accepted, false if rejected as bad/spiked/teleport/frozen.
  bool on_odom(
      double now_s,
      double header_stamp_s,
      bool has_nonzero_stamp,
      const StateVec& pose,
      const std::array<double, 3>& twist,
      bool has_twist) noexcept;

  struct EvalResult {
    bool ok{false};
    InputVec command{};
    double age_s{0.0};
  };

  EvalResult evaluate(
      double now_s,
      const InputVec& previous,
      const InputVec& stop_command,
      const InputVec& u_min,
      const InputVec& u_max,
      const InputVec& du_min,
      const InputVec& du_max) noexcept;

  bool consume_relocalized() noexcept;
  bool timed_out() const noexcept { return timed_out_; }
  bool degraded() const noexcept { return degraded_; }
  bool seen_once() const noexcept { return seen_once_; }
  bool has_last_valid() const noexcept { return has_last_valid_; }
  double last_valid_s() const noexcept { return last_valid_s_; }
  double last_stamp_age_s() const noexcept { return last_stamp_age_s_; }
  double last_odom_dt_s() const noexcept { return last_odom_dt_s_; }
  bool has_valid_stamp_age() const noexcept { return has_valid_stamp_age_; }
  double stamp_age_at(double now_s) const noexcept;
  std::uint64_t timeout_events() const noexcept { return timeout_events_; }
  std::uint64_t teleport_events() const noexcept { return teleport_events_; }
  std::uint64_t frozen_stamp_events() const noexcept { return frozen_stamp_events_; }
  std::uint64_t stamp_skew_events() const noexcept { return stamp_skew_events_; }

 private:
  bool record_bad() noexcept;
  void record_stamp_timing(
      double now_s,
      double header_stamp_s,
      bool has_nonzero_stamp,
      bool had_prev,
      double prev_valid) noexcept;

  double timeout_s_{0.15};
  int recovery_samples_{3};
  double recovery_ratio_{0.85};
  double max_twist_jump_{8.0};
  int spike_limit_{3};
  double max_pose_jump_m_{1.5};
  double max_speed_mps_{3.0};
  int frozen_stamp_limit_{5};

  bool has_last_valid_{false};
  double last_valid_s_{0.0};
  bool has_last_pose_{false};
  StateVec last_pose_{};
  bool has_last_twist_{false};
  std::array<double, 3> last_twist_{};

  bool has_last_stamp_{false};
  double last_header_stamp_s_{0.0};
  int frozen_stamp_streak_{0};
  bool has_valid_stamp_age_{false};
  bool has_aligned_stamp_{false};
  double last_aligned_stamp_s_{0.0};
  double last_stamp_age_s_{0.0};
  double last_odom_dt_s_{0.0};

  bool has_candidate_{false};
  StateVec candidate_pose_{};
  double candidate_time_s_{0.0};
  int candidate_streak_{0};

  bool relocalized_{false};
  bool seen_once_{false};
  bool timed_out_{true};
  bool degraded_{false};
  int consecutive_bad_{0};
  int recovery_streak_{0};
  std::uint64_t timeout_events_{0};
  std::uint64_t teleport_events_{0};
  std::uint64_t frozen_stamp_events_{0};
  std::uint64_t stamp_skew_events_{0};
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_FIELD_GUARDS_HPP_
