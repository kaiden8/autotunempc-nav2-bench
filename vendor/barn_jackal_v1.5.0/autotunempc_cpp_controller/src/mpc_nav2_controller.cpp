// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include "autotunempc_nav2/mpc_nav2_controller.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <mutex>
#include <utility>
#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#endif

#include "autotunempc_core/field_guards.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace autotunempc {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

template <typename T>
T declare_or_get(
    const rclcpp_lifecycle::LifecycleNode::SharedPtr& node,
    const std::string& name,
    const T& default_val) {
  if (!node->has_parameter(name)) {
    node->declare_parameter<T>(name, default_val);
  }
  return node->get_parameter(name).get_value<T>();
}

struct ObsCandidate {
  double x{0.0};
  double y{0.0};
  double clearance{0.0};
  double score{0.0};
  double prev_nx{0.0};
  double prev_ny{0.0};
  bool persistent{false};
};

int find_corridor_anchor(
    const std::array<MpcNav2Controller::CorridorAnchor, MpcNav2Controller::kNumSectors>& hist,
    std::size_t count,
    double x,
    double y,
    double match_m) noexcept {
  const double match_sq = match_m * match_m;
  int best = -1;
  double best_d2 = match_sq;
  const std::size_t n = std::min(count, hist.size());
  for (std::size_t i = 0; i < n; ++i) {
    if (!hist[i].active) {
      continue;
    }
    const double dx = hist[i].x - x;
    const double dy = hist[i].y - y;
    const double d2 = dx * dx + dy * dy;
    if (d2 <= best_d2) {
      best_d2 = d2;
      best = static_cast<int>(i);
    }
  }
  return best;
}

bool cstr_has_suffix(const char* str, const char* suffix) noexcept {
  if (str == nullptr || suffix == nullptr) {
    return false;
  }
  const std::size_t n = std::strlen(str);
  const std::size_t m = std::strlen(suffix);
  return (n >= m) && (std::strcmp(str + (n - m), suffix) == 0);
}

bool is_non_inertial_body_frame(const char* frame_cstr, const char* base_cstr) noexcept {
  if (frame_cstr == nullptr || frame_cstr[0] == '\0') {
    return false;
  }
  if (base_cstr != nullptr && base_cstr[0] != '\0' && std::strcmp(frame_cstr, base_cstr) == 0) {
    return true;
  }
  if (std::strcmp(frame_cstr, "base_link") == 0 || std::strcmp(frame_cstr, "base_footprint") == 0) {
    return true;
  }
  if (cstr_has_suffix(frame_cstr, "/base_link") || cstr_has_suffix(frame_cstr, "/base_footprint")) {
    return true;
  }
  return false;
}

float read_f32_unaligned(const std::uint8_t* ptr, bool is_bigendian) noexcept {
  std::uint32_t raw = 0U;
  std::memcpy(&raw, ptr, sizeof(raw));
  if (is_bigendian) {
    raw = ((raw & 0x000000FFu) << 24U) |
          ((raw & 0x0000FF00u) << 8U) |
          ((raw & 0x00FF0000u) >> 8U) |
          ((raw & 0xFF000000u) >> 24U);
  }
  float val = 0.0f;
  std::memcpy(&val, &raw, sizeof(val));
  return val;
}

bool is_point_masked_by_dynamic_obs(
    double hit_x,
    double hit_y,
    const CbfObstacle* dyn_obs,
    std::size_t n_dyn,
    double mask_pad_m) noexcept {
  if (dyn_obs == nullptr || n_dyn == 0U) {
    return false;
  }
  const double pad = (std::isfinite(mask_pad_m) && mask_pad_m >= 0.0) ? mask_pad_m : 0.0;
  for (std::size_t j = 0; j < n_dyn; ++j) {
    const auto& o = dyn_obs[j];
    if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) ||
        !std::isfinite(o.radius) || o.radius <= 0.0) {
      continue;
    }
    const double mask_r = o.radius + pad;
    const double mask_r_sq = mask_r * mask_r;
    const double px = hit_x - o.cx;
    const double py = hit_y - o.cy;
    if (px * px + py * py <= mask_r_sq) {
      return true;
    }
    const double ovx = std::isfinite(o.vx) ? o.vx : 0.0;
    const double ovy = std::isfinite(o.vy) ? o.vy : 0.0;
    const double seg_x = -MpcNav2Controller::kDynamicObstacleWakeS * ovx;
    const double seg_y = -MpcNav2Controller::kDynamicObstacleWakeS * ovy;
    const double seg_len_sq = seg_x * seg_x + seg_y * seg_y;
    if (seg_len_sq > 1.0e-12) {
      const double s = std::clamp((px * seg_x + py * seg_y) / seg_len_sq, 0.0, 1.0);
      const double dx = px - s * seg_x;
      const double dy = py - s * seg_y;
      if (dx * dx + dy * dy <= mask_r_sq) {
        return true;
      }
    }
  }
  return false;
}

}  // namespace

void MpcNav2Controller::reset_progress_tracker() noexcept {
  has_progress_baseline_ = false;
  reanchor_rem_s_ = false;
  best_rem_s_ = std::numeric_limits<double>::infinity();
  best_yaw_err_ = std::numeric_limits<double>::infinity();
  last_progress_time_s_ = 0.0;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
}

void MpcNav2Controller::reset_jitter_stats() noexcept {
  jitter_head_ = 0;
  jitter_count_ = 0;
  jitter_dirty_ = false;
  has_jitter_prev_steady_ = false;
  jitter_dt_sum_ms_ = 0.0;
  jitter_summary_ = JitterSummary{};
  jitter_summary_.target_dt_ms = 1000.0 / std::max(control_rate_hz_, 1.0);
}

MpcNav2Controller::JitterSample MpcNav2Controller::jitter_ring_sample(std::size_t chrono_idx) const noexcept {
  if (jitter_ring_.empty() || chrono_idx >= jitter_count_) {
    return JitterSample{};
  }
  const std::size_t cap = jitter_ring_.size();
  const std::size_t oldest = (jitter_count_ < cap) ? 0U : jitter_head_;
  return jitter_ring_[(oldest + chrono_idx) % cap];
}

void MpcNav2Controller::record_jitter_sample(
    std::chrono::steady_clock::time_point tick_start,
    bool has_dt,
    double dt_ms,
    double solve_ms,
    double total_tick_ms,
    std::int32_t solver_status,
    bool fallback_used) noexcept {
  const std::uint64_t tick_seq = jitter_summary_.ticks;
  const std::int64_t t_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(tick_start.time_since_epoch()).count();
  const double safe_dt_ms = (has_dt && std::isfinite(dt_ms) && dt_ms > 0.0) ? dt_ms : 0.0;
  const double safe_solve_ms = (std::isfinite(solve_ms) && solve_ms >= 0.0) ? solve_ms : 0.0;
  const double safe_total_ms = (std::isfinite(total_tick_ms) && total_tick_ms >= 0.0) ? total_tick_ms : 0.0;

  if (!jitter_ring_.empty()) {
    jitter_ring_[jitter_head_] = JitterSample{
        tick_seq,
        t_ns,
        safe_dt_ms,
        safe_solve_ms,
        safe_total_ms,
        solver_status,
        static_cast<std::uint8_t>(fallback_used ? 1U : 0U),
    };
    jitter_head_ = (jitter_head_ + 1U) % jitter_ring_.size();
    if (jitter_count_ < jitter_ring_.size()) {
      ++jitter_count_;
    } else {
      ++jitter_summary_.ring_overwrites;
    }
  }

  ++jitter_summary_.ticks;
  jitter_dirty_ = true;
  jitter_summary_.last_solve_ms = safe_solve_ms;
  if (safe_solve_ms > jitter_summary_.max_solve_ms) {
    jitter_summary_.max_solve_ms = safe_solve_ms;
  }
  jitter_summary_.last_total_tick_ms = safe_total_ms;
  if (safe_total_ms > jitter_summary_.max_total_tick_ms) {
    jitter_summary_.max_total_tick_ms = safe_total_ms;
  }
  if (fallback_used) {
    ++jitter_summary_.fallback_ticks;
  }

  // Exclude tick-0 (no prior monotonic steady_clock timestamp) from dt stats and deadline_miss_count.
  if (has_dt && safe_dt_ms > 0.0) {
    jitter_summary_.last_dt_ms = safe_dt_ms;
    if (jitter_summary_.dt_samples == 0U) {
      jitter_summary_.min_dt_ms = safe_dt_ms;
      jitter_summary_.max_dt_ms = safe_dt_ms;
    } else {
      if (safe_dt_ms < jitter_summary_.min_dt_ms) {
        jitter_summary_.min_dt_ms = safe_dt_ms;
      }
      if (safe_dt_ms > jitter_summary_.max_dt_ms) {
        jitter_summary_.max_dt_ms = safe_dt_ms;
      }
    }
    ++jitter_summary_.dt_samples;
    jitter_dt_sum_ms_ += safe_dt_ms;
    jitter_summary_.mean_dt_ms = jitter_dt_sum_ms_ / static_cast<double>(jitter_summary_.dt_samples);
    const double abs_j = std::abs(safe_dt_ms - jitter_summary_.target_dt_ms);
    jitter_summary_.last_abs_jitter_ms = abs_j;
    if (abs_j > jitter_summary_.max_abs_jitter_ms) {
      jitter_summary_.max_abs_jitter_ms = abs_j;
    }
    if (safe_total_ms > jitter_summary_.target_dt_ms) {
      ++jitter_summary_.deadline_miss_count;
    }
  } else {
    jitter_summary_.last_dt_ms = 0.0;
    jitter_summary_.last_abs_jitter_ms = 0.0;
  }
}

bool MpcNav2Controller::flush_jitter_log_csv(const std::string& path_override) {
  const std::string& out_path = path_override.empty() ? jitter_log_csv_path_ : path_override;
  if (out_path.empty() || jitter_count_ == 0U || jitter_ring_.empty()) {
    return false;
  }
  std::FILE* fp = std::fopen(out_path.c_str(), "w");
  if (fp == nullptr) {
    const int err = errno;
    RCLCPP_WARN(
        logger_,
        "Failed to open jitter_log_csv_path '%s' for writing (errno=%d: %s)",
        out_path.c_str(),
        err,
        std::strerror(err));
    return false;
  }
  bool ok = std::fprintf(
                fp,
                "tick_seq,t_steady_ns,dt_ms,solve_ms,total_tick_ms,solver_status,fallback_used,target_dt_ms\n") > 0;
  for (std::size_t i = 0; ok && i < jitter_count_; ++i) {
    const JitterSample s = jitter_ring_sample(i);
    ok = std::fprintf(
             fp,
             "%llu,%lld,%.6f,%.6f,%.6f,%d,%u,%.6f\n",
             static_cast<unsigned long long>(s.tick_seq),
             static_cast<long long>(s.t_steady_ns),
             s.dt_ms,
             s.solve_ms,
             s.total_tick_ms,
             static_cast<int>(s.solver_status),
             static_cast<unsigned int>(s.fallback_used),
             jitter_summary_.target_dt_ms) > 0;
  }
  if (std::fclose(fp) != 0) {
    ok = false;
  }
  if (!ok) {
    RCLCPP_WARN(logger_, "Error while writing jitter trace CSV to '%s'", out_path.c_str());
    return false;
  }
  jitter_dirty_ = false;
  RCLCPP_INFO(
      logger_,
      "Flushed %zu jitter samples to '%s' (target_dt=%.2f ms, max_|jitter|=%.3f ms, max_solve=%.3f ms, max_tick=%.3f ms)",
      jitter_count_,
      out_path.c_str(),
      jitter_summary_.target_dt_ms,
      jitter_summary_.max_abs_jitter_ms,
      jitter_summary_.max_solve_ms,
      jitter_summary_.max_total_tick_ms);
  return true;
}

void MpcNav2Controller::apply_mlockall() {
  mlockall_active_ = false;
  if (!enable_mlockall_) {
    return;
  }
#if defined(__linux__)
  if (::mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
    mlockall_active_ = true;
    RCLCPP_INFO(logger_, "RT hardening: mlockall(MCL_CURRENT | MCL_FUTURE) succeeded");
  } else {
    const int err = errno;
    RCLCPP_WARN(
        logger_,
        "RT hardening: mlockall(MCL_CURRENT | MCL_FUTURE) failed (errno=%d: %s); "
        "continuing without memory lock (non-fatal in unprivileged Docker / low RLIMIT_MEMLOCK)",
        err,
        std::strerror(err));
  }
#else
  RCLCPP_WARN(logger_, "RT hardening: enable_mlockall=true requested on non-Linux platform; skipping");
#endif
}

void MpcNav2Controller::apply_rt_priority_startup() {
  if (rt_priority_ <= 0) {
    rt_sched_active_ = false;
    rt_priority_applied_ = 0;
    rt_prio_last_err_ = 0;
    return;
  }
#if defined(__linux__)
  const pthread_t self = ::pthread_self();
  if (rt_sched_active_ && has_rt_prio_tid_ && ::pthread_equal(self, rt_prio_tid_) != 0) {
    return;
  }
  const int min_p = ::sched_get_priority_min(SCHED_FIFO);
  const int max_p = ::sched_get_priority_max(SCHED_FIFO);
  if (min_p < 0 || max_p < 0 || min_p > max_p) {
    const int err = errno;
    rt_sched_active_ = false;
    rt_priority_applied_ = 0;
    rt_prio_last_err_ = (err != 0) ? err : EINVAL;
    RCLCPP_WARN(
        logger_,
        "RT hardening: sched_get_priority_{min,max}(SCHED_FIFO) unavailable (errno=%d: %s); continuing with standard scheduler",
        rt_prio_last_err_,
        std::strerror(rt_prio_last_err_));
    return;
  }
  const int clamped = std::clamp(rt_priority_, min_p, max_p);
  if (clamped != rt_priority_) {
    RCLCPP_WARN(
        logger_,
        "RT hardening: rt_priority=%d clamped to SCHED_FIFO range [%d, %d] -> %d",
        rt_priority_,
        min_p,
        max_p,
        clamped);
  }
  struct sched_param sp{};
  sp.sched_priority = clamped;
  const int rc = ::pthread_setschedparam(self, SCHED_FIFO, &sp);
  if (rc == 0) {
    rt_sched_active_ = true;
    rt_priority_applied_ = clamped;
    rt_prio_last_err_ = 0;
    rt_prio_tid_ = self;
    has_rt_prio_tid_ = true;
    RCLCPP_INFO(logger_, "RT hardening: SCHED_FIFO priority=%d enabled on current thread", clamped);
  } else {
    rt_sched_active_ = false;
    rt_priority_applied_ = 0;
    rt_prio_last_err_ = rc;
    RCLCPP_WARN(
        logger_,
        "RT hardening: pthread_setschedparam(SCHED_FIFO, %d) failed (errno=%d: %s); "
        "continuing with standard scheduler (non-fatal without CAP_SYS_NICE / rtprio ulimit)",
        clamped,
        rc,
        std::strerror(rc));
  }
#else
  rt_sched_active_ = false;
  rt_priority_applied_ = 0;
  RCLCPP_WARN(logger_, "RT hardening: rt_priority=%d requested on non-Linux platform; skipping", rt_priority_);
#endif
}

void MpcNav2Controller::maybe_apply_rt_priority_worker_noalloc() noexcept {
  if (rt_worker_attempted_ || rt_priority_ <= 0) {
    return;
  }
  rt_worker_attempted_ = true;
#if defined(__linux__)
  if (rt_prio_last_err_ != 0) {
    return;
  }
  const pthread_t self = ::pthread_self();
  if (has_rt_prio_tid_ && ::pthread_equal(self, rt_prio_tid_) != 0) {
    return;
  }
  const int min_p = ::sched_get_priority_min(SCHED_FIFO);
  const int max_p = ::sched_get_priority_max(SCHED_FIFO);
  if (min_p < 0 || max_p < 0 || min_p > max_p) {
    return;
  }
  const int clamped = std::clamp(rt_priority_, min_p, max_p);
  struct sched_param sp{};
  sp.sched_priority = clamped;
  const int rc = ::pthread_setschedparam(self, SCHED_FIFO, &sp);
  if (rc == 0) {
    rt_sched_active_ = true;
    rt_priority_applied_ = clamped;
    rt_prio_tid_ = self;
    has_rt_prio_tid_ = true;
  } else {
    rt_prio_last_err_ = rc;
  }
#endif
}

void MpcNav2Controller::format_current_health_json_noalloc() const noexcept {
  char json_buf[kHealthJsonCapacity];
  std::size_t n = format_health_json(last_health_snapshot_, json_buf, sizeof(json_buf));
  if (n >= 2U && json_buf[n - 1U] == '}') {
    const double cur_dt =
        (last_health_has_dt_ && std::isfinite(last_health_dt_ms_) && last_health_dt_ms_ > 0.0)
            ? last_health_dt_ms_
            : 0.0;
    const double cur_jitter =
        (last_health_has_dt_ && cur_dt > 0.0) ? std::abs(cur_dt - jitter_summary_.target_dt_ms) : 0.0;
    const double max_jitter = std::max(jitter_summary_.max_abs_jitter_ms, cur_jitter);
    const double safe_total =
        (std::isfinite(last_health_total_ms_) && last_health_total_ms_ >= 0.0) ? last_health_total_ms_ : 0.0;
    const std::size_t prefix_len = n - 1U;
    const std::size_t rem = sizeof(json_buf) - prefix_len;
    const double safe_plan_s = (has_last_plan_s_ && std::isfinite(last_plan_s_)) ? last_plan_s_ : 0.0;
    const double safe_eso_dv = std::isfinite(engine_.body_eso_dv()) ? engine_.body_eso_dv() : 0.0;
    const int extra = std::snprintf(
        json_buf + prefix_len,
        rem,
        ",\"dt_ms\":%.3f,\"jitter_ms\":%.3f,\"max_jitter_ms\":%.3f,\"total_tick_ms\":%.3f,"
        "\"solver_status\":%d,\"fallback_used\":%s,\"plan_s\":%.3f,\"eso_dv\":%.4f,\"rt_prio\":%d,\"mlockall\":%s,"
        "\"dyn_obs_rx\":%llu,\"dyn_obs_active\":%zu,\"dyn_obs_stale\":%s,\"cbf_intervened\":%s}",
        cur_dt,
        cur_jitter,
        max_jitter,
        safe_total,
        last_health_snapshot_.solver_status,
        last_health_snapshot_.fallback_used ? "true" : "false",
        safe_plan_s,
        safe_eso_dv,
        rt_sched_active_ ? rt_priority_applied_ : 0,
        mlockall_active_ ? "true" : "false",
        static_cast<unsigned long long>(last_health_dyn_obs_rx_),
        last_health_dyn_obs_active_,
        last_health_dyn_obs_stale_ ? "true" : "false",
        last_health_snapshot_.cbf_intervened ? "true" : "false");
    if (extra > 0) {
      const std::size_t extra_u = static_cast<std::size_t>(extra);
      if (extra_u < rem) {
        n = prefix_len + extra_u;
      } else {
        json_buf[sizeof(json_buf) - 2U] = '}';
        json_buf[sizeof(json_buf) - 1U] = '\0';
        n = sizeof(json_buf) - 1U;
      }
    }
  }
  const std::size_t cap = health_msg_.data.capacity();
  if (n > cap) {
    n = cap;
  }
  health_msg_.data.assign(json_buf, n);
  health_json_dirty_ = false;
}

const std::string& MpcNav2Controller::last_health_json() const noexcept {
  if (health_json_dirty_) {
    format_current_health_json_noalloc();
  }
  return health_msg_.data;
}

void MpcNav2Controller::publish_health_noalloc(
    const HealthSnapshot& health,
    bool has_dt,
    double dt_ms,
    double total_tick_ms) noexcept {
  last_health_snapshot_ = health;
  last_health_has_dt_ = has_dt;
  last_health_dt_ms_ = dt_ms;
  last_health_total_ms_ = total_tick_ms;
  last_health_dyn_obs_rx_ = last_dyn_obs_rx_;
  last_health_dyn_obs_active_ = last_dyn_obs_active_;
  last_health_dyn_obs_stale_ = dyn_obs_stale_;
  health_json_dirty_ = true;

  if (!health_pub_ || !health_pub_->is_activated()) {
    return;
  }

  ++ticks_since_health_pub_;
  const char* cur_reason = (health.reason != nullptr && health.reason[0] != '\0') ? health.reason : "";
  const bool reason_changed =
      (std::strncmp(cur_reason, last_published_health_reason_.data(), last_published_health_reason_.size() - 1U) != 0);
  const bool degraded_or_transition =
      !has_published_health_ ||
      (health.state != last_published_health_state_) ||
      reason_changed ||
      (health.state != HealthState::OK) ||
      health.fallback_used ||
      (health.solver_status != 0);

  bool periodic_due = false;
  if (health_publish_hz_ > 0.0) {
    const double ratio = std::max(control_rate_hz_, 1.0) / health_publish_hz_;
    const std::size_t stride =
        (ratio <= 1.0) ? 1U : static_cast<std::size_t>(std::llround(ratio));
    periodic_due = (ticks_since_health_pub_ >= std::max<std::size_t>(1U, stride));
  }
  if (!degraded_or_transition && !periodic_due) {
    return;
  }

  format_current_health_json_noalloc();
  health_pub_->publish(health_msg_);
  has_published_health_ = true;
  last_published_health_state_ = health.state;
  const std::size_t rlen = std::min(std::strlen(cur_reason), last_published_health_reason_.size() - 1U);
  std::memcpy(last_published_health_reason_.data(), cur_reason, rlen);
  last_published_health_reason_[rlen] = '\0';
  ticks_since_health_pub_ = 0;
  ++health_publish_count_;

#if AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS
  if (diag_pub_ && diag_pub_->is_activated() && !diag_msg_.status.empty()) {
    diag_msg_.header.stamp = clock_ ? clock_->now() : rclcpp::Time(0, 0, RCL_ROS_TIME);
    auto& st = diag_msg_.status[0];
    st.level = (health.state == HealthState::OK || health.state == HealthState::SHIFTED_FALLBACK)
                   ? diagnostic_msgs::msg::DiagnosticStatus::OK
                   : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    const char* msg_cstr = (cur_reason[0] != '\0') ? cur_reason : health_state_name(health.state);
    const std::size_t mlen = std::min(std::strlen(msg_cstr), st.message.capacity());
    st.message.assign(msg_cstr, mlen);
    diag_pub_->publish(diag_msg_);
  }
#endif
}

void MpcNav2Controller::reset_sgf_history(const InputVec& seed) noexcept {
  u_hist_m2_ = seed;
  u_hist_m1_ = seed;
  sgf_nominal_ticks_ = 0;
}

void MpcNav2Controller::reset_cmd_slew_state() noexcept {
  const InputVec stop_u = safe_stop_command();
  prev_cmd_ = stop_u;
  prev_vel_cmd_ = {0.0, 0.0};
  prev_omni_vel_cmd_ = {0.0, 0.0, 0.0};
  reset_sgf_history(stop_u);
  has_prev_tick_time_ = false;
  prev_tick_time_s_ = 0.0;
  has_prev_tick_steady_ = false;
}

InputVec MpcNav2Controller::apply_horizon_sgf_5pt(
    const InputVec& u_m2,
    const InputVec& u_m1,
    const InputVec& u_0,
    const InputVec& u_p1,
    const InputVec& u_p2) noexcept {
  InputVec out{};
  for (std::size_t i = 0; i < kNu; ++i) {
    out[i] = (-3.0 * u_m2[i] + 12.0 * u_m1[i] + 17.0 * u_0[i] + 12.0 * u_p1[i] - 3.0 * u_p2[i]) / 35.0;
  }
  return out;
}

InputVec MpcNav2Controller::interp_predicted_control(
    const ControllerEngine& engine,
    double t_offset_s) noexcept {
  constexpr int kMaxStage = static_cast<int>(ControllerEngine::kPlanControlStages) - 1;
  if (kMaxStage <= 0 || !(kDt > 1.0e-9) || !(t_offset_s > 0.0)) {
    return engine.predicted_control(0);
  }
  const double f = std::clamp(t_offset_s / kDt, 0.0, static_cast<double>(kMaxStage));
  const int k0 = std::clamp(static_cast<int>(std::floor(f)), 0, kMaxStage);
  const int k1 = std::min(k0 + 1, kMaxStage);
  const double alpha = f - static_cast<double>(k0);
  const InputVec u0 = engine.predicted_control(k0);
  const InputVec u1 = engine.predicted_control(k1);
  InputVec out{};
  for (std::size_t i = 0; i < kNu; ++i) {
    out[i] = (1.0 - alpha) * u0[i] + alpha * u1[i];
  }
  return out;
}

double MpcNav2Controller::compute_tick_dt(
    double now_s,
    std::chrono::steady_clock::time_point steady_now) noexcept {
  const double nominal_dt = 1.0 / std::max(control_rate_hz_, 1.0);
  double dt_tick = nominal_dt;
  const bool sim_clock_active = (clock_ != nullptr) && clock_->ros_time_is_active();
  if (sim_clock_active) {
    if (has_prev_tick_time_ && std::isfinite(now_s) && now_s > prev_tick_time_s_) {
      dt_tick = now_s - prev_tick_time_s_;
    }
  } else if (has_prev_tick_steady_) {
    const double mono_dt = std::chrono::duration<double>(steady_now - prev_tick_steady_).count();
    if (std::isfinite(mono_dt) && mono_dt > 0.0) {
      dt_tick = mono_dt;
    }
  }
  if (std::isfinite(now_s) && now_s > 0.0) {
    prev_tick_time_s_ = now_s;
    has_prev_tick_time_ = true;
  }
  prev_tick_steady_ = steady_now;
  has_prev_tick_steady_ = true;
  return std::clamp(dt_tick, 0.005, 0.25);
}

void MpcNav2Controller::smooth_plan_interior() noexcept {
  if constexpr (kNx < 2) {
    return;
  } else {
    if (plan_size_ < 3 || path_smooth_passes_ <= 0) {
      return;
    }
    for (std::size_t i = 0; i < plan_size_; ++i) {
      smooth_x_raw_[i] = plan_buf_[i][0];
      smooth_y_raw_[i] = plan_buf_[i][1];
    }
    for (int pass = 0; pass < path_smooth_passes_; ++pass) {
      smooth_x_tmp_[0] = plan_buf_[0][0];
      smooth_y_tmp_[0] = plan_buf_[0][1];
      smooth_x_tmp_[plan_size_ - 1] = plan_buf_[plan_size_ - 1][0];
      smooth_y_tmp_[plan_size_ - 1] = plan_buf_[plan_size_ - 1][1];
      for (std::size_t i = 1; i + 1 < plan_size_; ++i) {
        double sx = 0.25 * plan_buf_[i - 1][0] + 0.50 * plan_buf_[i][0] + 0.25 * plan_buf_[i + 1][0];
        double sy = 0.25 * plan_buf_[i - 1][1] + 0.50 * plan_buf_[i][1] + 0.25 * plan_buf_[i + 1][1];
        const double dx = sx - smooth_x_raw_[i];
        const double dy = sy - smooth_y_raw_[i];
        const double dev = std::hypot(dx, dy);
        if (dev > kMaxPlanSmoothDevM) {
          const double scale = kMaxPlanSmoothDevM / dev;
          sx = smooth_x_raw_[i] + dx * scale;
          sy = smooth_y_raw_[i] + dy * scale;
        }
        smooth_x_tmp_[i] = sx;
        smooth_y_tmp_[i] = sy;
      }
      for (std::size_t i = 1; i + 1 < plan_size_; ++i) {
        plan_buf_[i][0] = smooth_x_tmp_[i];
        plan_buf_[i][1] = smooth_y_tmp_[i];
      }
    }
  }
}

void MpcNav2Controller::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) {
  node_ = parent;
  plugin_name_ = std::move(name);
  tf_ = std::move(tf);
  costmap_ros_ = std::move(costmap_ros);

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("MpcNav2Controller::configure received expired LifecycleNode");
  }
  logger_ = node->get_logger();
  clock_ = node->get_clock();

  global_frame_ = costmap_ros_ ? costmap_ros_->getGlobalFrameID() : std::string("odom");
  base_frame_ = costmap_ros_ ? costmap_ros_->getBaseFrameID() : std::string("base_link");
  if (base_frame_.empty()) {
    base_frame_ = "base_link";
  }
  copy_frame_id(base_frame_.c_str(), base_frame_buf_, base_frame_len_);
  if (base_frame_len_ == 0U) {
    copy_frame_id("base_link", base_frame_buf_, base_frame_len_);
  }
  cmd_buf_.header.frame_id.reserve(std::max<std::size_t>(kMaxFrameIdLen, base_frame_.size() + 1U));
  cmd_buf_.header.frame_id.assign(base_frame_buf_.data(), base_frame_len_);

  ControllerParams params{};
  params.odom_timeout_s = declare_or_get<double>(node, plugin_name_ + ".odom_timeout_s", kDefaultOdomTimeoutS);
  params.odom_recovery_samples = static_cast<int>(
      declare_or_get<int64_t>(node, plugin_name_ + ".odom_recovery_samples", kDefaultOdomRecoverySamples));
  params.frozen_stamp_limit = static_cast<int>(
      declare_or_get<int64_t>(node, plugin_name_ + ".frozen_stamp_limit", kDefaultFrozenStampLimit));
  params.max_fallback_steps = static_cast<int>(
      declare_or_get<int64_t>(node, plugin_name_ + ".max_fallback_steps", kDefaultMaxFallbackSteps));
  params.solve_overrun_s = declare_or_get<double>(node, plugin_name_ + ".solve_overrun_s", 0.0);
  params.control_rate_hz = declare_or_get<double>(node, plugin_name_ + ".control_rate_hz", 20.0);
  params.actuator_delay_steps = static_cast<int>(
      declare_or_get<int64_t>(node, plugin_name_ + ".actuator_delay_steps", kDefaultActuatorDelaySteps));
  params.enable_observer = declare_or_get<bool>(
      node, plugin_name_ + ".enable_disturbance_observer", kDefaultObserverEnabled);
  params.enable_body_velocity_eso = declare_or_get<bool>(
      node, plugin_name_ + ".enable_body_velocity_eso", kDefaultBodyVelocityEso);
  params.observer_gain = declare_or_get<double>(node, plugin_name_ + ".observer_gain", kDefaultObserverGain);
  const double lpf_alpha_param = declare_or_get<double>(node, plugin_name_ + ".d_hat_lpf_alpha", 0.0);
  const double lpf_cutoff_hz = declare_or_get<double>(node, plugin_name_ + ".d_hat_lpf_cutoff_hz", kDefaultObserverLpfCutoffHz);
  if (lpf_alpha_param > 0.0 && std::isfinite(lpf_alpha_param)) {
    params.observer_lpf_alpha = std::clamp(lpf_alpha_param, 1.0e-4, 1.0);
  } else if (lpf_cutoff_hz > 0.0 && std::isfinite(lpf_cutoff_hz)) {
    const double omega_dt = kTwoPi * lpf_cutoff_hz * std::max(kDt, 1.0e-6);
    params.observer_lpf_alpha = std::clamp(1.0 - std::exp(-omega_dt), 1.0e-4, 1.0);
  } else {
    params.observer_lpf_alpha = 1.0;
  }
  const double d_hat_max_param = declare_or_get<double>(
      node, plugin_name_ + ".d_hat_max", kDefaultHasDhatMax ? kDefaultDhatMax : 0.0);
  if (std::isfinite(d_hat_max_param) && d_hat_max_param > 0.0) {
    params.has_d_hat_max = true;
    params.d_hat_max = d_hat_max_param;
  } else {
    params.has_d_hat_max = false;
    params.d_hat_max = 0.0;
  }
  const auto obs_clip_vec = declare_or_get<std::vector<double>>(
      node, plugin_name_ + ".observer_clip", std::vector<double>(kObserverClip.begin(), kObserverClip.end()));
  if (obs_clip_vec.size() == kNx) {
    for (std::size_t i = 0; i < kNx; ++i) {
      if (std::isfinite(obs_clip_vec[i]) && obs_clip_vec[i] > 0.0) {
        params.observer_clip[i] = obs_clip_vec[i];
      }
    }
  }
  params.transport_delay_s = declare_or_get<double>(node, plugin_name_ + ".transport_delay_s", 0.0);
  params.enable_stamp_latency_comp = declare_or_get<bool>(node, plugin_name_ + ".enable_stamp_latency_comp", false);
  params.enable_cbf_safety_filter = declare_or_get<bool>(
      node, plugin_name_ + ".enable_cbf_safety_filter", kDefaultCbfSafetyFilter);
  params.cbf_gamma = declare_or_get<double>(node, plugin_name_ + ".cbf_gamma", 1.8);
  params.cbf_lookahead_m = declare_or_get<double>(
      node, plugin_name_ + ".cbf_lookahead_m", kDefaultCbfLookaheadM);
  const auto cbf_w_vec = declare_or_get<std::vector<double>>(
      node, plugin_name_ + ".cbf_weights",
      std::vector<double>(kDefaultCbfWeights.begin(), kDefaultCbfWeights.end()));
  if (cbf_w_vec.size() >= 2 && std::isfinite(cbf_w_vec[0]) && cbf_w_vec[0] > 0.0 &&
      std::isfinite(cbf_w_vec[1]) && cbf_w_vec[1] > 0.0) {
    params.cbf_weights = {cbf_w_vec[0], cbf_w_vec[1]};
  }
  params.cbf_slack_weight = declare_or_get<double>(node, plugin_name_ + ".cbf_slack_weight", 1.0e4);
  params.cbf_brake_priority_weight = declare_or_get<double>(node, plugin_name_ + ".cbf_brake_priority_weight", 20.0);
  params.enable_scrub_envelope = declare_or_get<bool>(
      node, plugin_name_ + ".enable_scrub_envelope", kDefaultScrubEnvelope);
  params.max_spot_turn_radps = declare_or_get<double>(
      node, plugin_name_ + ".max_spot_turn_radps", kDefaultMaxSpotTurnRadps);
  params.scrub_speed_gain = declare_or_get<double>(
      node, plugin_name_ + ".scrub_speed_gain", kDefaultScrubSpeedGain);
  params.deadband_noise_floor = declare_or_get<double>(
      node, plugin_name_ + ".deadband_noise_floor", 0.015);
  params.enable_conformal_tube = declare_or_get<bool>(node, plugin_name_ + ".enable_conformal_tube", false);
  params.aci_alpha = declare_or_get<double>(node, plugin_name_ + ".aci_alpha", 0.10);
  params.aci_gamma = declare_or_get<double>(node, plugin_name_ + ".aci_gamma", 0.05);
  params.aci_max_pad_m = declare_or_get<double>(node, plugin_name_ + ".aci_max_pad_m", 0.15);
  params.aci_scale = declare_or_get<double>(node, plugin_name_ + ".aci_scale", 1.0);
  params.obstacle_q_soften = std::clamp(
      declare_or_get<double>(node, plugin_name_ + ".obstacle_q_soften", kDefaultObstacleQSoften), 0.1, 1.0);
  params.curvature_rd_boost = std::clamp(
      declare_or_get<double>(node, plugin_name_ + ".curvature_rd_boost", kDefaultCurvatureRdBoost), 1.0, 5.0);
  params.enable_online_terrain_adaptation =
      declare_or_get<bool>(node, plugin_name_ + ".enable_online_terrain_adaptation", false);
  params.terrain_omega_min = declare_or_get<double>(node, plugin_name_ + ".terrain_omega_min", 0.15);
  params.terrain_bump_thresh_mps2 =
      declare_or_get<double>(node, plugin_name_ + ".terrain_bump_thresh_mps2", 2.5);
  params.terrain_forgetting_factor =
      declare_or_get<double>(node, plugin_name_ + ".terrain_forgetting_factor", 0.985);
  enable_online_terrain_adaptation_ = kIsIcrSkidSteer && params.enable_online_terrain_adaptation;
  terrain_imu_topic_ = declare_or_get<std::string>(node, plugin_name_ + ".terrain_imu_topic", "/imu/data");
  params.set_base_frame(base_frame_buf_.data());
  enable_cbf_safety_filter_ = params.enable_cbf_safety_filter;
  enable_context_obs_soften_ = (params.obstacle_q_soften < 1.0 - 1.0e-9);
  // Disable internal autotunempc_core goal_latch by default so Nav2 GoalChecker owns terminal stopping.
  params.enable_goal_latch = declare_or_get<bool>(node, plugin_name_ + ".enable_internal_goal_latch", false);
  params.goal_pos_tol = declare_or_get<double>(node, plugin_name_ + ".goal_pos_tol", kDefaultGoalPosTol);
  params.goal_yaw_tol = declare_or_get<double>(node, plugin_name_ + ".goal_yaw_tol", kDefaultGoalYawTol);
  params.goal_reengage_factor =
      declare_or_get<double>(node, plugin_name_ + ".goal_reengage_factor", kDefaultGoalReengageFactor);
  params.ignore_goal_yaw = declare_or_get<bool>(node, plugin_name_ + ".ignore_goal_yaw", kDefaultIgnoreGoalYaw);
  fallback_goal_tol_m_ = std::max(0.01, params.goal_pos_tol);

  tf_tolerance_s_ = std::max(0.0, declare_or_get<double>(node, plugin_name_ + ".transform_tolerance", 0.2));
  local_obs_radius_m_ = std::max(0.5, declare_or_get<double>(node, plugin_name_ + ".local_obstacle_radius_m", 3.0));
  obstacle_margin_m_ = std::max(0.05, declare_or_get<double>(node, plugin_name_ + ".obstacle_margin_m", 0.24));
  const double robot_radius_param = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".robot_radius_m", kDefaultRobotRadiusM));
  const double default_footprint =
      (robot_radius_param > 0.0) ? robot_radius_param : std::max(0.08, obstacle_margin_m_ - 0.06);
  footprint_radius_m_ = std::max(
      0.04, declare_or_get<double>(node, plugin_name_ + ".footprint_radius_m", default_footprint));
  const double raw_inscribed =
      declare_or_get<double>(node, plugin_name_ + ".inscribed_radius_m", 0.0);
  if (std::isfinite(raw_inscribed) && raw_inscribed > 0.0) {
    inscribed_radius_m_ = std::clamp(raw_inscribed, 0.04, footprint_radius_m_);
    explicit_inscribed_radius_ = true;
  } else {
    inscribed_radius_m_ = std::max(0.04, std::min(footprint_radius_m_, obstacle_margin_m_));
    explicit_inscribed_radius_ = false;
  }
  const double raw_hull_len =
      declare_or_get<double>(node, plugin_name_ + ".hull_half_len_m", 0.0);
  const double raw_hull_wid =
      declare_or_get<double>(node, plugin_name_ + ".hull_half_wid_m", 0.0);
  hull_half_len_m_ = (std::isfinite(raw_hull_len) && raw_hull_len > 0.0) ? raw_hull_len : 0.0;
  hull_half_wid_m_ = (std::isfinite(raw_hull_wid) && raw_hull_wid > 0.0) ? raw_hull_wid : 0.0;
  enable_dynamic_obstacle_feed_ =
      declare_or_get<bool>(node, plugin_name_ + ".enable_dynamic_obstacle_feed", false);
  dynamic_obstacle_topic_ = declare_or_get<std::string>(
      node, plugin_name_ + ".dynamic_obstacle_topic", "/mpc/dynamic_obstacles");
  const double raw_dyn_timeout = declare_or_get<double>(
      node, plugin_name_ + ".dynamic_obstacle_timeout_s", kDefaultDynamicObstacleTimeoutS);
  dynamic_obstacle_timeout_s_ =
      (std::isfinite(raw_dyn_timeout) && raw_dyn_timeout > 0.0) ? raw_dyn_timeout : kDefaultDynamicObstacleTimeoutS;
  const double raw_dyn_pad = declare_or_get<double>(
      node, plugin_name_ + ".dynamic_obstacle_mask_pad_m", kDefaultDynamicObstacleMaskPadM);
  dynamic_obstacle_mask_pad_m_ =
      (std::isfinite(raw_dyn_pad) && raw_dyn_pad >= 0.0) ? raw_dyn_pad : kDefaultDynamicObstacleMaskPadM;
#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
  dynamic_obstacle_array_topic_ = declare_or_get<std::string>(
      node, plugin_name_ + ".dynamic_obstacle_array_topic", "");
#endif
  safety_margin_m_ = std::max(
      0.02, declare_or_get<double>(node, plugin_name_ + ".safety_margin_m", 0.08));
  enable_corridor_hysteresis_ =
      declare_or_get<bool>(node, plugin_name_ + ".enable_corridor_hysteresis", true);
  corridor_hysteresis_m_ = std::max(
      0.0,
      declare_or_get<double>(
          node, plugin_name_ + ".corridor_hysteresis_m", kDefaultCorridorHysteresisM));
  corridor_immediate_safety_m_ = std::max(
      0.02,
      declare_or_get<double>(
          node, plugin_name_ + ".corridor_immediate_safety_m", kDefaultCorridorImmediateSafetyM));
  corridor_persist_match_m_ = std::max(
      0.05,
      declare_or_get<double>(
          node, plugin_name_ + ".corridor_persist_match_m", kDefaultCorridorPersistMatchM));
  corridor_teleport_reset_m_ = std::max(
      0.25,
      declare_or_get<double>(
          node, plugin_name_ + ".corridor_teleport_reset_m", kDefaultCorridorTeleportResetM));
  const double raw_health_hz =
      declare_or_get<double>(node, plugin_name_ + ".health_publish_hz", kDefaultHealthPublishHz);
  health_publish_hz_ = std::isfinite(raw_health_hz) ? std::max(0.0, raw_health_hz) : kDefaultHealthPublishHz;
  params.robot_radius_m = footprint_radius_m_;
  params.inscribed_radius_m = inscribed_radius_m_;
  params.hull_half_len_m = hull_half_len_m_;
  params.hull_half_wid_m = hull_half_wid_m_;
  // CompositeCbfFilter already adds lookahead_m (ell) into r_eff = o.radius + r_hull + margin + ell.
  // Subtract ell from the default CBF margin so tight corridors (e.g. BARN World 240) are not
  // double-inflated by safety_margin_m + ell while preserving optional explicit overrides.
  const double default_cbf_margin = std::max(0.0, safety_margin_m_ - params.cbf_lookahead_m);
  params.cbf_extra_margin_m = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".cbf_extra_margin_m", default_cbf_margin));

  const double default_decel =
      (kIsAccelInputDiffDrive && kNu >= 1)
          ? std::clamp(std::abs(kUMin[0]), 0.35, 3.0)
          : ((kNu >= 1 && kDt > 1.0e-4) ? std::clamp(std::abs(kDuMin[0]) / kDt, 0.35, 3.0) : 0.8);
  const double default_max_lin_accel =
      (kIsAccelInputDiffDrive && kNu >= 1)
          ? std::max(0.1, std::min(std::abs(kUMax[0]), std::abs(kUMin[0])))
          : ((kNu >= 1 && kDt > 1.0e-4)
                 ? std::max(0.1, std::min(std::abs(kDuMax[0]), std::abs(kDuMin[0])) / kDt)
                 : 0.90);
  const double default_max_ang_accel =
      (kIsAccelInputDiffDrive && kNu >= 2)
          ? std::max(0.1, std::min(std::abs(kUMax[1]), std::abs(kUMin[1])))
          : ((kNu >= 2 && kDt > 1.0e-4)
                 ? std::max(0.1, std::min(std::abs(kDuMax[1]), std::abs(kDuMin[1])) / kDt)
                 : 3.20);
  control_rate_hz_ = std::max(1.0, params.control_rate_hz);
  odom_timeout_s_ = std::max(0.01, params.odom_timeout_s);
  a_lat_max_ = std::max(0.1, declare_or_get<double>(node, plugin_name_ + ".max_lateral_accel", 0.8));
  a_dec_ = std::max(0.1, declare_or_get<double>(node, plugin_name_ + ".decel_limit", default_decel));
  params.enable_braking_margin = declare_or_get<bool>(node, plugin_name_ + ".enable_braking_margin", false);
  params.max_brake_decel_mps2 = std::max(
      0.4, declare_or_get<double>(node, plugin_name_ + ".max_brake_decel_mps2", a_dec_));
  params.braking_delay_s = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".braking_delay_s", 0.08));
  params.enable_rollover_cap = declare_or_get<bool>(node, plugin_name_ + ".enable_rollover_cap", false);
  params.max_lateral_accel_mps2 = std::max(
      0.4, declare_or_get<double>(node, plugin_name_ + ".max_lateral_accel_mps2", a_lat_max_));
  max_lin_accel_ = std::max(0.05, declare_or_get<double>(node, plugin_name_ + ".max_lin_accel", default_max_lin_accel));
  max_ang_accel_ = std::max(0.05, declare_or_get<double>(node, plugin_name_ + ".max_ang_accel", default_max_ang_accel));
  cmd_slew_scale_ = std::clamp(
      declare_or_get<double>(node, plugin_name_ + ".cmd_slew_scale", 1.0), 0.05, 5.0);
  path_smooth_passes_ = static_cast<int>(std::clamp<int64_t>(
      declare_or_get<int64_t>(node, plugin_name_ + ".path_smooth_passes", kDefaultPlanSmoothPasses), 0, 8));
  enable_horizon_sgf_ = declare_or_get<bool>(
      node, plugin_name_ + ".enable_horizon_sgf", !kIsAccelInputDiffDrive);
  rotate_to_goal_xy_tol_ = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".rotate_to_goal_xy_tol", 0.10));
  rotate_to_goal_gain_ = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".rotate_to_goal_gain", 2.2));
  rotate_to_goal_min_w_ = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".rotate_to_goal_min_w", 0.25));
  stall_timeout_s_ = declare_or_get<double>(node, plugin_name_ + ".stall_timeout_s", 4.0);
  stall_min_progress_m_ = std::max(0.005, declare_or_get<double>(node, plugin_name_ + ".stall_min_progress_m", 0.05));

  const std::string twist_mode_str =
      declare_or_get<std::string>(node, plugin_name_ + ".ackermann_twist_mode", "yaw_rate");
  if (twist_mode_str == "steering_angle") {
    ackermann_twist_mode_ = AckermannTwistMode::kSteeringAngle;
  } else {
    ackermann_twist_mode_ = AckermannTwistMode::kYawRate;
  }
  params.ackermann_twist_mode = ackermann_twist_mode_;

  const auto u_min_vec = declare_or_get<std::vector<double>>(
      node, plugin_name_ + ".u_min", std::vector<double>(kUMin.begin(), kUMin.end()));
  const auto u_max_vec = declare_or_get<std::vector<double>>(
      node, plugin_name_ + ".u_max", std::vector<double>(kUMax.begin(), kUMax.end()));
  if (u_min_vec.size() == kNu && u_max_vec.size() == kNu) {
    for (std::size_t i = 0; i < kNu; ++i) {
      params.u_min[i] = u_min_vec[i];
      params.u_max[i] = u_max_vec[i];
    }
  }
  clamp_eval_input_bounds(params.u_min, params.u_max);
  nominal_u_min_ = params.u_min;
  nominal_u_max_ = params.u_max;
  live_u_min_ = nominal_u_min_;
  live_u_max_ = nominal_u_max_;
  nominal_x_min_ = kXMin;
  nominal_x_max_ = kXMax;
  clamp_eval_state_bounds(nominal_x_min_, nominal_x_max_);
  live_x_min_ = nominal_x_min_;
  live_x_max_ = nominal_x_max_;
  last_odom_vel_ = {0.0, 0.0};
  has_last_odom_vel_ = false;

  if (!engine_.configure(params)) {
    throw std::runtime_error("MpcNav2Controller failed to configure autotunempc_core");
  }
  enable_tilt_guard_ = declare_or_get<bool>(node, plugin_name_ + ".enable_tilt_guard", false);
  tilt_imu_topic_ = declare_or_get<std::string>(node, plugin_name_ + ".tilt_imu_topic", "");
  tilt_imu_timeout_s_ = declare_or_get<double>(node, plugin_name_ + ".tilt_imu_timeout_s", 0.5);
  if (!std::isfinite(tilt_imu_timeout_s_) || tilt_imu_timeout_s_ <= 0.0) {
    tilt_imu_timeout_s_ = 0.5;
  }
  if (enable_tilt_guard_ && tilt_imu_topic_.empty()) {
    RCLCPP_ERROR(
        logger_,
        "enable_tilt_guard is true but tilt_imu_topic is empty; refusing configure");
    throw std::runtime_error("enable_tilt_guard requires a non-empty tilt_imu_topic");
  }
  engine_.set_tilt_imu_guard(enable_tilt_guard_, tilt_imu_timeout_s_);
  const double max_tilt_rad = declare_or_get<double>(node, plugin_name_ + ".max_tilt_rad", 0.45);
  const double tilt_sustain_s = declare_or_get<double>(node, plugin_name_ + ".tilt_sustain_s", 0.30);
  const int tilt_min_ticks = static_cast<int>(std::max<int64_t>(
      1, declare_or_get<int64_t>(node, plugin_name_ + ".tilt_min_sustain_ticks", 6)));
  tilt_accel_norm_tol_mps2_ = std::max(
      0.1, declare_or_get<double>(node, plugin_name_ + ".tilt_accel_norm_tol_mps2", 2.5));
  const double tilt_lpf_tau = declare_or_get<double>(node, plugin_name_ + ".tilt_lpf_tau_s", 0.05);
  tilt_accel_lpf_tau_s_ = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".tilt_accel_lpf_tau_s", 0.25));
  tilt_comp_tau_s_ = std::max(
      0.0, declare_or_get<double>(node, plugin_name_ + ".tilt_comp_tau_s", 0.50));
  tilt_auto_clear_on_level_ =
      declare_or_get<bool>(node, plugin_name_ + ".tilt_auto_clear_on_level", false);
  engine_.set_tilt_guard_params(
      max_tilt_rad, tilt_sustain_s, tilt_min_ticks, tilt_accel_norm_tol_mps2_, tilt_lpf_tau);
  engine_.set_tilt_auto_clear_on_level(tilt_auto_clear_on_level_);

  plan_size_ = 0;
  has_last_plan_s_ = false;
  last_plan_s_ = 0.0;
  plan_s_.fill(0.0);
  plan_kappa_.fill(0.0);
  plan_v_.fill(0.0);
  plan_w_.fill(0.0);
  plan_tan_yaw_.fill(0.0);
  goal_pose_msg_ = geometry_msgs::msg::Pose{};
  goal_pose_msg_.orientation.w = 1.0;

  delta_act_est_ = 0.0;
  last_delta_cmd_ = 0.0;
  last_lag_time_s_ = 0.0;
  has_lag_time_s_ = false;
  has_tracked_goal_ = false;
  in_goal_yaw_align_ = false;
  reset_progress_tracker();
  reset_cmd_slew_state();
  engine_.set_applied_control(prev_cmd_);

  has_last_pose_stamp_ = false;
  last_pose_sec_ = 0;
  last_pose_nsec_ = 0;
  safe_A_buf_.fill(0.0);
  safe_b_buf_.fill(1.0e6);
  reset_corridor_history();
  health_msg_.data.clear();
  health_msg_.data.reserve(kHealthJsonCapacity);
  health_json_dirty_ = false;
  has_published_health_ = false;
  last_published_health_state_ = HealthState::ODOM_TIMEOUT;
  last_published_health_reason_.fill('\0');
  ticks_since_health_pub_ = 0;
  health_publish_count_ = 0;
  health_pub_ = node->create_publisher<std_msgs::msg::String>("/mpc/health", 10);
#if AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS
  diag_msg_.status.resize(1);
  diag_msg_.status[0].name = "autotunempc_nav2_tilt_guard";
  diag_msg_.status[0].hardware_id = "mpc_nav2_controller";
  diag_msg_.status[0].message.reserve(96);
  diag_pub_ = node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
#endif
  has_imu_sample_.store(false, std::memory_order_relaxed);
  imu_wz_.store(0.0, std::memory_order_relaxed);
  imu_az_.store(9.81, std::memory_order_relaxed);
  terrain_imu_sub_.reset();
  if (enable_online_terrain_adaptation_ && !terrain_imu_topic_.empty()) {
    terrain_imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
        terrain_imu_topic_,
        rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          on_terrain_imu_sample(msg->angular_velocity.z, msg->linear_acceleration.z);
        });
  }
  has_tilt_imu_sample_.store(false, std::memory_order_relaxed);
  tilt_ax_.store(0.0, std::memory_order_relaxed);
  tilt_ay_.store(0.0, std::memory_order_relaxed);
  tilt_az_.store(9.81, std::memory_order_relaxed);
  tilt_gx_.store(0.0, std::memory_order_relaxed);
  tilt_gy_.store(0.0, std::memory_order_relaxed);
  tilt_imu_cached_frame_.fill('\0');
  tilt_imu_rot_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  tilt_imu_rot_q_ = {0.0, 0.0, 0.0, 1.0};
  tilt_imu_rot_valid_ = false;
  tilt_imu_rot_logged_ = false;
  tilt_filt_init_ = false;
  tilt_has_prev_t_ = false;
  tilt_prev_t_s_ = 0.0;
  tilt_a_lpf_ = {0.0, 0.0, 9.81};
  tilt_filt_roll_ = 0.0;
  tilt_filt_pitch_ = 0.0;
  tilt_g_ref_ = 9.81;
  tilt_g_ref_sum_ = 0.0;
  tilt_g_ref_count_ = 0;
  tilt_g_ref_locked_ = false;
  tilt_pub_seq_.store(0U, std::memory_order_relaxed);
  tilt_pub_roll_.store(0.0, std::memory_order_relaxed);
  tilt_pub_pitch_.store(0.0, std::memory_order_relaxed);
  tilt_pub_stamp_s_.store(0.0, std::memory_order_relaxed);
  tilt_g_ref_pub_.store(9.81, std::memory_order_relaxed);
  has_filtered_tilt_.store(false, std::memory_order_relaxed);
  tilt_imu_sub_.reset();
  tilt_imu_fault_code_.store(0, std::memory_order_relaxed);
  if (enable_tilt_guard_) {
    tilt_imu_sub_ = node->create_subscription<sensor_msgs::msg::Imu>(
        tilt_imu_topic_,
        rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          if (msg) {
            on_tilt_imu_msg(*msg);
          }
        });
  }

  dyn_obs_cloud_sub_.reset();
#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
  dyn_obs_array_sub_.reset();
#endif
  dyn_obs_buf_ = {};
  dyn_obs_seq_.store(0U, std::memory_order_relaxed);
  dyn_obs_writing_.store(false, std::memory_order_relaxed);
  dyn_obs_rx_count_.store(0U, std::memory_order_relaxed);
  dyn_obs_rejected_frame_count_.store(0U, std::memory_order_relaxed);
  dyn_obs_local_ = DynamicObstacleSnapshot{};
  active_dyn_obs_ = {};
  active_dyn_obs_count_ = 0U;
  last_dyn_obs_rx_ = 0U;
  last_dyn_obs_active_ = 0U;
  dyn_obs_stale_ = false;
  last_health_dyn_obs_rx_ = 0U;
  last_health_dyn_obs_active_ = 0U;
  last_health_dyn_obs_stale_ = false;
  if (enable_dynamic_obstacle_feed_) {
    if (!dynamic_obstacle_topic_.empty()) {
      dyn_obs_cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
          dynamic_obstacle_topic_,
          rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            if (msg) {
              on_dynamic_obstacles_cloud(*msg);
            }
          });
    }
#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
    if (!dynamic_obstacle_array_topic_.empty()) {
      dyn_obs_array_sub_ = node->create_subscription<costmap_converter_msgs::msg::ObstacleArrayMsg>(
          dynamic_obstacle_array_topic_,
          rclcpp::SensorDataQoS(),
          [this](const costmap_converter_msgs::msg::ObstacleArrayMsg::SharedPtr msg) {
            if (msg) {
              on_dynamic_obstacles_array(*msg);
            }
          });
    }
#endif
  }

  jitter_log_csv_path_ = declare_or_get<std::string>(node, plugin_name_ + ".jitter_log_csv_path", "");
  jitter_ring_capacity_ = static_cast<std::size_t>(std::clamp<int64_t>(
      declare_or_get<int64_t>(
          node, plugin_name_ + ".jitter_ring_capacity", static_cast<int64_t>(kDefaultJitterRingCapacity)),
      static_cast<int64_t>(kMinJitterRingCapacity),
      static_cast<int64_t>(kMaxJitterRingCapacity)));
  jitter_ring_.assign(jitter_ring_capacity_, JitterSample{});
  reset_jitter_stats();

  enable_mlockall_ = declare_or_get<bool>(node, plugin_name_ + ".enable_mlockall", false);
  const int64_t raw_rt_prio = declare_or_get<int64_t>(node, plugin_name_ + ".rt_priority", 0);
  if (raw_rt_prio < 0) {
    RCLCPP_WARN(
        logger_,
        "RT hardening: negative rt_priority=%lld treated as 0 (disabled)",
        static_cast<long long>(raw_rt_prio));
    rt_priority_ = 0;
  } else {
    rt_priority_ = static_cast<int>(std::min<int64_t>(raw_rt_prio, 999));
  }
  rt_sched_active_ = false;
  rt_priority_applied_ = 0;
  rt_prio_last_err_ = 0;
  rt_worker_attempted_ = false;
#if defined(__linux__)
  has_rt_prio_tid_ = false;
#endif
  apply_mlockall();
  apply_rt_priority_startup();

  RCLCPP_INFO(
      logger_,
      "Configured MpcNav2Controller '%s' (plant=%s, backend=%s, frame=%s, jitter_ring=%zu, mlockall=%s, rt_prio=%d)",
      plugin_name_.c_str(),
      kPlantId,
      engine_.backend_name(),
      global_frame_.c_str(),
      jitter_ring_.size(),
      mlockall_active_ ? "on" : "off",
      rt_sched_active_ ? rt_priority_applied_ : 0);
}

void MpcNav2Controller::cleanup() {
  if (!jitter_log_csv_path_.empty() && jitter_dirty_ && jitter_count_ > 0U) {
    (void)flush_jitter_log_csv();
  }
  reset_jitter_stats();
  jitter_ring_.clear();
  jitter_ring_.shrink_to_fit();
  rt_worker_attempted_ = false;
  plan_size_ = 0;
  has_last_pose_stamp_ = false;
  has_last_odom_vel_ = false;
  last_odom_vel_ = {0.0, 0.0};
  delta_act_est_ = 0.0;
  last_delta_cmd_ = 0.0;
  has_lag_time_s_ = false;
  has_tracked_goal_ = false;
  in_goal_yaw_align_ = false;
  reset_progress_tracker();
  reset_cmd_slew_state();
  terrain_imu_sub_.reset();
  has_imu_sample_.store(false, std::memory_order_relaxed);
  tilt_imu_sub_.reset();
  has_tilt_imu_sample_.store(false, std::memory_order_relaxed);
  tilt_imu_cached_frame_.fill('\0');
  tilt_imu_rot_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  tilt_imu_rot_q_ = {0.0, 0.0, 0.0, 1.0};
  tilt_imu_rot_valid_ = false;
  tilt_imu_rot_logged_ = false;
  tilt_filt_init_ = false;
  tilt_has_prev_t_ = false;
  tilt_prev_t_s_ = 0.0;
  tilt_a_lpf_ = {0.0, 0.0, 9.81};
  tilt_filt_roll_ = 0.0;
  tilt_filt_pitch_ = 0.0;
  tilt_g_ref_ = 9.81;
  tilt_g_ref_sum_ = 0.0;
  tilt_g_ref_count_ = 0;
  tilt_g_ref_locked_ = false;
  tilt_pub_seq_.store(0U, std::memory_order_relaxed);
  tilt_pub_roll_.store(0.0, std::memory_order_relaxed);
  tilt_pub_pitch_.store(0.0, std::memory_order_relaxed);
  tilt_pub_stamp_s_.store(0.0, std::memory_order_relaxed);
  tilt_g_ref_pub_.store(9.81, std::memory_order_relaxed);
  has_filtered_tilt_.store(false, std::memory_order_relaxed);
  dyn_obs_cloud_sub_.reset();
#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
  dyn_obs_array_sub_.reset();
#endif
  dyn_obs_buf_ = {};
  dyn_obs_seq_.store(0U, std::memory_order_relaxed);
  dyn_obs_writing_.store(false, std::memory_order_relaxed);
  dyn_obs_rx_count_.store(0U, std::memory_order_relaxed);
  dyn_obs_rejected_frame_count_.store(0U, std::memory_order_relaxed);
  dyn_obs_local_ = DynamicObstacleSnapshot{};
  active_dyn_obs_ = {};
  active_dyn_obs_count_ = 0U;
  last_dyn_obs_rx_ = 0U;
  last_dyn_obs_active_ = 0U;
  dyn_obs_stale_ = false;
  last_health_dyn_obs_rx_ = 0U;
  last_health_dyn_obs_active_ = 0U;
  last_health_dyn_obs_stale_ = false;
  health_pub_.reset();
  health_json_dirty_ = false;
  has_published_health_ = false;
  last_published_health_reason_.fill('\0');
  ticks_since_health_pub_ = 0;
  health_publish_count_ = 0;
#if AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS
  diag_msg_.status.clear();
  diag_pub_.reset();
#endif
  engine_.cleanup();
}

void MpcNav2Controller::note_tilt_imu_fault(const char* reason) noexcept {
  int code = 1;
  if (reason != nullptr) {
    if (std::strcmp(reason, "tilt_imu_stale") == 0) {
      code = 2;
    } else if (std::strcmp(reason, "tilt_imu_tf") == 0) {
      code = 3;
    } else if (std::strcmp(reason, "tilt_imu_nan_accel") == 0) {
      code = 4;
    } else if (std::strcmp(reason, "tilt_imu_zero_accel") == 0) {
      code = 5;
    } else if (std::strcmp(reason, "tilt_imu_nan_gyro") == 0) {
      code = 6;
    } else if (std::strcmp(reason, "tilt_imu_seqlock") == 0) {
      code = 7;
    }
  }
  tilt_imu_fault_code_.store(code, std::memory_order_relaxed);
  engine_.note_tilt_imu_fault(reason);
}

void MpcNav2Controller::on_tilt_imu_msg(const sensor_msgs::msg::Imu& msg) {
  const char* raw_frame = msg.header.frame_id.c_str();
  if (raw_frame[0] == '/') {
    ++raw_frame;
  }
  const char* base_cstr = base_frame_buf_.data();
  if (base_cstr[0] == '/') {
    ++base_cstr;
  }
  if (raw_frame[0] == '\0') {
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          5000,
          "Tilt IMU message has empty frame_id; skipping sample rather than feeding unrotated IMU data");
    }
    note_tilt_imu_fault("tilt_imu_tf");
    return;
  }

  const bool same_as_base = (std::strcmp(raw_frame, base_cstr) == 0);
  const bool cache_hit = tilt_imu_rot_valid_ && (std::strcmp(raw_frame, tilt_imu_cached_frame_.data()) == 0);
  if (!cache_hit) {
    if (same_as_base) {
      tilt_imu_rot_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      tilt_imu_rot_q_ = {0.0, 0.0, 0.0, 1.0};
    } else {
      if (!tf_) {
        if (clock_) {
          RCLCPP_WARN_THROTTLE(
              logger_,
              *clock_,
              5000,
              "Tilt IMU TF buffer unavailable for '%s' -> '%s'; skipping sample",
              raw_frame,
              base_cstr);
        }
        note_tilt_imu_fault("tilt_imu_tf");
        return;
      }
      try {
        const auto tf_msg = tf_->lookupTransform(base_cstr, raw_frame, tf2::TimePointZero);
        const double qx_raw = tf_msg.transform.rotation.x;
        const double qy_raw = tf_msg.transform.rotation.y;
        const double qz_raw = tf_msg.transform.rotation.z;
        const double qw_raw = tf_msg.transform.rotation.w;
        const double qn = std::sqrt(qx_raw * qx_raw + qy_raw * qy_raw + qz_raw * qz_raw + qw_raw * qw_raw);
        if (!std::isfinite(qn) || qn < 1.0e-9) {
          if (clock_) {
            RCLCPP_WARN_THROTTLE(
                logger_,
                *clock_,
                5000,
                "Tilt IMU TF '%s' -> '%s' has invalid quaternion; skipping sample",
                raw_frame,
                base_cstr);
          }
          note_tilt_imu_fault("tilt_imu_tf");
          return;
        }
        const double qx = qx_raw / qn;
        const double qy = qy_raw / qn;
        const double qz = qz_raw / qn;
        const double qw = qw_raw / qn;
        tilt_imu_rot_ = {
            1.0 - 2.0 * (qy * qy + qz * qz),
            2.0 * (qx * qy - qz * qw),
            2.0 * (qx * qz + qy * qw),
            2.0 * (qx * qy + qz * qw),
            1.0 - 2.0 * (qx * qx + qz * qz),
            2.0 * (qy * qz - qx * qw),
            2.0 * (qx * qz - qy * qw),
            2.0 * (qy * qz + qx * qw),
            1.0 - 2.0 * (qx * qx + qy * qy)};
        tilt_imu_rot_q_ = {qx, qy, qz, qw};
      } catch (const tf2::TransformException& ex) {
        if (clock_) {
          RCLCPP_WARN_THROTTLE(
              logger_,
              *clock_,
              5000,
              "Tilt IMU TF lookup '%s' -> '%s' failed (%s); skipping sample",
              raw_frame,
              base_cstr,
              ex.what());
        }
        note_tilt_imu_fault("tilt_imu_tf");
        return;
      }
    }
    const std::size_t flen = std::min(std::strlen(raw_frame), kMaxFrameIdLen - 1U);
    std::memcpy(tilt_imu_cached_frame_.data(), raw_frame, flen);
    tilt_imu_cached_frame_[flen] = '\0';
    tilt_imu_rot_valid_ = true;
    tilt_imu_rot_logged_ = false;
  }

  const double ax_s = msg.linear_acceleration.x;
  const double ay_s = msg.linear_acceleration.y;
  const double az_s = msg.linear_acceleration.z;
  if (!std::isfinite(ax_s) || !std::isfinite(ay_s) || !std::isfinite(az_s)) {
    note_tilt_imu_fault("tilt_imu_nan_accel");
    return;
  }
  const auto& R = tilt_imu_rot_;
  const double ax_b = R[0] * ax_s + R[1] * ay_s + R[2] * az_s;
  const double ay_b = R[3] * ax_s + R[4] * ay_s + R[5] * az_s;
  const double az_b = R[6] * ax_s + R[7] * ay_s + R[8] * az_s;

  double gx_b = 0.0;
  double gy_b = 0.0;
  double gz_b = 0.0;
  const double gx_s = msg.angular_velocity.x;
  const double gy_s = msg.angular_velocity.y;
  const double gz_s = msg.angular_velocity.z;
  const bool gyro_finite = std::isfinite(gx_s) && std::isfinite(gy_s) && std::isfinite(gz_s);
  if (!gyro_finite) {
    note_tilt_imu_fault("tilt_imu_nan_gyro");
    return;
  }
  gx_b = R[0] * gx_s + R[1] * gy_s + R[2] * gz_s;
  gy_b = R[3] * gx_s + R[4] * gy_s + R[5] * gz_s;
  gz_b = R[6] * gx_s + R[7] * gy_s + R[8] * gz_s;

  // Resolve IMU sample timestamp and clamped dt in [0.001, 0.10] s for 100 Hz filtering.
  const bool has_msg_stamp = (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0);
  double t_sample_s = 0.0;
  bool has_t_sample = false;
  if (has_msg_stamp) {
    t_sample_s = static_cast<double>(msg.header.stamp.sec) +
                 1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
    has_t_sample = std::isfinite(t_sample_s);
  } else if (clock_) {
    t_sample_s = clock_->now().seconds();
    has_t_sample = std::isfinite(t_sample_s) && t_sample_s > 0.0;
  }
  double dt_imu = 0.01;
  if (has_t_sample && tilt_has_prev_t_) {
    const double raw_dt = t_sample_s - tilt_prev_t_s_;
    if (std::isfinite(raw_dt) && raw_dt > 1.0e-6) {
      dt_imu = std::clamp(raw_dt, 0.001, 0.10);
    }
  }
  if (has_t_sample) {
    tilt_prev_t_s_ = t_sample_s;
    tilt_has_prev_t_ = true;
  }

  // 1. Stationary gravity reference g_ref auto-calibration over first ~50 still samples (clamped [8.0, 12.5] m/s^2).
  const double a_norm_raw = std::sqrt(ax_b * ax_b + ay_b * ay_b + az_b * az_b);
  if (!std::isfinite(a_norm_raw) || a_norm_raw < 1.0e-3) {
    note_tilt_imu_fault("tilt_imu_zero_accel");
    return;
  }
  const double w_norm = gyro_finite ? std::sqrt(gx_b * gx_b + gy_b * gy_b + gz_b * gz_b)
                                    : std::numeric_limits<double>::infinity();
  if (!tilt_g_ref_locked_ && gyro_finite && std::isfinite(a_norm_raw) && a_norm_raw >= 6.0 && a_norm_raw <= 15.0) {
    if (w_norm < 0.15) {
      tilt_g_ref_sum_ += a_norm_raw;
      ++tilt_g_ref_count_;
      tilt_g_ref_ = std::clamp(
          tilt_g_ref_sum_ / static_cast<double>(tilt_g_ref_count_), 8.0, 12.5);
      if (tilt_g_ref_count_ >= 50) {
        tilt_g_ref_locked_ = true;
      }
    } else if (tilt_g_ref_count_ >= 5) {
      tilt_g_ref_locked_ = true;
    }
  }
  tilt_g_ref_pub_.store(tilt_g_ref_, std::memory_order_relaxed);

  // 2. 100 Hz 3D vector LPF BEFORE atan2 and BEFORE norm gating (linearly cancels symmetric 10 Hz mast whip).
  if (!tilt_filt_init_) {
    tilt_a_lpf_ = {ax_b, ay_b, az_b};
    if (a_norm_raw > 1.0e-3) {
      tilt_filt_roll_ = std::atan2(ay_b, az_b);
      tilt_filt_pitch_ = std::atan2(-ax_b, std::hypot(ay_b, az_b));
    } else {
      tilt_filt_roll_ = 0.0;
      tilt_filt_pitch_ = 0.0;
    }
    tilt_filt_init_ = true;
  } else {
    const double ka =
        (tilt_accel_lpf_tau_s_ > 1.0e-6) ? (dt_imu / (tilt_accel_lpf_tau_s_ + dt_imu)) : 1.0;
    tilt_a_lpf_[0] += ka * (ax_b - tilt_a_lpf_[0]);
    tilt_a_lpf_[1] += ka * (ay_b - tilt_a_lpf_[1]);
    tilt_a_lpf_[2] += ka * (az_b - tilt_a_lpf_[2]);

    // 3. 100 Hz gyro-accel complementary filter gated on ||a_lpf|| around auto-calibrated g_ref_.
    double roll_pred = tilt_filt_roll_ + gx_b * dt_imu;
    double pitch_pred = tilt_filt_pitch_ + gy_b * dt_imu;
    if (!std::isfinite(roll_pred)) roll_pred = 0.0;
    if (!std::isfinite(pitch_pred)) pitch_pred = 0.0;

    const double a_lpf_norm = std::sqrt(
        tilt_a_lpf_[0] * tilt_a_lpf_[0] +
        tilt_a_lpf_[1] * tilt_a_lpf_[1] +
        tilt_a_lpf_[2] * tilt_a_lpf_[2]);
    if (std::isfinite(a_lpf_norm) && a_lpf_norm > 1.0e-3 &&
        std::abs(a_lpf_norm - tilt_g_ref_) <= tilt_accel_norm_tol_mps2_) {
      const double roll_acc = std::atan2(tilt_a_lpf_[1], tilt_a_lpf_[2]);
      const double pitch_acc = std::atan2(-tilt_a_lpf_[0], std::hypot(tilt_a_lpf_[1], tilt_a_lpf_[2]));
      const double kc =
          (tilt_comp_tau_s_ > 1.0e-6) ? (dt_imu / (tilt_comp_tau_s_ + dt_imu)) : 1.0;
      tilt_filt_roll_ = roll_pred + kc * (roll_acc - roll_pred);
      tilt_filt_pitch_ = pitch_pred + kc * (pitch_acc - pitch_pred);
    } else {
      tilt_filt_roll_ = roll_pred;
      tilt_filt_pitch_ = pitch_pred;
    }
  }

  // 4. Lock-free seqlock publication of filtered (roll, pitch) to the 20 Hz control loop.
  const std::uint64_t seq0 = tilt_pub_seq_.load(std::memory_order_relaxed);
  tilt_pub_seq_.store(seq0 + 1U, std::memory_order_release);
  std::atomic_thread_fence(std::memory_order_release);
  tilt_pub_roll_.store(tilt_filt_roll_, std::memory_order_relaxed);
  tilt_pub_pitch_.store(tilt_filt_pitch_, std::memory_order_relaxed);
  tilt_pub_stamp_s_.store(t_sample_s, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  tilt_pub_seq_.store(seq0 + 2U, std::memory_order_release);
  has_filtered_tilt_.store(true, std::memory_order_release);
  tilt_imu_fault_code_.store(0, std::memory_order_relaxed);

  if (!tilt_imu_rot_logged_) {
    tilt_imu_rot_logged_ = true;
    const double init_roll_deg = tilt_filt_roll_ * (180.0 / kPi);
    const double init_pitch_deg = tilt_filt_pitch_ * (180.0 / kPi);
    RCLCPP_INFO(
        logger_,
        "Tilt IMU TF resolved '%s' -> '%s': q=(%.4f, %.4f, %.4f, %.4f), g_ref=%.2f m/s^2, "
        "initial base accel=(%.2f, %.2f, %.2f) m/s^2 -> roll=%.2f deg, pitch=%.2f deg",
        raw_frame,
        base_cstr,
        tilt_imu_rot_q_[0],
        tilt_imu_rot_q_[1],
        tilt_imu_rot_q_[2],
        tilt_imu_rot_q_[3],
        tilt_g_ref_,
        ax_b,
        ay_b,
        az_b,
        init_roll_deg,
        init_pitch_deg);
  }
  on_tilt_imu_sample(ax_b, ay_b, az_b, gx_b, gy_b);
}

bool MpcNav2Controller::resolve_dynamic_frame_transform(
    const std::string& raw_frame_id,
    double& tf_dx,
    double& tf_dy,
    double& tf_cos,
    double& tf_sin) {
  tf_dx = 0.0;
  tf_dy = 0.0;
  tf_cos = 1.0;
  tf_sin = 0.0;

  const char* raw_frame = raw_frame_id.c_str();
  if (raw_frame[0] == '/') {
    ++raw_frame;
  }
  const char* base_cstr = base_frame_buf_.data();
  if (base_cstr[0] == '/') {
    ++base_cstr;
  }
  const char* global_cstr = global_frame_.c_str();
  if (global_cstr[0] == '/') {
    ++global_cstr;
  }
  if (raw_frame[0] == '\0') {
    dyn_obs_rejected_frame_count_.fetch_add(1U, std::memory_order_relaxed);
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          5000,
          "Dynamic obstacle message has empty frame_id; ignoring sample");
    }
    return false;
  }
  if (is_non_inertial_body_frame(raw_frame, base_cstr)) {
    dyn_obs_rejected_frame_count_.fetch_add(1U, std::memory_order_relaxed);
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          5000,
          "Rejecting dynamic obstacles in non-inertial robot body frame '%s' "
          "(expected quasi-inertial frame '%s' to avoid phantom omega x r velocity errors)",
          raw_frame,
          global_cstr);
    }
    return false;
  }
  if (std::strcmp(raw_frame, global_cstr) == 0) {
    return true;
  }
  if (!tf_) {
    dyn_obs_rejected_frame_count_.fetch_add(1U, std::memory_order_relaxed);
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          5000,
          "TF buffer unavailable for dynamic obstacle transform '%s' -> '%s'; ignoring sample",
          raw_frame,
          global_cstr);
    }
    return false;
  }
  try {
    const auto tf_msg = tf_->lookupTransform(
        global_cstr,
        raw_frame,
        tf2::TimePointZero,
        tf2::durationFromSec(0.0));
    const double dyaw = yaw_from_quaternion(
        tf_msg.transform.rotation.x,
        tf_msg.transform.rotation.y,
        tf_msg.transform.rotation.z,
        tf_msg.transform.rotation.w);
    if (!std::isfinite(dyaw) ||
        !std::isfinite(tf_msg.transform.translation.x) ||
        !std::isfinite(tf_msg.transform.translation.y)) {
      dyn_obs_rejected_frame_count_.fetch_add(1U, std::memory_order_relaxed);
      if (clock_) {
        RCLCPP_WARN_THROTTLE(
            logger_,
            *clock_,
            5000,
            "Invalid TF transform '%s' -> '%s' for dynamic obstacles; ignoring sample",
            raw_frame,
            global_cstr);
      }
      return false;
    }
    tf_dx = tf_msg.transform.translation.x;
    tf_dy = tf_msg.transform.translation.y;
    tf_cos = std::cos(dyaw);
    tf_sin = std::sin(dyaw);
    return true;
  } catch (const std::exception& ex) {
    dyn_obs_rejected_frame_count_.fetch_add(1U, std::memory_order_relaxed);
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          5000,
          "Non-blocking TF lookup '%s' -> '%s' failed for dynamic obstacles (%s); ignoring sample",
          raw_frame,
          global_cstr,
          ex.what());
    }
    return false;
  }
}

void MpcNav2Controller::publish_dynamic_snapshot_noalloc(
    const DynamicObstacleSnapshot& snap) noexcept {
  bool expected = false;
  if (!dyn_obs_writing_.compare_exchange_strong(
          expected, true, std::memory_order_acquire, std::memory_order_relaxed)) {
    return;
  }
  const std::uint64_t seq0 = dyn_obs_seq_.load(std::memory_order_relaxed);
  const std::uint64_t next_gen = (seq0 >> 1U) + 1U;
  const std::size_t next_slot = static_cast<std::size_t>(next_gen & 1U);
  dyn_obs_seq_.store(seq0 + 1U, std::memory_order_release);
  std::atomic_thread_fence(std::memory_order_release);
  dyn_obs_buf_[next_slot] = snap;
  std::atomic_thread_fence(std::memory_order_release);
  dyn_obs_seq_.store(seq0 + 2U, std::memory_order_release);
  dyn_obs_rx_count_.fetch_add(1U, std::memory_order_relaxed);
  dyn_obs_writing_.store(false, std::memory_order_release);
}

bool MpcNav2Controller::read_dynamic_snapshot_noalloc(
    DynamicObstacleSnapshot& out) const noexcept {
  for (int attempt = 0; attempt < 4; ++attempt) {
    const std::uint64_t s1 = dyn_obs_seq_.load(std::memory_order_acquire);
    if (s1 == 0U) {
      return false;
    }
    if ((s1 & 1U) != 0U) {
      continue;
    }
    const std::size_t slot = static_cast<std::size_t>((s1 >> 1U) & 1U);
    const DynamicObstacleSnapshot snap = dyn_obs_buf_[slot];
    std::atomic_thread_fence(std::memory_order_acquire);
    const std::uint64_t s2 = dyn_obs_seq_.load(std::memory_order_relaxed);
    if (s1 == s2) {
      out = snap;
      return snap.valid;
    }
  }
  return false;
}

void MpcNav2Controller::on_dynamic_obstacles_cloud(
    const sensor_msgs::msg::PointCloud2& msg) {
  double tf_dx = 0.0;
  double tf_dy = 0.0;
  double tf_cos = 1.0;
  double tf_sin = 0.0;
  if (!resolve_dynamic_frame_transform(msg.header.frame_id, tf_dx, tf_dy, tf_cos, tf_sin)) {
    return;
  }

  const bool has_msg_stamp = (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0);
  double stamp_s = 0.0;
  if (has_msg_stamp) {
    stamp_s = static_cast<double>(msg.header.stamp.sec) +
              1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
  } else if (clock_) {
    stamp_s = clock_->now().seconds();
  }
  if (!std::isfinite(stamp_s)) {
    return;
  }

  DynamicObstacleSnapshot snap{};
  snap.stamp_s = stamp_s;
  snap.valid = true;

  if (msg.width == 0U || msg.height == 0U) {
    publish_dynamic_snapshot_noalloc(snap);
    return;
  }

  int off_x = -1;
  int off_y = -1;
  int off_z = -1;
  int off_r = -1;
  int off_vx = -1;
  int off_vy = -1;
  const std::size_t pstep = static_cast<std::size_t>(msg.point_step);
  if (pstep < sizeof(float)) {
    return;
  }
  for (std::size_t i = 0; i < msg.fields.size(); ++i) {
    const auto& f = msg.fields[i];
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32 || f.count < 1U) {
      continue;
    }
    const std::size_t off = static_cast<std::size_t>(f.offset);
    if (off + sizeof(float) > pstep) {
      continue;
    }
    const char* fname = f.name.c_str();
    if (std::strcmp(fname, "x") == 0) {
      off_x = static_cast<int>(off);
    } else if (std::strcmp(fname, "y") == 0) {
      off_y = static_cast<int>(off);
    } else if (std::strcmp(fname, "z") == 0) {
      off_z = static_cast<int>(off);
    } else if (std::strcmp(fname, "radius") == 0) {
      off_r = static_cast<int>(off);
    } else if (std::strcmp(fname, "vx") == 0) {
      off_vx = static_cast<int>(off);
    } else if (std::strcmp(fname, "vy") == 0) {
      off_vy = static_cast<int>(off);
    }
  }
  if (off_x < 0 || off_y < 0 || off_r < 0 || off_vx < 0 || off_vy < 0) {
    if (clock_) {
      RCLCPP_WARN_THROTTLE(
          logger_,
          *clock_,
          5000,
          "Dynamic obstacle PointCloud2 missing required FLOAT32 fields (x, y, radius, vx, vy); ignoring");
    }
    return;
  }

  const std::uint8_t* data_ptr = msg.data.data();
  const std::size_t data_size = msg.data.size();
  const std::size_t width = static_cast<std::size_t>(msg.width);
  const std::size_t height = static_cast<std::size_t>(msg.height);
  const std::size_t row_step =
      (msg.row_step >= width * pstep) ? static_cast<std::size_t>(msg.row_step) : (width * pstep);
  const bool big_end = msg.is_bigendian;

  for (std::size_t row = 0; row < height && snap.count < kMaxDynamicObstacles; ++row) {
    const std::size_t row_base = row * row_step;
    if (row_base >= data_size) {
      break;
    }
    for (std::size_t col = 0; col < width && snap.count < kMaxDynamicObstacles; ++col) {
      const std::size_t base = row_base + col * pstep;
      if (base + pstep > data_size) {
        break;
      }
      const double ox = static_cast<double>(read_f32_unaligned(data_ptr + base + static_cast<std::size_t>(off_x), big_end));
      const double oy = static_cast<double>(read_f32_unaligned(data_ptr + base + static_cast<std::size_t>(off_y), big_end));
      if (off_z >= 0) {
        const double oz = static_cast<double>(read_f32_unaligned(data_ptr + base + static_cast<std::size_t>(off_z), big_end));
        if (!std::isfinite(oz)) {
          continue;
        }
      }
      const double rad = static_cast<double>(read_f32_unaligned(data_ptr + base + static_cast<std::size_t>(off_r), big_end));
      const double vx = static_cast<double>(read_f32_unaligned(data_ptr + base + static_cast<std::size_t>(off_vx), big_end));
      const double vy = static_cast<double>(read_f32_unaligned(data_ptr + base + static_cast<std::size_t>(off_vy), big_end));
      if (!std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(rad) || rad <= 0.0 ||
          !std::isfinite(vx) || !std::isfinite(vy)) {
        continue;
      }
      const double gx = tf_cos * ox - tf_sin * oy + tf_dx;
      const double gy = tf_sin * ox + tf_cos * oy + tf_dy;
      const double gvx = tf_cos * vx - tf_sin * vy;
      const double gvy = tf_sin * vx + tf_cos * vy;
      snap.obstacles[snap.count++] = CbfObstacle{gx, gy, rad, gvx, gvy, true};
    }
  }
  publish_dynamic_snapshot_noalloc(snap);
}

#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
void MpcNav2Controller::on_dynamic_obstacles_array(
    const costmap_converter_msgs::msg::ObstacleArrayMsg& msg) {
  double tf_dx = 0.0;
  double tf_dy = 0.0;
  double tf_cos = 1.0;
  double tf_sin = 0.0;
  if (!resolve_dynamic_frame_transform(msg.header.frame_id, tf_dx, tf_dy, tf_cos, tf_sin)) {
    return;
  }

  const bool has_msg_stamp = (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0);
  double stamp_s = 0.0;
  if (has_msg_stamp) {
    stamp_s = static_cast<double>(msg.header.stamp.sec) +
              1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
  } else if (clock_) {
    stamp_s = clock_->now().seconds();
  }
  if (!std::isfinite(stamp_s)) {
    return;
  }

  DynamicObstacleSnapshot snap{};
  snap.stamp_s = stamp_s;
  snap.valid = true;

  for (std::size_t i = 0; i < msg.obstacles.size() && snap.count < kMaxDynamicObstacles; ++i) {
    const auto& obs = msg.obstacles[i];
    const auto& pts = obs.polygon.points;
    if (pts.empty()) {
      continue;
    }
    double cx = 0.0;
    double cy = 0.0;
    bool all_ok = true;
    for (std::size_t p = 0; p < pts.size(); ++p) {
      if (!std::isfinite(pts[p].x) || !std::isfinite(pts[p].y)) {
        all_ok = false;
        break;
      }
      cx += static_cast<double>(pts[p].x);
      cy += static_cast<double>(pts[p].y);
    }
    if (!all_ok) {
      continue;
    }
    cx /= static_cast<double>(pts.size());
    cy /= static_cast<double>(pts.size());
    double rad = (std::isfinite(obs.radius) && obs.radius > 0.0) ? static_cast<double>(obs.radius) : 0.0;
    for (std::size_t p = 0; p < pts.size(); ++p) {
      const double vr = std::hypot(static_cast<double>(pts[p].x) - cx, static_cast<double>(pts[p].y) - cy);
      if (vr > rad) {
        rad = vr;
      }
    }
    const double vx = static_cast<double>(obs.velocities.twist.linear.x);
    const double vy = static_cast<double>(obs.velocities.twist.linear.y);
    if (!std::isfinite(rad) || rad <= 0.0 || !std::isfinite(vx) || !std::isfinite(vy)) {
      continue;
    }
    const double gx = tf_cos * cx - tf_sin * cy + tf_dx;
    const double gy = tf_sin * cx + tf_cos * cy + tf_dy;
    const double gvx = tf_cos * vx - tf_sin * vy;
    const double gvy = tf_sin * vx + tf_cos * vy;
    snap.obstacles[snap.count++] = CbfObstacle{gx, gy, rad, gvx, gvy, true};
  }
  publish_dynamic_snapshot_noalloc(snap);
}
#endif

void MpcNav2Controller::refresh_active_dynamic_obstacles_noalloc(double eval_time_s) noexcept {
  active_dyn_obs_count_ = 0U;
  dyn_obs_stale_ = false;
  last_dyn_obs_active_ = 0U;
  last_dyn_obs_rx_ = dyn_obs_rx_count_.load(std::memory_order_relaxed);
  if (!enable_dynamic_obstacle_feed_) {
    return;
  }
  if (!read_dynamic_snapshot_noalloc(dyn_obs_local_)) {
    dyn_obs_stale_ = (last_dyn_obs_rx_ > 0U);
    return;
  }
  const double age_s = eval_time_s - dyn_obs_local_.stamp_s;
  if (!std::isfinite(age_s) || age_s < 0.0 || age_s > dynamic_obstacle_timeout_s_) {
    dyn_obs_stale_ = true;
    return;
  }
  for (std::size_t i = 0; i < dyn_obs_local_.count && i < kMaxDynamicObstacles; ++i) {
    CbfObstacle o = dyn_obs_local_.obstacles[i];
    if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) ||
        !std::isfinite(o.radius) || o.radius <= 0.0) {
      continue;
    }
    const double vx = std::isfinite(o.vx) ? o.vx : 0.0;
    const double vy = std::isfinite(o.vy) ? o.vy : 0.0;
    o.cx += vx * age_s;
    o.cy += vy * age_s;
    o.vx = vx;
    o.vy = vy;
    o.active = true;
    active_dyn_obs_[active_dyn_obs_count_++] = o;
  }
  last_dyn_obs_active_ = active_dyn_obs_count_;
  dyn_obs_stale_ = false;
}

void MpcNav2Controller::reset_corridor_history() noexcept {
  corridor_hist_ = {};
  corridor_hist_count_ = 0;
  corridor_stage_normals_ = {};
  corridor_normal_cross_count_ = 0;
  has_corridor_pose_ = false;
  last_corridor_pose_x_ = 0.0;
  last_corridor_pose_y_ = 0.0;
}

MpcNav2Controller::CorridorAnchor MpcNav2Controller::last_corridor_anchor(std::size_t idx) const noexcept {
  if (idx >= corridor_hist_count_ || idx >= corridor_hist_.size()) {
    return CorridorAnchor{};
  }
  return corridor_hist_[idx];
}

void MpcNav2Controller::activate() {
  reset_corridor_history();
  has_published_health_ = false;
  last_published_health_state_ = HealthState::ODOM_TIMEOUT;
  last_published_health_reason_.fill('\0');
  ticks_since_health_pub_ = 0;
  health_publish_count_ = 0;
  has_tracked_goal_ = false;
  in_goal_yaw_align_ = false;
  has_last_odom_vel_ = false;
  last_odom_vel_ = {0.0, 0.0};
  reset_progress_tracker();
  reset_cmd_slew_state();
  reset_jitter_stats();
  rt_worker_attempted_ = false;
  if (rt_priority_ > 0 && rt_prio_last_err_ == 0) {
    apply_rt_priority_startup();
  }
  engine_.set_applied_control(prev_cmd_);
  delta_act_est_ = 0.0;
  last_delta_cmd_ = 0.0;
  has_lag_time_s_ = false;
  if (health_pub_) {
    health_pub_->on_activate();
  }
#if AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS
  if (diag_pub_) {
    diag_pub_->on_activate();
  }
#endif
}

void MpcNav2Controller::deactivate() {
  if (!jitter_log_csv_path_.empty() && jitter_dirty_ && jitter_count_ > 0U) {
    (void)flush_jitter_log_csv();
  }
  reset_corridor_history();
  has_jitter_prev_steady_ = false;
  has_tracked_goal_ = false;
  in_goal_yaw_align_ = false;
  reset_progress_tracker();
  reset_cmd_slew_state();
  engine_.clear_tilt_fault();
  engine_.set_applied_control(prev_cmd_);
  if (health_pub_) {
    health_pub_->on_deactivate();
  }
#if AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS
  if (diag_pub_) {
    diag_pub_->on_deactivate();
  }
#endif
}

void MpcNav2Controller::setPlan(const nav_msgs::msg::Path& path) {
  std::lock_guard<std::mutex> guard(ctrl_mutex_);
  if (path.poses.empty()) {
    plan_size_ = 0;
    has_last_plan_s_ = false;
    last_plan_s_ = 0.0;
    has_tracked_goal_ = false;
    in_goal_yaw_align_ = false;
    reset_progress_tracker();
    reset_sgf_history(prev_cmd_);
    engine_.clear_reference_window();
    engine_.set_plan_ok(false);
    return;
  }

  const std::string& target_frame = global_frame_;
  const std::string& src_frame = !path.header.frame_id.empty()
                                     ? path.header.frame_id
                                     : path.poses.front().header.frame_id;

  bool apply_tf = false;
  double tf_dx = 0.0;
  double tf_dy = 0.0;
  double tf_dyaw = 0.0;
  double tf_cos = 1.0;
  double tf_sin = 0.0;

  if (!src_frame.empty() && !target_frame.empty() && src_frame != target_frame) {
    if (!tf_) {
      RCLCPP_WARN(
          logger_,
          "TF buffer unavailable; rejecting setPlan() in frame '%s' (expected '%s')",
          src_frame.c_str(),
          target_frame.c_str());
      if (plan_size_ == 0U) {
        engine_.set_plan_ok(false);
      }
      return;
    }
    try {
      const auto tf_msg = tf_->lookupTransform(
          target_frame,
          src_frame,
          tf2::TimePointZero,
          tf2::durationFromSec(tf_tolerance_s_));
      tf_dyaw = yaw_from_quaternion(
          tf_msg.transform.rotation.x,
          tf_msg.transform.rotation.y,
          tf_msg.transform.rotation.z,
          tf_msg.transform.rotation.w);
      if (!std::isfinite(tf_dyaw) ||
          !std::isfinite(tf_msg.transform.translation.x) ||
          !std::isfinite(tf_msg.transform.translation.y)) {
        RCLCPP_WARN(logger_, "Invalid TF transform; rejecting setPlan()");
        if (plan_size_ == 0U) {
          engine_.set_plan_ok(false);
        }
        return;
      }
      tf_dx = tf_msg.transform.translation.x;
      tf_dy = tf_msg.transform.translation.y;
      tf_cos = std::cos(tf_dyaw);
      tf_sin = std::sin(tf_dyaw);
      apply_tf = true;
    } catch (const std::exception& ex) {
      RCLCPP_WARN(
          logger_,
          "TF %s -> %s unavailable (%s); keeping previous plan if available",
          src_frame.c_str(),
          target_frame.c_str(),
          ex.what());
      if (plan_size_ == 0U) {
        engine_.set_plan_ok(false);
      }
      return;
    }
  }

  const std::size_t n_in = path.poses.size();
  const std::size_t n_out = std::min(n_in, kMaxPlanPoints);
  // Pre-check that at least one waypoint is finite before overwriting plan_buf_.
  bool has_valid_pose = false;
  for (std::size_t out_i = 0; out_i < n_out; ++out_i) {
    const std::size_t src_i = (n_in <= kMaxPlanPoints)
                                  ? out_i
                                  : ((out_i + 1 == n_out) ? (n_in - 1) : ((out_i * (n_in - 1)) / (n_out - 1)));
    const auto& ps = path.poses[src_i].pose;
    if (std::isfinite(ps.position.x) && std::isfinite(ps.position.y)) {
      has_valid_pose = true;
      break;
    }
  }
  if (!has_valid_pose) {
    if (plan_size_ == 0U) {
      has_tracked_goal_ = false;
      in_goal_yaw_align_ = false;
      reset_progress_tracker();
      reset_sgf_history(prev_cmd_);
      engine_.set_plan_ok(false);
    }
    return;
  }

  const bool had_prev_plan = (plan_size_ > 0U);
  const double prev_start_x = (had_prev_plan && kNx >= 1) ? plan_buf_[0][0] : 0.0;
  const double prev_start_y = (had_prev_plan && kNx >= 2) ? plan_buf_[0][1] : 0.0;
  std::size_t written = 0;
  bool all_intermediate_unoriented = true;
  double final_goal_yaw = 0.0;
  double final_goal_z = 0.0;

  for (std::size_t out_i = 0; out_i < n_out; ++out_i) {
    std::size_t src_i = out_i;
    if (n_in > kMaxPlanPoints) {
      if (out_i + 1 == n_out) {
        src_i = n_in - 1;  // Always preserve the exact final goal pose.
      } else {
        src_i = (out_i * (n_in - 1)) / (n_out - 1);
      }
    }
    const bool is_final = (out_i + 1 == n_out);
    const auto& ps = path.poses[src_i].pose;
    double px = ps.position.x;
    double py = ps.position.y;
    const double q_imag =
        std::abs(ps.orientation.x) + std::abs(ps.orientation.y) + std::abs(ps.orientation.z);
    if (!is_final && q_imag > 1.0e-6) {
      all_intermediate_unoriented = false;
    }
    double yaw = yaw_from_quaternion(ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w);
    if (!std::isfinite(px) || !std::isfinite(py)) {
      continue;
    }
    if (!std::isfinite(yaw)) {
      yaw = 0.0;
    }
    if (apply_tf) {
      const double tx = tf_cos * px - tf_sin * py + tf_dx;
      const double ty = tf_sin * px + tf_cos * py + tf_dy;
      px = tx;
      py = ty;
      yaw = wrap_angle(yaw + tf_dyaw);
    }

    // Skip zero-length duplicate segments (< 1e-4 m) while always preserving the final goal pose/quaternion.
    if (written > 0) {
      const double seg_d = std::hypot(px - plan_buf_[written - 1][0], (kNx >= 2) ? (py - plan_buf_[written - 1][1]) : 0.0);
      if (seg_d < 1.0e-4) {
        if (!is_final) {
          continue;
        }
        // Overwrite last slot with exact final goal coordinates & orientation (keep >= 2 points if possible).
        if (written >= 2) {
          --written;
        }
      }
    }

    StateVec st{};
    st.fill(0.0);
    if constexpr (kNx >= 1) st[0] = px;
    if constexpr (kNx >= 2) st[1] = py;
    if constexpr (kHoverSafe && kNx >= 3) {
      st[2] = ps.position.z;
    } else if constexpr (kNx >= 3) {
      st[2] = yaw;
    }
    plan_buf_[written++] = st;
    if (is_final) {
      final_goal_yaw = yaw;
      final_goal_z = ps.position.z;
    }
  }

  plan_size_ = written;
  if (plan_size_ == 0) {
    has_tracked_goal_ = false;
    in_goal_yaw_align_ = false;
    reset_progress_tracker();
    reset_sgf_history(prev_cmd_);
    engine_.set_plan_ok(false);
    return;
  }

  // Store transformed goal Pose message for zero-alloc GoalChecker::isGoalReached queries.
  const double gx = (kNx >= 1) ? plan_buf_[plan_size_ - 1][0] : 0.0;
  const double gy = (kNx >= 2) ? plan_buf_[plan_size_ - 1][1] : 0.0;
  goal_pose_msg_ = geometry_msgs::msg::Pose{};
  goal_pose_msg_.position.x = gx;
  goal_pose_msg_.position.y = gy;
  goal_pose_msg_.position.z = final_goal_z;
  goal_pose_msg_.orientation.z = std::sin(0.5 * final_goal_yaw);
  goal_pose_msg_.orientation.w = std::cos(0.5 * final_goal_yaw);

  // Preserve stall timer and in_goal_yaw_align_ latch across periodic Nav2 replans toward the same goal;
  // reset only on goal change or first plan.
  const bool same_goal =
      has_tracked_goal_ &&
      (std::hypot(gx - tracked_goal_x_, gy - tracked_goal_y_) <= 0.05) &&
      (std::abs(wrap_angle(final_goal_yaw - tracked_goal_yaw_)) <= 0.10);
  if (!same_goal) {
    reset_progress_tracker();
    reset_sgf_history(prev_cmd_);
    in_goal_yaw_align_ = false;
    has_tracked_goal_ = true;
    tracked_goal_x_ = gx;
    tracked_goal_y_ = gy;
    tracked_goal_yaw_ = final_goal_yaw;
    engine_.clear_tilt_fault();
  } else {
    tracked_goal_x_ = gx;
    tracked_goal_y_ = gy;
    tracked_goal_yaw_ = final_goal_yaw;
    const double new_start_x = (kNx >= 1) ? plan_buf_[0][0] : 0.0;
    const double new_start_y = (kNx >= 2) ? plan_buf_[0][1] : 0.0;
    const bool same_start =
        had_prev_plan && (std::hypot(new_start_x - prev_start_x, new_start_y - prev_start_y) <= 0.15);
    if (!same_start) {
      has_last_plan_s_ = false;
      last_plan_s_ = 0.0;
    }
    if (has_progress_baseline_) {
      reanchor_rem_s_ = true;
    }
  }

  // 0. Zero-alloc bounded interior path smoothing (<= 0.04 m deviation, preserving start/goal & goal yaw).
  smooth_plan_interior();

  // 1. Precompute cumulative arc length s_i and segment tangent headings yaw_i.
  plan_s_[0] = 0.0;
  for (std::size_t i = 1; i < plan_size_; ++i) {
    const double dx = plan_buf_[i][0] - plan_buf_[i - 1][0];
    const double dy = (kNx >= 2) ? (plan_buf_[i][1] - plan_buf_[i - 1][1]) : 0.0;
    plan_s_[i] = plan_s_[i - 1] + std::hypot(dx, dy);
  }

  double fallback_yaw = final_goal_yaw;
  for (std::size_t i = 0; i < plan_size_; ++i) {
    if (i + 1 < plan_size_) {
      const double dx = plan_buf_[i + 1][0] - plan_buf_[i][0];
      const double dy = (kNx >= 2) ? (plan_buf_[i + 1][1] - plan_buf_[i][1]) : 0.0;
      if (std::hypot(dx, dy) >= 1.0e-4) {
        fallback_yaw = std::atan2(dy, dx);
      }
      plan_tan_yaw_[i] = fallback_yaw;
    } else {
      plan_tan_yaw_[i] = (i > 0) ? plan_tan_yaw_[i - 1] : final_goal_yaw;
    }
  }

  // NavFn / SmacPlanner2D emit identity quaternions on intermediate waypoints; populate tangent yaw
  // while always preserving the final goal pose's explicit quaternion orientation.
  if constexpr (!kHoverSafe && kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx && kNx >= 3) {
    constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
    if (plan_size_ >= 2 && all_intermediate_unoriented) {
      for (std::size_t i = 0; i + 1 < plan_size_; ++i) {
        plan_buf_[i][h_idx] = plan_tan_yaw_[i];
      }
      plan_buf_[plan_size_ - 1][h_idx] = final_goal_yaw;
    }
  }

  // 2. Precompute signed geometric curvature kappa_i along the path.
  //    On physical-scale Nav2 paths (total_s >= 0.40 m), use a zero-alloc O(N) two-pointer
  //    3-point Menger circumcircle curvature over symmetric arc chord +-L_chord so 5 cm grid
  //    stair-steps and start-of-plan replan hooks never inject artificial velocity potholes.
  if (plan_size_ < 2) {
    plan_kappa_[0] = 0.0;
  } else {
    const double total_s = plan_s_[plan_size_ - 1];
    bool used_chord_kappa = false;
    if (path_smooth_passes_ > 0 && plan_size_ >= 3 && total_s >= 0.40) {
      const double l_chord = std::min(std::clamp(footprint_radius_m_, 0.20, 0.40), 0.25 * total_s);
      const double min_leg = 0.5 * l_chord;
      std::size_t j0 = 0;
      std::size_t j1 = 0;
      std::size_t first_valid = plan_size_;
      std::size_t last_valid = 0;
      for (std::size_t i = 0; i < plan_size_; ++i) {
        plan_kappa_[i] = 0.0;
        while (j0 + 1 < i && (plan_s_[i] - plan_s_[j0 + 1]) >= l_chord) {
          ++j0;
        }
        if (j1 < i) {
          j1 = i;
        }
        while (j1 + 1 < plan_size_ && (plan_s_[j1] - plan_s_[i]) < l_chord) {
          ++j1;
        }
        if (plan_s_[i] < l_chord || (total_s - plan_s_[i]) < l_chord) {
          continue;
        }
        const double ax = plan_buf_[i][0] - plan_buf_[j0][0];
        const double ay = (kNx >= 2) ? (plan_buf_[i][1] - plan_buf_[j0][1]) : 0.0;
        const double bx = plan_buf_[j1][0] - plan_buf_[i][0];
        const double by = (kNx >= 2) ? (plan_buf_[j1][1] - plan_buf_[i][1]) : 0.0;
        const double cx = plan_buf_[j1][0] - plan_buf_[j0][0];
        const double cy = (kNx >= 2) ? (plan_buf_[j1][1] - plan_buf_[j0][1]) : 0.0;
        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);
        const double lc = std::hypot(cx, cy);
        const double denom = la * lb * lc;
        if (denom > 1.0e-9 && la >= min_leg && lb >= min_leg) {
          const double k_val = (2.0 * (ax * by - ay * bx)) / denom;
          plan_kappa_[i] = std::isfinite(k_val) ? k_val : 0.0;
          if (first_valid == plan_size_) {
            first_valid = i;
          }
          last_valid = i;
        }
      }
      if (first_valid < plan_size_) {
        for (std::size_t i = 0; i < first_valid; ++i) {
          plan_kappa_[i] = plan_kappa_[first_valid];
        }
        for (std::size_t i = last_valid + 1; i < plan_size_; ++i) {
          plan_kappa_[i] = plan_kappa_[last_valid];
        }
        used_chord_kappa = true;
      }
    }
    if (!used_chord_kappa) {
      for (std::size_t i = 0; i < plan_size_; ++i) {
        if (i == 0) {
          const double ds = std::max(plan_s_[1] - plan_s_[0], 1.0e-3);
          const double dyaw = (plan_size_ >= 3) ? wrap_angle(plan_tan_yaw_[1] - plan_tan_yaw_[0]) : 0.0;
          plan_kappa_[0] = dyaw / ds;
        } else if (i + 1 < plan_size_) {
          const double ds = std::max(0.5 * (plan_s_[i + 1] - plan_s_[i - 1]), 1.0e-3);
          const double dyaw = wrap_angle(plan_tan_yaw_[i] - plan_tan_yaw_[i - 1]);
          plan_kappa_[i] = dyaw / ds;
        } else {
          plan_kappa_[i] = plan_kappa_[i - 1];
        }
      }
    }
    // Zero-alloc 3-point curvature smoothing [0.25, 0.5, 0.25] preserving endpoints
    // so residual grid-step or Theta* corner spikes never jerk v_ref.
    if (plan_size_ >= 3 && path_smooth_passes_ > 0) {
      smooth_x_tmp_[0] = plan_kappa_[0];
      smooth_x_tmp_[plan_size_ - 1] = plan_kappa_[plan_size_ - 1];
      for (std::size_t i = 1; i + 1 < plan_size_; ++i) {
        smooth_x_tmp_[i] = 0.25 * plan_kappa_[i - 1] + 0.50 * plan_kappa_[i] + 0.25 * plan_kappa_[i + 1];
      }
      for (std::size_t i = 1; i + 1 < plan_size_; ++i) {
        plan_kappa_[i] = smooth_x_tmp_[i];
      }
    }
  }

  // 3. Curvature-limited speed cap: v_i = min(v_max, sqrt(a_lat_max / (|kappa_i| + 1e-3))).
  const double v_max =
      ((kIsAccelInputDiffDrive || kIsOmniMecanum) && kNx >= 5)
          ? std::max(0.0, nominal_x_max_[3])
          : ((kNu >= 1) ? std::max(0.0, nominal_u_max_[0]) : 0.0);
  for (std::size_t i = 0; i < plan_size_; ++i) {
    const double v_curv = std::sqrt(a_lat_max_ / (std::abs(plan_kappa_[i]) + 1.0e-3));
    plan_v_[i] = std::min(v_max, v_curv);
  }
  // Terminal goal speed is 0.0 m/s.
  plan_v_[plan_size_ - 1] = 0.0;

  // 4. Backward deceleration ramp to zero at the goal (and into sharp corners):
  //    v_i = min(v_i, sqrt(v_{i+1}^2 + 2 * a_dec * ds_i)).
  if (plan_size_ >= 2) {
    for (std::size_t rev = plan_size_ - 1; rev > 0; --rev) {
      const std::size_t i = rev - 1;
      const double ds = std::max(0.0, plan_s_[i + 1] - plan_s_[i]);
      const double v_brake = std::sqrt(plan_v_[i + 1] * plan_v_[i + 1] + 2.0 * a_dec_ * ds);
      plan_v_[i] = std::min(plan_v_[i], v_brake);
    }
  }

  // 5. Precompute feedforward angular rate w_i = clamp(v_i * kappa_i, w_min, w_max).
  double w_min = -2.5;
  double w_max = 2.5;
  if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
    w_min = nominal_x_min_[4];
    w_max = nominal_x_max_[4];
  } else if constexpr (kIsOmniMecanum && kNx >= 6) {
    w_min = nominal_x_min_[5];
    w_max = nominal_x_max_[5];
  } else if constexpr (kNu >= 2) {
    if constexpr (kIsAckermann) {
      const double max_steer = std::max(std::abs(nominal_u_min_[1]), std::abs(nominal_u_max_[1]));
      w_max = (kWheelbase > 1.0e-6) ? (std::max(v_max, 0.5) * std::tan(std::min(max_steer, 1.2)) / kWheelbase) : 2.5;
      w_min = -w_max;
    } else {
      w_min = nominal_u_min_[1];
      w_max = nominal_u_max_[1];
    }
  }
  for (std::size_t i = 0; i < plan_size_; ++i) {
    plan_w_[i] = std::clamp(plan_v_[i] * plan_kappa_[i], w_min, w_max);
  }

  engine_.set_goal(plan_buf_[plan_size_ - 1]);
  engine_.set_plan_ok(true);
}

void MpcNav2Controller::setSpeedLimit(const double& speed_limit, const bool& percentage) {
  std::lock_guard<std::mutex> guard(ctrl_mutex_);
  if constexpr ((kIsAccelInputDiffDrive || kIsOmniMecanum) && kNx >= 5) {
    StateVec x_lo = nominal_x_min_;
    StateVec x_hi = nominal_x_max_;
    if (std::isfinite(speed_limit) && speed_limit > 0.0 && speed_limit < 1.0e5) {
      double cap = percentage ? (nominal_x_max_[3] * (speed_limit / 100.0)) : speed_limit;
      cap = std::clamp(cap, 0.0, nominal_x_max_[3]);
      x_hi[3] = cap;
      if (x_lo[3] < 0.0) {
        x_lo[3] = std::max(nominal_x_min_[3], -cap);
      }
      if (x_lo[3] > x_hi[3]) {
        x_lo[3] = x_hi[3];
      }
      if constexpr (kIsOmniMecanum && kNx >= 6) {
        double cap_y = percentage ? (nominal_x_max_[4] * (speed_limit / 100.0)) : std::min(cap, nominal_x_max_[4]);
        cap_y = std::clamp(cap_y, 0.0, nominal_x_max_[4]);
        x_hi[4] = cap_y;
        if (x_lo[4] < 0.0) {
          x_lo[4] = std::max(nominal_x_min_[4], -cap_y);
        }
        if (x_lo[4] > x_hi[4]) {
          x_lo[4] = x_hi[4];
        }
      }
    }
    clamp_eval_state_bounds(x_lo, x_hi);
    live_x_min_ = x_lo;
    live_x_max_ = x_hi;
    engine_.set_live_state_bounds(live_x_min_, live_x_max_);
    return;
  }

  InputVec lo = nominal_u_min_;
  InputVec hi = nominal_u_max_;

  if (std::isfinite(speed_limit) && speed_limit > 0.0 && speed_limit < 1.0e5) {
    double cap = percentage ? (nominal_u_max_[0] * (speed_limit / 100.0)) : speed_limit;
    cap = std::clamp(cap, 0.0, nominal_u_max_[0]);
    hi[0] = cap;
    if (lo[0] < 0.0) {
      lo[0] = std::max(nominal_u_min_[0], -cap);
    }
    if (lo[0] > hi[0]) {
      lo[0] = hi[0];
    }
  }
  clamp_eval_input_bounds(lo, hi);
  live_u_min_ = lo;
  live_u_max_ = hi;
  engine_.set_live_input_bounds(live_u_min_, live_u_max_);
}

std::size_t MpcNav2Controller::extract_sector_obstacles(
    nav2_costmap_2d::Costmap2D* costmap,
    double rx,
    double ry,
    std::array<SectorObstacle, kNumSectors>& out_sectors) const noexcept {
  return extract_sector_obstacles_masked(costmap, rx, ry, nullptr, 0U, out_sectors);
}

std::size_t MpcNav2Controller::extract_sector_obstacles_masked(
    nav2_costmap_2d::Costmap2D* costmap,
    double rx,
    double ry,
    const CbfObstacle* dyn_obs,
    std::size_t n_dyn,
    std::array<SectorObstacle, kNumSectors>& out_sectors) const noexcept {
  for (auto& slot : out_sectors) {
    slot.active = false;
    slot.dist_sq = std::numeric_limits<double>::infinity();
  }
  if (costmap == nullptr || costmap->getMutex() == nullptr ||
      costmap->getSizeInCellsX() == 0U || costmap->getSizeInCellsY() == 0U) {
    return 0;
  }

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  // One bounded window scan per tick: cache lethal cells around the robot and
  // keep the nearest hit in each angular sector. This replaces the previous
  // per-sector ray march with a growing neighborhood (O(sectors * steps * reach^2)).
  const double resolution = std::max(1.0e-4, costmap->getResolution());
  const double radius = std::max(resolution, local_obs_radius_m_);
  const double r_max_sq = radius * radius;
  const int size_x = static_cast<int>(costmap->getSizeInCellsX());
  const int size_y = static_cast<int>(costmap->getSizeInCellsY());
  const double origin_x = costmap->getOriginX();
  const double origin_y = costmap->getOriginY();
  const int reach = std::max(1, static_cast<int>(std::ceil(radius / resolution)) + 1);
  const int cx0 = static_cast<int>(std::floor((rx - origin_x) / resolution));
  const int cy0 = static_cast<int>(std::floor((ry - origin_y) / resolution));
  const int x_lo = std::max(0, cx0 - reach);
  const int y_lo = std::max(0, cy0 - reach);
  const int x_hi = std::min(size_x - 1, cx0 + reach);
  const int y_hi = std::min(size_y - 1, cy0 + reach);
  const double sector_scale = static_cast<double>(kNumSectors) / kTwoPi;

  for (int cy = y_lo; cy <= y_hi; ++cy) {
    for (int cx = x_lo; cx <= x_hi; ++cx) {
      const unsigned char cost =
          costmap->getCost(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy));
      if (cost < nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::NO_INFORMATION) {
        continue;
      }
      double hit_x = 0.0;
      double hit_y = 0.0;
      costmap->mapToWorld(static_cast<unsigned int>(cx), static_cast<unsigned int>(cy), hit_x, hit_y);
      const double dx = hit_x - rx;
      const double dy = hit_y - ry;
      const double d2 = dx * dx + dy * dy;
      if (d2 > r_max_sq || d2 < 1.0e-8) {
        continue;
      }
      if (n_dyn > 0U &&
          is_point_masked_by_dynamic_obs(hit_x, hit_y, dyn_obs, n_dyn, dynamic_obstacle_mask_pad_m_)) {
        continue;
      }
      double hit_angle = std::atan2(dy, dx);
      if (hit_angle < -kPi) {
        hit_angle += kTwoPi;
      }
      int sector = static_cast<int>(std::floor((hit_angle + kPi) * sector_scale));
      if (sector < 0) {
        sector = 0;
      }
      if (sector >= static_cast<int>(kNumSectors)) {
        sector = static_cast<int>(kNumSectors) - 1;
      }
      auto& slot = out_sectors[static_cast<std::size_t>(sector)];
      if (!slot.active || d2 < slot.dist_sq) {
        slot = SectorObstacle{hit_x, hit_y, d2, true};
      }
    }
  }

  std::size_t count = 0;
  for (const auto& slot : out_sectors) {
    if (slot.active) {
      ++count;
    }
  }
  return count;
}

void MpcNav2Controller::merge_and_push_obstacles_noalloc(
    const StateVec& current,
    double static_disk_r,
    bool has_static_sectors) noexcept {
  if constexpr (kNx < 2) {
    (void)current;
    (void)static_disk_r;
    (void)has_static_sectors;
    return;
  } else {
    const std::size_t n_dyn_raw = enable_dynamic_obstacle_feed_ ? active_dyn_obs_count_ : 0U;
    std::size_t k_dyn = 0U;
    if (n_dyn_raw > 0U) {
      std::array<double, kMaxOcpObstacles> dyn_best_d{};
      dyn_best_d.fill(std::numeric_limits<double>::infinity());
      for (std::size_t i = 0; i < n_dyn_raw; ++i) {
        const auto& o = active_dyn_obs_[i];
        if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) ||
            !std::isfinite(o.radius) || o.radius <= 0.0) {
          continue;
        }
        const double d = std::hypot(o.cx - current[0], o.cy - current[1]) - o.radius;
        std::size_t pos = k_dyn;
        if (k_dyn < kMaxOcpObstacles) {
          ++k_dyn;
        } else if (d >= dyn_best_d[kMaxOcpObstacles - 1U]) {
          continue;
        } else {
          pos = kMaxOcpObstacles - 1U;
        }
        while (pos > 0U && d < dyn_best_d[pos - 1U]) {
          dyn_best_d[pos] = dyn_best_d[pos - 1U];
          cbf_obs_buf_[pos] = cbf_obs_buf_[pos - 1U];
          --pos;
        }
        dyn_best_d[pos] = d;
        cbf_obs_buf_[pos] = o;
      }
    }

    const std::size_t max_static = kMaxCbfObstacles - k_dyn;
    std::size_t n_static = 0U;
    if (has_static_sectors && max_static > 0U) {
      std::array<double, kMaxCbfObstacles> best_d2{};
      best_d2.fill(std::numeric_limits<double>::infinity());
      for (const auto& slot : sectors_buf_) {
        if (!slot.active) {
          continue;
        }
        std::size_t pos = n_static;
        if (n_static < max_static) {
          ++n_static;
        } else if (slot.dist_sq >= best_d2[max_static - 1U]) {
          continue;
        } else {
          pos = max_static - 1U;
        }
        while (pos > 0U && slot.dist_sq < best_d2[pos - 1U]) {
          best_d2[pos] = best_d2[pos - 1U];
          cbf_obs_buf_[k_dyn + pos] = cbf_obs_buf_[k_dyn + pos - 1U];
          --pos;
        }
        best_d2[pos] = slot.dist_sq;
        cbf_obs_buf_[k_dyn + pos] = CbfObstacle{slot.x, slot.y, static_disk_r, 0.0, 0.0, true};
      }
    }

    const std::size_t n_merged = k_dyn + n_static;
    for (std::size_t i = n_merged; i < kMaxCbfObstacles; ++i) {
      cbf_obs_buf_[i] = CbfObstacle{};
    }

    if (enable_dynamic_obstacle_feed_ && k_dyn > 0U) {
      if (enable_cbf_safety_filter_ || enable_context_obs_soften_) {
        engine_.set_cbf_obstacles(cbf_obs_buf_, n_merged, /*sync_ocp=*/false);
      } else {
        engine_.clear_cbf_obstacles();
      }
      engine_.set_ocp_obstacles(cbf_obs_buf_, n_merged);
    } else if (enable_cbf_safety_filter_ || enable_context_obs_soften_) {
      if (n_static > 0U) {
        if constexpr (kSafeCorridors) {
          // Static BARN parity: keep static walls in safe_A/safe_b stage corridors
          // and park inactive OCP slots at (1e4, 1e4, 0) with lh = -1e8.
          engine_.set_cbf_obstacles(cbf_obs_buf_, n_static, /*sync_ocp=*/false);
          engine_.clear_ocp_obstacles();
        } else {
          engine_.set_cbf_obstacles(cbf_obs_buf_, n_static, /*sync_ocp=*/true);
        }
      } else {
        engine_.clear_cbf_obstacles();
      }
    } else {
      engine_.clear_cbf_obstacles();
    }
  }
}

bool MpcNav2Controller::shape_crossing_yield_reference_noalloc(
    const StateVec& current,
    double current_speed,
    HorizonStates& x_win,
    HorizonInputs& u_win,
    bool has_static_sectors) const noexcept {
  if constexpr (kHoverSafe || kIsAckermann || kNx < 3 || kNu < 1) {
    (void)current;
    (void)current_speed;
    (void)x_win;
    (void)u_win;
    (void)has_static_sectors;
    return false;
  } else {
    if (!enable_dynamic_obstacle_feed_ || active_dyn_obs_count_ == 0U || plan_size_ < 2U) {
      return false;
    }
    const double rx0 = current[0];
    const double ry0 = current[1];
    if (!std::isfinite(rx0) || !std::isfinite(ry0)) {
      return false;
    }
    const double total_s = plan_s_[plan_size_ - 1U];
    const double s0 = has_last_plan_s_ ? std::clamp(last_plan_s_, 0.0, total_s) : 0.0;
    const double rem_s_goal = std::max(0.0, total_s - s0);
    if (rem_s_goal < 0.80) {
      return false;
    }

    // Macro lane direction from ~3.0 m ahead on the global plan so transient 1 Hz
    // NavfnPlanner local detours around crossing cylinders do not spin the robot sideways.
    const double s_macro = std::min(total_s, s0 + 3.0);
    std::size_t seg = 0U;
    while (seg + 2U < plan_size_ && plan_s_[seg + 1U] < s_macro) {
      ++seg;
    }
    const double seg_span = std::max(plan_s_[seg + 1U] - plan_s_[seg], 1.0e-9);
    const double alpha = std::clamp((s_macro - plan_s_[seg]) / seg_span, 0.0, 1.0);
    const double mx = (1.0 - alpha) * plan_buf_[seg][0] + alpha * plan_buf_[seg + 1U][0];
    const double my = (1.0 - alpha) * plan_buf_[seg][1] + alpha * plan_buf_[seg + 1U][1];
    const double mdx = mx - rx0;
    const double mdy = my - ry0;
    const double mlen = std::hypot(mdx, mdy);
    if (mlen <= 0.25) {
      return false;
    }
    const double tux = mdx / mlen;
    const double tuy = mdy / mlen;
    const double macro_th = std::atan2(tuy, tux);

    const double v_hi = (kIsAccelInputDiffDrive && kNx >= 5) ? live_x_max_[3] : live_u_max_[0];
    if (!std::isfinite(v_hi) || v_hi <= 0.05) {
      return false;
    }
    const double v_goal_cap = std::sqrt(2.0 * std::max(0.2, a_dec_) * rem_s_goal);
    const double v_lane = std::clamp(std::min(v_hi, v_goal_cap), 0.0, v_hi);
    const double v_cur = std::clamp(std::isfinite(current_speed) ? current_speed : 0.0, 0.0, v_lane);
    const double dv_step = std::max(0.05, max_lin_accel_) * std::max(kDt, 1.0e-3);

    std::array<double, kHorizon + 1U> s_lane{};
    std::array<double, kHorizon + 1U> v_seq{};
    double s_acc = 0.0;
    double v_k = v_cur;
    for (std::size_t k = 0U; k <= kHorizon; ++k) {
      s_lane[k] = std::min(mlen, s_acc);
      v_seq[k] = v_k;
      v_k = std::min(v_lane, v_k + dv_step);
      s_acc += v_k * kDt;
    }

    if (has_static_sectors) {
      const double static_clear_r = footprint_radius_m_ + safety_margin_m_ + 0.02;
      const double static_clear_r_sq = static_clear_r * static_clear_r;
      for (std::size_t k = 1U; k <= kHorizon; k += 2U) {
        const double lx = rx0 + s_lane[k] * tux;
        const double ly = ry0 + s_lane[k] * tuy;
        for (const auto& slot : sectors_buf_) {
          if (!slot.active) {
            continue;
          }
          const double ddx = lx - slot.x;
          const double ddy = ly - slot.y;
          if (ddx * ddx + ddy * ddy < static_clear_r_sq) {
            return false;
          }
        }
      }
    }

    const double safe_r_base = std::max(footprint_radius_m_, 0.254) + 0.14;
    bool crossing_blocks = false;
    double yield_stop_dist = s_lane[kHorizon];
    bool transverse_near_lane = false;
    bool other_dyn_blocks_lane = false;

    for (std::size_t i = 0U; i < active_dyn_obs_count_; ++i) {
      const auto& o = active_dyn_obs_[i];
      if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) ||
          !std::isfinite(o.radius) || o.radius <= 0.0) {
        continue;
      }
      const double ovx = std::isfinite(o.vx) ? o.vx : 0.0;
      const double ovy = std::isfinite(o.vy) ? o.vy : 0.0;
      const double spd_o = std::hypot(ovx, ovy);
      const double v_par = ovx * tux + ovy * tuy;
      const double v_perp = std::abs(tux * ovy - tuy * ovx);
      const bool is_transverse =
          (spd_o >= 0.15) && (v_perp >= 0.20) && (v_perp >= 0.70 * std::abs(v_par));

      const double rel_x0 = o.cx - rx0;
      const double rel_y0 = o.cy - ry0;
      const double along0 = rel_x0 * tux + rel_y0 * tuy;
      const double lat0 = std::abs(tux * rel_y0 - tuy * rel_x0);
      if (is_transverse && along0 > -0.35 && along0 < 2.60 && lat0 < 1.80) {
        transverse_near_lane = true;
      }

      const double clear_r = o.radius + safe_r_base;
      const double crosswalk_entry_m = o.radius + safe_r_base * 0.85;
      for (std::size_t k = 1U; k <= kHorizon; ++k) {
        const double t_k = static_cast<double>(k) * kDt;
        const double ox_k = o.cx + ovx * t_k;
        const double oy_k = o.cy + ovy * t_k;
        const double lx = rx0 + s_lane[k] * tux;
        const double ly = ry0 + s_lane[k] * tuy;
        const double d_k = std::hypot(lx - ox_k, ly - oy_k);
        if (is_transverse) {
          const double along_k = (ox_k - rx0) * tux + (oy_k - ry0) * tuy;
          if (d_k < clear_r) {
            if (along_k >= crosswalk_entry_m) {
              crossing_blocks = true;
              const double stop_s = std::max(0.0, along_k - (o.radius + safe_r_base + 0.18));
              yield_stop_dist = std::min(yield_stop_dist, stop_s);
            } else {
              other_dyn_blocks_lane = true;
            }
            break;
          }
        } else {
          if (d_k < clear_r + 0.10) {
            other_dyn_blocks_lane = true;
            break;
          }
        }
      }
    }

    auto write_straight_window = [&](const std::array<double, kHorizon + 1U>& s_arr,
                                     const std::array<double, kHorizon + 1U>& v_arr) noexcept {
      for (std::size_t k = 0U; k <= kHorizon; ++k) {
        x_win[k][0] = rx0 + s_arr[k] * tux;
        x_win[k][1] = ry0 + s_arr[k] * tuy;
        if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
          const double cur_th = current[static_cast<std::size_t>(kHeadingIndex)];
          x_win[k][static_cast<std::size_t>(kHeadingIndex)] = cur_th + wrap_angle(macro_th - cur_th);
        }
        const double vk = v_arr[k];
        if constexpr ((kIsIcrLagged || kIsAccelInputDiffDrive) && kNx >= 5) {
          x_win[k][3] = vk;
          x_win[k][4] = 0.0;
        }
        if (k < kHorizon) {
          u_win[k].fill(0.0);
          if constexpr (!kIsAccelInputDiffDrive) {
            u_win[k][0] = std::clamp(vk, live_u_min_[0], live_u_max_[0]);
          }
        }
      }
    };

    if (crossing_blocks) {
      const double hold_s = std::clamp(yield_stop_dist, 0.0, s_lane[kHorizon]);
      const double v_hold = (hold_s > 0.05) ? std::min(0.25, std::sqrt(2.0 * 0.8 * hold_s)) : 0.0;
      std::array<double, kHorizon + 1U> s_arr{};
      std::array<double, kHorizon + 1U> v_arr{};
      double acc_s = 0.0;
      for (std::size_t k = 0U; k <= kHorizon; ++k) {
        s_arr[k] = acc_s;
        const double vk = (acc_s < hold_s - 0.02) ? v_hold : 0.0;
        v_arr[k] = vk;
        acc_s = std::min(hold_s, acc_s + vk * kDt);
      }
      write_straight_window(s_arr, v_arr);
      return true;
    }

    if (transverse_near_lane && !other_dyn_blocks_lane) {
      const double win_dx = x_win[kHorizon][0] - rx0;
      const double win_dy = x_win[kHorizon][1] - ry0;
      const double win_len = std::hypot(win_dx, win_dy);
      if (win_len > 0.10) {
        const double win_th = std::atan2(win_dy, win_dx);
        if (std::abs(wrap_angle(win_th - macro_th)) > 0.12) {
          write_straight_window(s_lane, v_seq);
          return true;
        }
      }
    }

    // Predictive head-on oncoming lateral pass shaping: when a confirmed dynamic
    // obstacle approaches longitudinally along the macro lane beyond or near the
    // finite MPC horizon (up to 3.8 m ahead), select the wall-free passing side
    // early so a low-speed robot clears smoothly instead of executing a late panic
    // turn or reverse against an un-predicted 1 Hz Navfn straight reference.
    if (!transverse_near_lane) {
      // Look past any 1 Hz NavfnPlanner local detour bulge around the oncoming obstacle
      // (up to 5.5 m down the global plan) whenever that chord stays clear of static walls.
      double ho_tux = tux;
      double ho_tuy = tuy;
      double ho_macro_th = macro_th;
      const double s_ho = std::min(total_s, s0 + 5.5);
      if (s_ho > s_macro + 0.25) {
        std::size_t seg_ho = seg;
        while (seg_ho + 2U < plan_size_ && plan_s_[seg_ho + 1U] < s_ho) {
          ++seg_ho;
        }
        const double span_ho = std::max(plan_s_[seg_ho + 1U] - plan_s_[seg_ho], 1.0e-9);
        const double a_ho = std::clamp((s_ho - plan_s_[seg_ho]) / span_ho, 0.0, 1.0);
        const double hx = (1.0 - a_ho) * plan_buf_[seg_ho][0] + a_ho * plan_buf_[seg_ho + 1U][0];
        const double hy = (1.0 - a_ho) * plan_buf_[seg_ho][1] + a_ho * plan_buf_[seg_ho + 1U][1];
        const double hlen = std::hypot(hx - rx0, hy - ry0);
        if (hlen > 0.50) {
          const double cand_ux = (hx - rx0) / hlen;
          const double cand_uy = (hy - ry0) / hlen;
          const double cand_th = std::atan2(cand_uy, cand_ux);
          bool chord_clear = (std::abs(wrap_angle(cand_th - macro_th)) < 0.35);
          if (chord_clear && has_static_sectors) {
            const double chk_r = std::max(inscribed_radius_m_, 0.216) + 0.12;
            const double chk_r_sq = chk_r * chk_r;
            for (double sd = 0.4; sd <= std::min(hlen, 2.8) && chord_clear; sd += 0.4) {
              const double cx_s = rx0 + sd * cand_ux;
              const double cy_s = ry0 + sd * cand_uy;
              for (const auto& slot : sectors_buf_) {
                if (!slot.active) {
                  continue;
                }
                const double ddx = cx_s - slot.x;
                const double ddy = cy_s - slot.y;
                if (ddx * ddx + ddy * ddy < chk_r_sq) {
                  chord_clear = false;
                  break;
                }
              }
            }
          }
          if (chord_clear) {
            ho_tux = cand_ux;
            ho_tuy = cand_uy;
            ho_macro_th = cand_th;
          }
        }
      }

      bool aligned_with_lane = true;
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        const double cur_yaw = current[static_cast<std::size_t>(kHeadingIndex)];
        if (std::abs(wrap_angle(cur_yaw - ho_macro_th)) > 0.65) {
          aligned_with_lane = false;
        }
      }

      const double nux = -ho_tuy;
      const double nuy = ho_tux;
      const double half_w = std::max(inscribed_radius_m_, 0.216);
      std::size_t best_idx = active_dyn_obs_count_;
      double best_along = 1.0e9;
      double best_lat_pass = 0.0;
      double best_pass_clear = 0.0;

      const double win_end_lat = (x_win[kHorizon][0] - rx0) * nux + (x_win[kHorizon][1] - ry0) * nuy;
      for (std::size_t i = 0U; aligned_with_lane && i < active_dyn_obs_count_; ++i) {
        const auto& o = active_dyn_obs_[i];
        if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) ||
            !std::isfinite(o.radius) || o.radius <= 0.0) {
          continue;
        }
        const double ovx = std::isfinite(o.vx) ? o.vx : 0.0;
        const double ovy = std::isfinite(o.vy) ? o.vy : 0.0;
        const double spd_o = std::hypot(ovx, ovy);
        const double v_par = ovx * ho_tux + ovy * ho_tuy;
        const double v_perp = std::abs(ho_tux * ovy - ho_tuy * ovx);
        if (spd_o < 0.20 || v_par > -0.20 || v_perp >= 0.70 * std::abs(v_par)) {
          continue;
        }
        const double rel_x0 = o.cx - rx0;
        const double rel_y0 = o.cy - ry0;
        const double along0 = rel_x0 * ho_tux + rel_y0 * ho_tuy;
        if (along0 <= -0.25 || along0 >= 3.80) {
          continue;
        }
        const double lat0 = rel_x0 * nux + rel_y0 * nuy;
        const double v_close = std::max(0.20, v_lane - v_par);
        const double t_pass = std::clamp(std::max(0.0, along0) / v_close, 0.0, 3.0);
        const double v_lat_o = std::clamp(ovx * nux + ovy * nuy, -0.10, 0.10);
        const double lat_pass = lat0 + v_lat_o * std::min(t_pass, 0.6);
        const double pass_clear = o.radius + half_w + 0.26;

        const bool straight_conflict = (std::abs(lat_pass) < pass_clear);
        const bool win_reentry_conflict =
            (along0 > -0.20) && (std::abs(win_end_lat - lat_pass) < pass_clear - 0.04);
        if (!straight_conflict && !win_reentry_conflict) {
          continue;
        }
        if (along0 < best_along) {
          best_along = along0;
          best_idx = i;
          best_lat_pass = lat_pass;
          best_pass_clear = pass_clear;
        }
      }

      if (best_idx < active_dyn_obs_count_) {
        const auto& ho = active_dyn_obs_[best_idx];
        const double min_static_r = half_w + 0.15;
        const double min_static_r_sq = min_static_r * min_static_r;
        const double ramp_dist = std::clamp(0.55 * std::max(best_along, 0.50), 0.75, 1.45);
        const double min_pass_clear = ho.radius + half_w + 0.14;
        const double clear_opts[2] = {best_pass_clear, std::max(min_pass_clear, best_pass_clear - 0.12)};

        std::array<double, 2> side_order{-1.0, 1.0};
        if (best_lat_pass < -0.02) {
          side_order = {1.0, -1.0};
        } else if (best_lat_pass > 0.02) {
          side_order = {-1.0, 1.0};
        } else if (has_static_sectors) {
          // Dead-center tie-break: prefer side with larger static wall clearance.
          double min_left = 1.0e6;
          double min_right = 1.0e6;
          for (const auto& slot : sectors_buf_) {
            if (!slot.active) {
              continue;
            }
            const double sa = (slot.x - rx0) * ho_tux + (slot.y - ry0) * ho_tuy;
            if (sa < -0.25 || sa > 2.50) {
              continue;
            }
            const double sl = (slot.x - rx0) * nux + (slot.y - ry0) * nuy;
            if (sl > 0.05) {
              min_left = std::min(min_left, sl);
            } else if (sl < -0.05) {
              min_right = std::min(min_right, -sl);
            }
          }
          side_order = (min_left > min_right + 0.05) ? std::array<double, 2>{1.0, -1.0}
                                                     : std::array<double, 2>{-1.0, 1.0};
        }

        std::array<double, kHorizon + 1U> cand_x{};
        std::array<double, kHorizon + 1U> cand_y{};
        bool found_pass = false;

        for (double sgn : side_order) {
          for (double clear_try : clear_opts) {
            double lat_des = 0.0;
            if (std::abs(best_lat_pass) < clear_try) {
              lat_des = best_lat_pass + sgn * clear_try;
            } else {
              // Already laterally clear on our current lane; hold parallel until past.
              lat_des = 0.0;
            }
            lat_des = std::clamp(lat_des, -0.95, 0.95);

            bool ok = true;
            for (std::size_t k = 0U; k <= kHorizon; ++k) {
              const double u = std::clamp(s_lane[k] / ramp_dist, 0.0, 1.0);
              const double smooth = std::sin(0.5 * kPi * u);
              const double lat_k = lat_des * smooth;
              cand_x[k] = rx0 + s_lane[k] * ho_tux + lat_k * nux;
              cand_y[k] = ry0 + s_lane[k] * ho_tuy + lat_k * nuy;
              if (k > 0U && (k % 2U == 1U || k == kHorizon)) {
                if (has_static_sectors) {
                  for (const auto& slot : sectors_buf_) {
                    if (!slot.active) {
                      continue;
                    }
                    const double ddx = cand_x[k] - slot.x;
                    const double ddy = cand_y[k] - slot.y;
                    if (ddx * ddx + ddy * ddy < min_static_r_sq) {
                      ok = false;
                      break;
                    }
                  }
                  if (!ok) {
                    break;
                  }
                }
                const double t_k = static_cast<double>(k) * kDt;
                for (std::size_t j = 0U; j < active_dyn_obs_count_; ++j) {
                  if (j == best_idx) {
                    continue;
                  }
                  const auto& o2 = active_dyn_obs_[j];
                  if (!o2.active || !std::isfinite(o2.cx) || !std::isfinite(o2.cy) || o2.radius <= 0.0) {
                    continue;
                  }
                  const double ox2 = o2.cx + (std::isfinite(o2.vx) ? o2.vx : 0.0) * t_k;
                  const double oy2 = o2.cy + (std::isfinite(o2.vy) ? o2.vy : 0.0) * t_k;
                  const double r2 = o2.radius + half_w + 0.14;
                  const double ddx = cand_x[k] - ox2;
                  const double ddy = cand_y[k] - oy2;
                  if (ddx * ddx + ddy * ddy < r2 * r2) {
                    ok = false;
                    break;
                  }
                }
                if (!ok) {
                  break;
                }
              }
            }
            if (ok) {
              found_pass = true;
              break;
            }
          }
          if (found_pass) {
            break;
          }
        }

        if (found_pass) {
          double prev_th = 0.0;
          if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
            prev_th = current[static_cast<std::size_t>(kHeadingIndex)];
          }
          for (std::size_t k = 0U; k <= kHorizon; ++k) {
            x_win[k][0] = cand_x[k];
            x_win[k][1] = cand_y[k];
            if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
              double seg_th = ho_macro_th;
              if (k < kHorizon) {
                const double dx = cand_x[k + 1U] - cand_x[k];
                const double dy = cand_y[k + 1U] - cand_y[k];
                if (std::hypot(dx, dy) > 1.0e-5) {
                  seg_th = std::atan2(dy, dx);
                }
              } else if (k > 0U) {
                const double dx = cand_x[k] - cand_x[k - 1U];
                const double dy = cand_y[k] - cand_y[k - 1U];
                if (std::hypot(dx, dy) > 1.0e-5) {
                  seg_th = std::atan2(dy, dx);
                }
              }
              const double unwrapped = prev_th + wrap_angle(seg_th - prev_th);
              x_win[k][static_cast<std::size_t>(kHeadingIndex)] = unwrapped;
              prev_th = unwrapped;
            }
            const double vk = v_seq[k];
            if constexpr ((kIsIcrLagged || kIsAccelInputDiffDrive) && kNx >= 5) {
              x_win[k][3] = vk;
              x_win[k][4] = 0.0;
            }
            if (k < kHorizon) {
              u_win[k].fill(0.0);
              if constexpr (!kIsAccelInputDiffDrive) {
                u_win[k][0] = std::clamp(vk, live_u_min_[0], live_u_max_[0]);
              }
            }
          }
          return true;
        }
      }
    }
    return false;
  }
}

void MpcNav2Controller::update_corridors_from_costmap(
    nav2_costmap_2d::Costmap2D* costmap,
    const StateVec& current,
    HorizonStates& x_win) noexcept {
  const double eval_time_s = clock_ ? clock_->now().seconds() : 0.0;
  update_corridors_from_costmap(costmap, current, x_win, eval_time_s);
}

void MpcNav2Controller::update_corridors_from_costmap(
    nav2_costmap_2d::Costmap2D* costmap,
    const StateVec& current,
    HorizonStates& x_win,
    double eval_time_s) noexcept {
  safe_A_buf_.fill(0.0);
  safe_b_buf_.fill(1.0e6);
  refresh_active_dynamic_obstacles_noalloc(eval_time_s);
  const CbfObstacle* dyn_ptr = (enable_dynamic_obstacle_feed_ && active_dyn_obs_count_ > 0U)
                                   ? active_dyn_obs_.data()
                                   : nullptr;
  const std::size_t dyn_cnt = (dyn_ptr != nullptr) ? active_dyn_obs_count_ : 0U;

  if constexpr (!kSafeCorridors || kNx < 2) {
    if constexpr (kNx >= 2) {
      std::size_t hits = 0U;
      double disk_r = 0.025;
      if (costmap != nullptr) {
        disk_r = 0.5 * std::max(1.0e-4, costmap->getResolution());
        hits = extract_sector_obstacles_masked(
            costmap, current[0], current[1], dyn_ptr, dyn_cnt, sectors_buf_);
      }
      merge_and_push_obstacles_noalloc(current, disk_r, hits > 0U);
    }
    (void)x_win;
    return;
  } else {
    if (costmap == nullptr) {
      reset_corridor_history();
      engine_.set_corridors(safe_A_buf_, safe_b_buf_);
      merge_and_push_obstacles_noalloc(current, 0.025, /*has_static_sectors=*/false);
      return;
    }
    const double resolution = std::max(1.0e-4, costmap->getResolution());
    const double half_cell = 0.5 * resolution;
    const std::size_t active_hits = extract_sector_obstacles_masked(
        costmap, current[0], current[1], dyn_ptr, dyn_cnt, sectors_buf_);
    merge_and_push_obstacles_noalloc(current, half_cell, active_hits > 0U);
    if (active_hits == 0) {
      corridor_hist_ = {};
      corridor_hist_count_ = 0;
      engine_.set_corridors(safe_A_buf_, safe_b_buf_);
      return;
    }

    // Keep the nudged reference inside the corridor by the safety margin.
    // Stopping on the corridor boundary leaves SQP-RTI stationarity above the KKT guard.
    const double nudge_r = std::max(
        half_cell + footprint_radius_m_ + safety_margin_m_,
        half_cell + obstacle_margin_m_ + safety_margin_m_);
    const double cell_r = half_cell + std::max(footprint_radius_m_, obstacle_margin_m_);
    const double eff_inscribed_m = std::clamp(inscribed_radius_m_, 0.04, footprint_radius_m_);
    const double min_eff_r = half_cell + eff_inscribed_m;
    [[maybe_unused]] const double rect_half_len_m =
        (hull_half_len_m_ > 0.0 && hull_half_wid_m_ > 0.0)
            ? hull_half_len_m_
            : std::sqrt(std::max(0.0, footprint_radius_m_ * footprint_radius_m_ - eff_inscribed_m * eff_inscribed_m));
    const double same_cell_match_sq = resolution * resolution;
    const double pinch_span_gate_m = 2.0 * (cell_r + safety_margin_m_) + 0.30;
    const double opp_tangent_window_m = nudge_r + cell_r;
    std::array<ObsCandidate, kNumSectors> candidates{};
    std::array<CorridorAnchor, kNumSectors> corridor_hist_next{};
    std::size_t corridor_hist_next_count = 0;
    corridor_normal_cross_count_ = 0;
    std::array<std::array<StageCorridorNormal, kNSafe>, kHorizon + 1> stage_normals_next{};

    for (std::size_t stage = 0; stage <= kHorizon; ++stage) {
      const double orig_x = x_win[stage][0];
      const double orig_y = x_win[stage][1];
      double px = orig_x;
      double py = orig_y;

      // Corridor-safe stage reference nudging: project x_ref outward from encroaching lethal cells
      // (averaging opposing doorway jamb pushes to center cleanly, capped at <= 0.35 m).
      // Weight by the max shortfall in each of 4 quadrants so clustered rays on one wall
      // cannot dominate a single opposing jamb.
      for (int pass = 0; pass < 3; ++pass) {
        double quad_dx[4] = {0.0, 0.0, 0.0, 0.0};
        double quad_dy[4] = {0.0, 0.0, 0.0, 0.0};
        double quad_short[4] = {0.0, 0.0, 0.0, 0.0};
        int n_quad = 0;
        for (const auto& slot : sectors_buf_) {
          if (!slot.active) {
            continue;
          }
          const double vx = px - slot.x;
          const double vy = py - slot.y;
          const double dist = std::hypot(vx, vy);
          if (dist >= nudge_r) {
            continue;
          }
          const double shortfall = nudge_r - dist;
          double ux = 0.0;
          double uy = 0.0;
          if (dist > 1.0e-6) {
            ux = vx / dist;
            uy = vy / dist;
          } else {
            const double rx = current[0] - slot.x;
            const double ry = current[1] - slot.y;
            const double rn = std::hypot(rx, ry);
            if (rn > 1.0e-6) {
              ux = rx / rn;
              uy = ry / rn;
            }
          }
          const int quadrant = ((ux >= 0.0) ? 0 : 1) + ((uy >= 0.0) ? 0 : 2);
          if (shortfall > quad_short[quadrant]) {
            if (quad_short[quadrant] <= 0.0) {
              ++n_quad;
            }
            quad_short[quadrant] = shortfall;
            quad_dx[quadrant] = ux * shortfall;
            quad_dy[quadrant] = uy * shortfall;
          }
        }
        if (n_quad == 0) {
          break;
        }
        double sum_dx = 0.0;
        double sum_dy = 0.0;
        for (int q = 0; q < 4; ++q) {
          sum_dx += quad_dx[q];
          sum_dy += quad_dy[q];
        }
        const double inv_n = 1.0 / static_cast<double>(n_quad);
        px += sum_dx * inv_n;
        py += sum_dy * inv_n;
        const double tot_dx = px - orig_x;
        const double tot_dy = py - orig_y;
        const double tot_norm = std::hypot(tot_dx, tot_dy);
        if (tot_norm > kMaxRefNudgeM) {
          const double scale = kMaxRefNudgeM / tot_norm;
          px = orig_x + tot_dx * scale;
          py = orig_y + tot_dy * scale;
        }
      }
      x_win[stage][0] = px;
      x_win[stage][1] = py;

      std::size_t n_cand = 0;
      for (const auto& slot : sectors_buf_) {
        if (!slot.active) {
          continue;
        }
        const double dist = std::hypot(px - slot.x, py - slot.y);
        ObsCandidate cand{slot.x, slot.y, dist - cell_r, dist - cell_r, 0.0, 0.0, false};
        if (enable_corridor_hysteresis_ && corridor_hist_count_ > 0U) {
          const int hist_i = find_corridor_anchor(
              corridor_hist_, corridor_hist_count_, slot.x, slot.y, corridor_persist_match_m_);
          if (hist_i >= 0) {
            cand.persistent = true;
            cand.prev_nx = corridor_hist_[static_cast<std::size_t>(hist_i)].nx;
            cand.prev_ny = corridor_hist_[static_cast<std::size_t>(hist_i)].ny;
            const double ramp =
                std::clamp((cand.clearance - corridor_immediate_safety_m_) / 0.08, 0.0, 1.0);
            cand.score = cand.clearance - corridor_hysteresis_m_ * ramp;
          }
        }
        candidates[n_cand++] = cand;
      }
      std::sort(
          candidates.begin(),
          candidates.begin() + static_cast<std::ptrdiff_t>(n_cand),
          [](const ObsCandidate& a, const ObsCandidate& b) { return a.score < b.score; });

      [[maybe_unused]] double stage_cos = 1.0;
      [[maybe_unused]] double stage_sin = 0.0;
      if constexpr (!kHoverSafe && kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        const double stage_yaw = x_win[stage][static_cast<std::size_t>(kHeadingIndex)];
        if (std::isfinite(stage_yaw)) {
          stage_cos = std::cos(stage_yaw);
          stage_sin = std::sin(stage_yaw);
        }
      }

      const std::size_t keep = std::min(n_cand, kNSafe);
      const std::size_t a_stride = kNSafe * kSafeDim;
      for (std::size_t h = 0; h < keep; ++h) {
        const double dx = px - candidates[h].x;
        const double dy = py - candidates[h].y;
        const double norm = std::hypot(dx, dy);
        if (norm < 1.0e-6) {
          continue;
        }
        double nx = dx / norm;
        double ny = dy / norm;
        bool held_flip = false;
        if (enable_corridor_hysteresis_ && candidates[h].persistent) {
          const StageCorridorNormal* prev_stage = nullptr;
          double best_d2 = same_cell_match_sq;
          for (std::size_t a = 0; a < kNSafe; ++a) {
            const auto& prev = corridor_stage_normals_[stage][a];
            if (!prev.active) {
              continue;
            }
            const double hx = prev.x - candidates[h].x;
            const double hy = prev.y - candidates[h].y;
            const double d2 = hx * hx + hy * hy;
            if (d2 <= best_d2) {
              best_d2 = d2;
              prev_stage = &prev;
            }
          }
          if (prev_stage != nullptr) {
            const double prev_norm = std::hypot(prev_stage->nx, prev_stage->ny);
            if (prev_norm > 0.5) {
              const double pnx = prev_stage->nx / prev_norm;
              const double pny = prev_stage->ny / prev_norm;
              const double dot = nx * pnx + ny * pny;
              if (dot < 0.0) {
                ++corridor_normal_cross_count_;
                // Strictly single-tick anti-chatter hold: only when a replan waypoint momentarily
                // grazed the obstacle interior (orig_dist < cell_r) while the robot itself still
                // has full clearance on prev_n's free side. Never freezes tangential rotation
                // (dot >= 0) across advancing horizon stages and never seals a genuine replan
                // onto the opposite free side.
                const double orig_dist = std::hypot(orig_x - candidates[h].x, orig_y - candidates[h].y);
                const double robot_side =
                    (current[0] - candidates[h].x) * pnx + (current[1] - candidates[h].y) * pny;
                const double orig_side =
                    (orig_x - candidates[h].x) * pnx + (orig_y - candidates[h].y) * pny;
                if (!prev_stage->held && robot_side >= cell_r && orig_dist < cell_r &&
                    orig_side >= -corridor_hysteresis_m_) {
                  nx = pnx;
                  ny = pny;
                  held_flip = true;
                }
              }
            }
          }
        }
        // Separate nominal safety clearance (cell_r) from the hard physical feasibility floor
        // (min_eff_r = half_cell + inscribed_radius_m_) when opposing obstacles pinch a narrow gap.
        double eff_r = cell_r;
        double min_opp_span = std::numeric_limits<double>::infinity();
        bool has_opposing = false;
        for (const auto& slot : sectors_buf_) {
          if (!slot.active) {
            continue;
          }
          const double rel_stage = (px - slot.x) * nx + (py - slot.y) * ny;
          if (rel_stage >= -0.02) {
            continue;
          }
          const double ox_diff = slot.x - candidates[h].x;
          const double oy_diff = slot.y - candidates[h].y;
          const double span_n = ox_diff * nx + oy_diff * ny;
          const double tang_n = std::abs(ox_diff * (-ny) + oy_diff * nx);
          if (span_n > 0.05 && tang_n <= opp_tangent_window_m) {
            has_opposing = true;
            if (span_n < min_opp_span) {
              min_opp_span = span_n;
            }
          }
        }
        if (has_opposing && min_opp_span <= pinch_span_gate_m) {
          double oriented_r = half_cell + footprint_radius_m_;
          if constexpr (!kHoverSafe && kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
            const double c_lon = std::abs(nx * stage_cos + ny * stage_sin);
            const double c_lat = std::abs(-nx * stage_sin + ny * stage_cos);
            const double ell_r = std::hypot(footprint_radius_m_ * c_lon, eff_inscribed_m * c_lat);
            const double box_r = rect_half_len_m * c_lon + eff_inscribed_m * c_lat;
            oriented_r =
                half_cell + std::clamp(std::max(ell_r, box_r), eff_inscribed_m, footprint_radius_m_);
          }
          const double orig_dist = std::hypot(orig_x - candidates[h].x, orig_y - candidates[h].y);
          const double gap_budget_r = 0.5 * std::max(0.0, min_opp_span - 2.0 * safety_margin_m_);
          if (orig_dist < nudge_r || 0.92 * norm < cell_r) {
            const double target_r =
                std::min(std::min(cell_r, oriented_r), std::min(gap_budget_r, 0.92 * norm));
            eff_r = std::clamp(target_r, min_eff_r, cell_r);
          } else {
            const double roomy_budget_r = min_opp_span - min_eff_r - 2.0 * safety_margin_m_;
            const double target_r = std::min(cell_r, std::min(roomy_budget_r, 0.92 * norm));
            eff_r = std::clamp(target_r, min_eff_r, cell_r);
          }
        }
        safe_A_buf_[stage * a_stride + h + 0 * kNSafe] = -nx;
        safe_A_buf_[stage * a_stride + h + 1 * kNSafe] = -ny;
        safe_b_buf_[stage * kNSafe + h] = -(nx * candidates[h].x + ny * candidates[h].y + eff_r);
        if (h < kNSafe) {
          stage_normals_next[stage][h] =
              StageCorridorNormal{candidates[h].x, candidates[h].y, nx, ny, px, py, held_flip, true};
        }

        bool already = false;
        for (std::size_t k = 0; k < corridor_hist_next_count; ++k) {
          const double hx = corridor_hist_next[k].x - candidates[h].x;
          const double hy = corridor_hist_next[k].y - candidates[h].y;
          if (hx * hx + hy * hy <= 1.0e-8) {
            already = true;
            break;
          }
        }
        if (!already && corridor_hist_next_count < corridor_hist_next.size()) {
          corridor_hist_next[corridor_hist_next_count++] =
              CorridorAnchor{candidates[h].x, candidates[h].y, nx, ny, true};
        }
      }
    }
    corridor_hist_ = corridor_hist_next;
    corridor_hist_count_ = corridor_hist_next_count;
    corridor_stage_normals_ = stage_normals_next;
    engine_.set_corridors(safe_A_buf_, safe_b_buf_);
  }
}

double MpcNav2Controller::build_horizon_reference(
    const StateVec& current,
    double current_speed,
    HorizonStates& x_win,
    HorizonInputs& u_win) const noexcept {
  if constexpr (kHoverSafe || kNu < 1) {
    (void)current_speed;
  }
  const InputVec zero_u = safe_stop_command();
  if (plan_size_ == 0) {
    const StateVec unwrapped = unwrap_reference(current, engine_.goal());
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      x_win[k] = unwrapped;
    }
    for (std::size_t k = 0; k < kHorizon; ++k) {
      u_win[k] = zero_u;
    }
    const double dx = (kNx >= 1) ? (engine_.goal()[0] - current[0]) : 0.0;
    const double dy = (kNx >= 2) ? (engine_.goal()[1] - current[1]) : 0.0;
    return std::hypot(dx, dy);
  }

  const double total_s = plan_s_[plan_size_ - 1];
  if (plan_size_ == 1 || total_s < 1.0e-5) {
    StateVec unwrapped = unwrap_reference(current, plan_buf_[plan_size_ - 1]);
    if constexpr ((kIsAckermannLagged || kIsAccelInputDiffDrive || kIsIcrLagged) && kNx >= 5) {
      unwrapped[3] = 0.0;
      unwrapped[4] = 0.0;
    } else if constexpr (kIsOmniMecanum && kNx >= 6) {
      unwrapped[3] = 0.0;
      unwrapped[4] = 0.0;
      unwrapped[5] = 0.0;
    }
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      x_win[k] = unwrapped;
    }
    for (std::size_t k = 0; k < kHorizon; ++k) {
      u_win[k] = zero_u;
    }
    const double dx = (kNx >= 1) ? (plan_buf_[plan_size_ - 1][0] - current[0]) : 0.0;
    const double dy = (kNx >= 2) ? (plan_buf_[plan_size_ - 1][1] - current[1]) : 0.0;
    return std::hypot(dx, dy);
  }

  // Project current robot XY onto the closest polyline segment using a local arc-length
  // window [last_plan_s_ - 0.5, last_plan_s_ + 2.5] first to avoid jumping across self-crossings
  // or hairpins, falling back to global projection only if min distance > 1.0 m.
  auto project_plan_window = [&](double s_lo, double s_hi, double& out_s, double& out_d2) noexcept {
    out_s = 0.0;
    out_d2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < plan_size_; ++i) {
      const double seg_s0 = plan_s_[i];
      const double seg_s1 = plan_s_[i + 1];
      if (seg_s1 < s_lo - 1.0e-9 || seg_s0 > s_hi + 1.0e-9) {
        continue;
      }
      const double ax = plan_buf_[i][0];
      const double ay = (kNx >= 2) ? plan_buf_[i][1] : 0.0;
      const double bx = plan_buf_[i + 1][0];
      const double by = (kNx >= 2) ? plan_buf_[i + 1][1] : 0.0;
      const double sx = bx - ax;
      const double sy = by - ay;
      const double len2 = sx * sx + sy * sy;
      const double seg_span = seg_s1 - seg_s0;
      double alpha_lo = 0.0;
      double alpha_hi = 1.0;
      if (seg_span > 1.0e-9) {
        alpha_lo = std::clamp((s_lo - seg_s0) / seg_span, 0.0, 1.0);
        alpha_hi = std::clamp((s_hi - seg_s0) / seg_span, 0.0, 1.0);
      }
      double alpha = alpha_lo;
      if (len2 > 1.0e-12) {
        alpha = std::clamp(
            ((current[0] - ax) * sx + (((kNx >= 2) ? current[1] : 0.0) - ay) * sy) / len2,
            alpha_lo,
            alpha_hi);
      }
      const double px = ax + alpha * sx;
      const double py = ay + alpha * sy;
      const double dx = current[0] - px;
      const double dy = ((kNx >= 2) ? current[1] : 0.0) - py;
      const double d2 = dx * dx + dy * dy;
      if (d2 <= out_d2) {
        out_d2 = d2;
        out_s = seg_s0 + alpha * seg_span;
      }
    }
  };

  double best_s = 0.0;
  double best_d2 = std::numeric_limits<double>::infinity();
  if (has_last_plan_s_) {
    const double w_lo = std::max(0.0, last_plan_s_ - 0.5);
    const double w_hi = std::min(total_s, last_plan_s_ + 2.5);
    project_plan_window(w_lo, w_hi, best_s, best_d2);
  }
  if (!has_last_plan_s_ || best_d2 > 1.0) {
    project_plan_window(0.0, total_s, best_s, best_d2);
  }

  const double v_lo_bound =
      ((kIsAccelInputDiffDrive || kIsOmniMecanum) && kNx >= 5)
          ? live_x_min_[3]
          : ((kNu >= 1) ? live_u_min_[0] : 0.0);
  const double v_hi_bound =
      ((kIsAccelInputDiffDrive || kIsOmniMecanum) && kNx >= 5)
          ? live_x_max_[3]
          : ((kNu >= 1) ? live_u_max_[0] : 0.0);
  const double speed_scale =
      ((kIsAccelInputDiffDrive || kIsOmniMecanum) && kNx >= 5)
          ? ((nominal_x_max_[3] > 1.0e-6) ? std::clamp(live_x_max_[3] / nominal_x_max_[3], 0.0, 1.0) : 1.0)
          : ((kNu >= 1 && nominal_u_max_[0] > 1.0e-6)
                 ? std::clamp(live_u_max_[0] / nominal_u_max_[0], 0.0, 1.0)
                 : 1.0);

  const double s0_proj = std::clamp(best_s, 0.0, total_s);
  last_plan_s_ = s0_proj;
  has_last_plan_s_ = true;
  const double rem_s = std::max(0.0, total_s - s0_proj);
  double s_cur = s0_proj;
  std::size_t seg_idx = 0;
  StateVec prev_ref = current;
  std::array<double, kHorizon + 1> stage_v{};
  std::array<double, kHorizon + 1> stage_kappa{};
  const double dv_knot = std::max(0.05, max_lin_accel_) * std::max(kDt, 1.0e-3);
  double v_prev_knot = 0.0;
  if constexpr (!kHoverSafe && kNu >= 1) {
    const double v_meas = std::isfinite(current_speed) ? current_speed : 0.0;
    v_prev_knot = std::clamp(v_meas, std::max(0.0, v_lo_bound), v_hi_bound);
  }

  for (std::size_t k = 0; k <= kHorizon; ++k) {
    while (seg_idx + 2 < plan_size_ && plan_s_[seg_idx + 1] < s_cur) {
      ++seg_idx;
    }
    const double s0 = plan_s_[seg_idx];
    const double s1 = plan_s_[seg_idx + 1];
    const double span = std::max(s1 - s0, 1.0e-9);
    const double alpha = std::clamp((s_cur - s0) / span, 0.0, 1.0);

    StateVec raw{};
    for (std::size_t j = 0; j < kNx; ++j) {
      raw[j] = (1.0 - alpha) * plan_buf_[seg_idx][j] + alpha * plan_buf_[seg_idx + 1][j];
    }
    if constexpr (!kHoverSafe && kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx && kNx >= 3) {
      constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
      const double y0 = plan_buf_[seg_idx][h_idx];
      const double dyaw = wrap_angle(plan_buf_[seg_idx + 1][h_idx] - y0);
      raw[h_idx] = wrap_angle(y0 + alpha * dyaw);
    }

    const double kappa_interp = (1.0 - alpha) * plan_kappa_[seg_idx] + alpha * plan_kappa_[seg_idx + 1];
    double v_interp = ((1.0 - alpha) * plan_v_[seg_idx] + alpha * plan_v_[seg_idx + 1]) * speed_scale;
    const double rem_k = std::max(0.0, total_s - s_cur);
    if (s_cur >= total_s - 1.0e-4) {
      v_interp = 0.0;
    } else if constexpr (!kHoverSafe && kNu >= 1) {
      if constexpr (!kIsAckermann) {
        if (rem_k < 0.75) {
          // Conservative near-goal braking cap accounting for real diff-drive motor lag & slew limits
          // so the robot settles inside xy_goal_tolerance without overshooting into a 360-deg orbit.
          const double a_brake_goal = std::clamp(0.26 * max_lin_accel_, 0.12, 0.24);
          v_interp = std::min(v_interp, std::sqrt(2.0 * a_brake_goal * rem_k));
        }
      }
      v_interp = std::clamp(v_interp, std::max(0.0, v_lo_bound), v_hi_bound);
      // Anchor knot 0 smoothly from current forward speed and bound per-knot speed step
      // by max_lin_accel * kDt so periodic 1 Hz Nav2 replans never inject step v_ref kicks.
      v_interp = std::clamp(v_interp, v_prev_knot - dv_knot, v_prev_knot + dv_knot);
      v_interp = std::clamp(v_interp, std::max(0.0, v_lo_bound), v_hi_bound);
    } else if constexpr (kNu >= 1) {
      v_interp = std::clamp(v_interp, std::max(0.0, v_lo_bound), v_hi_bound);
    }
    v_prev_knot = v_interp;
    stage_v[k] = v_interp;
    stage_kappa[k] = kappa_interp;

    x_win[k] = unwrap_reference(prev_ref, raw);
    prev_ref = x_win[k];
    s_cur = std::min(total_s, s_cur + v_interp * kDt);
  }

  // Anti-saddle bearing consistency for forward-only non-Ackermann robots near the goal:
  // if outside XY goal tolerance (<= 0.45 m) and facing > ~37 deg away from the goal point,
  // align all horizon heading references to the goal bearing so early tangent knots and
  // terminal goal_yaw cannot pull in opposite rotational directions and freeze at v = 0.
  if constexpr (!kIsAckermann && !kIsOmniMecanum && !kHoverSafe && kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx && kNx >= 3) {
    const double gx = plan_buf_[plan_size_ - 1][0];
    const double gy = plan_buf_[plan_size_ - 1][1];
    const double dx_g = gx - current[0];
    const double dy_g = gy - current[1];
    const double goal_dist = std::hypot(dx_g, dy_g);
    const double min_align_dist = std::max(0.05, rotate_to_goal_xy_tol_);
    if (goal_dist > min_align_dist && goal_dist <= 0.45 && rem_s <= 0.55) {
      constexpr std::size_t h_idx = static_cast<std::size_t>(kHeadingIndex);
      const double bearing = std::atan2(dy_g, dx_g);
      const double b_err = wrap_angle(bearing - current[h_idx]);
      if (std::abs(b_err) > 0.65) {
        const double target_yaw = current[h_idx] + b_err;
        for (std::size_t k = 0; k <= kHorizon; ++k) {
          x_win[k][h_idx] = target_yaw;
          stage_v[k] = 0.0;
          stage_kappa[k] = 0.0;
        }
      }
    }
  }

  if constexpr (kHoverSafe) {
    for (std::size_t k = 0; k < kHorizon; ++k) {
      u_win[k] = zero_u;
    }
  } else if constexpr (kIsAccelInputDiffDrive && kNx >= 5 && kNu >= 2) {
    const double dt_val = std::max(kDt, 1.0e-3);
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      const double v_ref = std::clamp(stage_v[k], v_lo_bound, v_hi_bound);
      const double w_ref = (std::abs(v_ref) > 1.0e-6)
                               ? std::clamp(v_ref * stage_kappa[k], live_x_min_[4], live_x_max_[4])
                               : 0.0;
      x_win[k][3] = v_ref;
      x_win[k][4] = w_ref;
    }
    for (std::size_t k = 0; k < kHorizon; ++k) {
      InputVec acc = zero_u;
      if (k + 1 == kHorizon && x_win[kHorizon][3] <= 1.0e-6 && x_win[k][3] <= 1.0e-6) {
        acc[0] = 0.0;
        acc[1] = 0.0;
      } else {
        acc[0] = std::clamp((x_win[k + 1][3] - x_win[k][3]) / dt_val, live_u_min_[0], live_u_max_[0]);
        acc[1] = std::clamp((x_win[k + 1][4] - x_win[k][4]) / dt_val, live_u_min_[1], live_u_max_[1]);
      }
      u_win[k] = acc;
    }
  } else if constexpr (kIsOmniMecanum && kNx >= 6 && kNu >= 3) {
    const double dt_val = std::max(kDt, 1.0e-3);
    for (std::size_t k = 0; k <= kHorizon; ++k) {
      const double v_ref = std::clamp(stage_v[k], live_x_min_[3], live_x_max_[3]);
      const double w_ref = (std::abs(v_ref) > 1.0e-6)
                               ? std::clamp(v_ref * stage_kappa[k], live_x_min_[5], live_x_max_[5])
                               : 0.0;
      x_win[k][3] = v_ref;
      x_win[k][4] = 0.0;
      x_win[k][5] = w_ref;
    }
    for (std::size_t k = 0; k < kHorizon; ++k) {
      InputVec acc = zero_u;
      acc[0] = std::clamp((x_win[k + 1][3] - x_win[k][3]) / dt_val, live_u_min_[0], live_u_max_[0]);
      acc[1] = 0.0;
      acc[2] = std::clamp((x_win[k + 1][5] - x_win[k][5]) / dt_val, live_u_min_[2], live_u_max_[2]);
      u_win[k] = acc;
    }
  } else if constexpr (kNu >= 1) {
    for (std::size_t k = 0; k < kHorizon; ++k) {
      InputVec cmd = zero_u;
      const double v_ref = std::clamp(stage_v[k], live_u_min_[0], live_u_max_[0]);
      if constexpr (kIsIcrSkidSteer && kNu >= 2) {
        const double alpha_t = engine_.alpha_terrain();
        const double chi_lim = std::max(0.5, icr_effective_chi(v_ref, v_ref * stage_kappa[k], alpha_t));
        const double inv_chi = 1.0 / chi_lim;
        const double w_lo = (kIsIcrLagged && kNx >= 5) ? live_x_min_[4] : (live_u_min_[1] * inv_chi);
        const double w_hi = (kIsIcrLagged && kNx >= 5) ? live_x_max_[4] : (live_u_max_[1] * inv_chi);
        const double w_ref = std::clamp(v_ref * stage_kappa[k], w_lo, w_hi);
        cmd[0] = std::clamp(icr_v_cmd_feedforward(v_ref, w_ref), live_u_min_[0], live_u_max_[0]);
        cmd[1] = std::clamp(icr_w_cmd_feedforward(v_ref, w_ref, alpha_t), live_u_min_[1], live_u_max_[1]);
        if constexpr (kIsIcrLagged && kNx >= 5) {
          x_win[k][3] = std::clamp(v_ref - kYIcrBias * w_ref, live_x_min_[3], live_x_max_[3]);
          x_win[k][4] = w_ref;
        }
      } else {
        cmd[0] = v_ref;
        if constexpr (kNu >= 2) {
          if constexpr (kIsAckermann) {
            const double delta_ref =
                (std::abs(v_ref) >= 1.0e-4 || std::abs(stage_kappa[k]) >= 1.0e-4)
                    ? ackermann_steer_from_curvature(stage_kappa[k], v_ref)
                    : 0.0;
            cmd[1] = std::clamp(delta_ref, live_u_min_[1], live_u_max_[1]);
          } else {
            const double w_ref = v_ref * stage_kappa[k];
            cmd[1] = std::clamp(w_ref, live_u_min_[1], live_u_max_[1]);
          }
        }
        if constexpr (kIsAckermannLagged && kNx >= 5 && kNu >= 2) {
          x_win[k][3] = cmd[0];
          x_win[k][4] = cmd[1];
        }
      }
      u_win[k] = cmd;
    }
    if constexpr (kIsAckermannLagged && kNx >= 5 && kNu >= 2) {
      const double v_end = std::clamp(stage_v[kHorizon], live_u_min_[0], live_u_max_[0]);
      const double d_end =
          (std::abs(v_end) >= 1.0e-4)
              ? std::clamp(ackermann_steer_from_curvature(stage_kappa[kHorizon], v_end), live_u_min_[1], live_u_max_[1])
              : 0.0;
      x_win[kHorizon][3] = v_end;
      x_win[kHorizon][4] = d_end;
    } else if constexpr (kIsIcrLagged && kNx >= 5 && kNu >= 2) {
      const double v_end = std::clamp(stage_v[kHorizon], live_u_min_[0], live_u_max_[0]);
      const double w_end = std::clamp(v_end * stage_kappa[kHorizon], live_x_min_[4], live_x_max_[4]);
      x_win[kHorizon][3] = std::clamp(v_end - kYIcrBias * w_end, live_x_min_[3], live_x_max_[3]);
      x_win[kHorizon][4] = w_end;
    }
  } else {
    for (std::size_t k = 0; k < kHorizon; ++k) {
      u_win[k] = zero_u;
    }
  }
  return rem_s;
}

geometry_msgs::msg::TwistStamped MpcNav2Controller::computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,
    nav2_core::GoalChecker* goal_checker) {
  computeVelocityCommandsInPlace(pose, velocity, goal_checker, cmd_buf_);
  return cmd_buf_;
}

void MpcNav2Controller::computeVelocityCommandsInPlace(
    const geometry_msgs::msg::PoseStamped& pose,
    const geometry_msgs::msg::Twist& velocity,
    nav2_core::GoalChecker* goal_checker,
    geometry_msgs::msg::TwistStamped& cmd) {
  const auto tick_start = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> guard(ctrl_mutex_);
  maybe_apply_rt_priority_worker_noalloc();

  const auto steady_now = tick_start;
  const bool has_jitter_dt = has_jitter_prev_steady_;
  const double jitter_dt_ms =
      has_jitter_dt ? std::chrono::duration<double, std::milli>(tick_start - jitter_prev_steady_).count() : 0.0;
  jitter_prev_steady_ = tick_start;
  has_jitter_prev_steady_ = true;

  // Clean per-tick defaults before RAII guard so early returns / throws never leak prior tick stats.
  double tick_solve_ms = 0.0;
  std::int32_t tick_solver_status = 0;
  bool tick_fallback_used = false;
  struct JitterTickGuard {
    MpcNav2Controller* self;
    std::chrono::steady_clock::time_point t0;
    bool has_dt;
    double dt_ms;
    double& solve_ms;
    std::int32_t& solver_status;
    bool& fallback_used;
    ~JitterTickGuard() noexcept {
      const auto t1 = std::chrono::steady_clock::now();
      const double total_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
      self->record_jitter_sample(t0, has_dt, dt_ms, solve_ms, total_ms, solver_status, fallback_used);
    }
  } jitter_guard{this, tick_start, has_jitter_dt, jitter_dt_ms, tick_solve_ms, tick_solver_status, tick_fallback_used};

  const double now_s = clock_ ? clock_->now().seconds() : 0.0;
  const double stamp_s = static_cast<double>(pose.header.stamp.sec) +
                         1.0e-9 * static_cast<double>(pose.header.stamp.nanosec);
  const bool has_stamp = (pose.header.stamp.sec != 0 || pose.header.stamp.nanosec != 0);

  cmd.twist = geometry_msgs::msg::Twist{};
  if (has_stamp || !clock_) {
    cmd.header.stamp = pose.header.stamp;
  } else {
    cmd.header.stamp = clock_->now();
  }
  cmd.header.frame_id.assign(base_frame_buf_.data(), base_frame_len_);

  // Let Nav2 GoalChecker own terminal stopping whenever provided.
  if (plan_size_ > 0 && goal_checker != nullptr &&
      goal_checker->isGoalReached(pose.pose, goal_pose_msg_, velocity)) {
    reset_progress_tracker();
    in_goal_yaw_align_ = false;
    reset_cmd_slew_state();
    engine_.set_applied_control(prev_cmd_);
    if constexpr ((kIsAccelInputDiffDrive || kIsIcrLagged) && kNx >= 5) {
      StateVec stop_aux = engine_.state();
      stop_aux[3] = 0.0;
      stop_aux[4] = 0.0;
      engine_.update_auxiliary_state(stop_aux);
    }
    last_delta_cmd_ = 0.0;
    return;
  }

  const double pose_yaw = yaw_from_quaternion(
      pose.pose.orientation.x,
      pose.pose.orientation.y,
      pose.pose.orientation.z,
      pose.pose.orientation.w);

  StateVec current = engine_.state();
  if constexpr (kNx >= 1) current[0] = pose.pose.position.x;
  if constexpr (kNx >= 2) current[1] = pose.pose.position.y;
  if constexpr (kNx >= 2) {
    if (has_corridor_pose_) {
      const double jump = std::hypot(
          pose.pose.position.x - last_corridor_pose_x_, pose.pose.position.y - last_corridor_pose_y_);
      if (jump > corridor_teleport_reset_m_) {
        reset_corridor_history();
      }
    }
    last_corridor_pose_x_ = pose.pose.position.x;
    last_corridor_pose_y_ = pose.pose.position.y;
    has_corridor_pose_ = true;
  }
  if constexpr (kHoverSafe && kNx >= 6) {
    current[2] = pose.pose.position.z;
    current[3] = velocity.linear.x;
    current[4] = velocity.linear.y;
    current[5] = velocity.linear.z;
  } else if constexpr (kNx >= 3) {
    current[2] = pose_yaw;
  }
  const double lag_clock_s = (clock_ && now_s > 0.0) ? now_s : stamp_s;
  double next_delta_est = delta_act_est_;
  bool advance_lag = false;
  if constexpr (kIsAckermannLagged && kNx >= 5) {
    const double dt_lag =
        has_lag_time_s_ ? std::clamp(lag_clock_s - last_lag_time_s_, 0.0, 0.5) : kDt;
    if (dt_lag > 1.0e-6 || !has_lag_time_s_) {
      next_delta_est = evolve_first_order_lag(
          delta_act_est_, last_delta_cmd_, kAckermannTauDelta, has_lag_time_s_ ? dt_lag : kDt);
      advance_lag = true;
    }
    current[3] = velocity.linear.x;
    current[4] = next_delta_est;
  } else if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
    current[3] = std::isfinite(velocity.linear.x) ? velocity.linear.x : prev_vel_cmd_[0];
    current[4] = std::isfinite(velocity.angular.z) ? velocity.angular.z : prev_vel_cmd_[1];
  } else if constexpr (kIsIcrLagged && kNx >= 5) {
    current[3] = std::isfinite(velocity.linear.x) ? velocity.linear.x : 0.0;
    current[4] = std::isfinite(velocity.angular.z) ? velocity.angular.z : 0.0;
  } else if constexpr (kIsOmniMecanum && kNx >= 6) {
    current[3] = std::isfinite(velocity.linear.x) ? velocity.linear.x : prev_omni_vel_cmd_[0];
    current[4] = std::isfinite(velocity.linear.y) ? velocity.linear.y : prev_omni_vel_cmd_[1];
    current[5] = std::isfinite(velocity.angular.z) ? velocity.angular.z : prev_omni_vel_cmd_[2];
  }
  const std::array<double, 3> tw{
      velocity.linear.x, velocity.linear.y, kHoverSafe ? velocity.linear.z : velocity.angular.z};
  const bool same_pose_stamp =
      has_stamp && has_last_pose_stamp_ &&
      (pose.header.stamp.sec == last_pose_sec_) &&
      (pose.header.stamp.nanosec == last_pose_nsec_);
  if (!same_pose_stamp || !all_finite(current)) {
    if (engine_.on_odom(now_s, stamp_s, has_stamp, current, tw, true)) {
      if (has_stamp) {
        has_last_pose_stamp_ = true;
        last_pose_sec_ = pose.header.stamp.sec;
        last_pose_nsec_ = pose.header.stamp.nanosec;
      }
      if constexpr (kIsAckermannLagged && kNx >= 5) {
        if (advance_lag) {
          delta_act_est_ = next_delta_est;
          last_lag_time_s_ = lag_clock_s;
          has_lag_time_s_ = true;
        }
      } else if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
        last_odom_vel_[0] = current[3];
        last_odom_vel_[1] = current[4];
        has_last_odom_vel_ = true;
      }
    }
  } else if constexpr (kIsAckermannLagged && kNx >= 5) {
    if (advance_lag) {
      delta_act_est_ = next_delta_est;
      last_lag_time_s_ = lag_clock_s;
      has_lag_time_s_ = true;
    }
    engine_.update_auxiliary_state(current);
  } else if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
    const bool odom_vel_changed =
        has_last_odom_vel_ &&
        std::isfinite(velocity.linear.x) && std::isfinite(velocity.angular.z) &&
        (std::abs(velocity.linear.x - last_odom_vel_[0]) > 1.0e-9 ||
         std::abs(velocity.angular.z - last_odom_vel_[1]) > 1.0e-9);
    if (odom_vel_changed) {
      current[3] = velocity.linear.x;
      current[4] = velocity.angular.z;
      last_odom_vel_[0] = velocity.linear.x;
      last_odom_vel_[1] = velocity.angular.z;
    } else {
      current[3] = prev_vel_cmd_[0];
      current[4] = prev_vel_cmd_[1];
    }
    engine_.update_auxiliary_state(current);
  } else if constexpr (kIsIcrLagged && kNx >= 5) {
    engine_.update_auxiliary_state(current);
  }

  // Call order: build horizon reference (returning rem_s = total_s - best_s) -> check progress stall ->
  // nudge x_win_buf_ & pack costmap halfspaces -> pass nudged window to solver.
  const double anchor_speed =
      ((kIsAccelInputDiffDrive || kIsIcrLagged) && kNx >= 5) ? engine_.state()[3] : velocity.linear.x;
  const double rem_s = build_horizon_reference(engine_.state(), anchor_speed, x_win_buf_, u_win_buf_);

  // Progress-based local stall handoff to Nav2 Behavior Tree recovery (remaining path arc-length + near-goal yaw).
  if (plan_size_ > 0 && stall_timeout_s_ > 0.0 && std::isfinite(pose.pose.position.x) && std::isfinite(pose.pose.position.y)) {
    const double goal_dx = goal_pose_msg_.position.x - pose.pose.position.x;
    const double goal_dy = goal_pose_msg_.position.y - pose.pose.position.y;
    const double goal_dist = std::hypot(goal_dx, goal_dy);
    const double yaw_err = std::isfinite(pose_yaw)
                               ? std::abs(wrap_angle(tracked_goal_yaw_ - pose_yaw))
                               : std::numeric_limits<double>::infinity();
    const double near_goal_gate = std::max(std::max(fallback_goal_tol_m_, rotate_to_goal_xy_tol_), 0.15);
    const bool outside_goal = (goal_checker != nullptr) || (goal_dist > fallback_goal_tol_m_);
    const double check_time_s = (clock_ && now_s > 0.0) ? now_s : stamp_s;
    if (!outside_goal) {
      reset_progress_tracker();
    } else if (!has_progress_baseline_ || check_time_s < last_progress_time_s_) {
      has_progress_baseline_ = true;
      reanchor_rem_s_ = false;
      best_rem_s_ = rem_s;
      best_yaw_err_ = yaw_err;
      last_progress_time_s_ = check_time_s;
    } else {
      if (reanchor_rem_s_) {
        best_rem_s_ = rem_s;
        reanchor_rem_s_ = false;
      }
      const bool arc_progress = (rem_s <= best_rem_s_ - stall_min_progress_m_);
      const bool yaw_progress =
          (goal_dist <= near_goal_gate) &&
          std::isfinite(yaw_err) &&
          (yaw_err <= best_yaw_err_ - 0.05);
      if (arc_progress || yaw_progress) {
        if (arc_progress) {
          best_rem_s_ = rem_s;
        }
        if (goal_dist <= near_goal_gate) {
          if (std::isfinite(yaw_err) && yaw_err < best_yaw_err_) {
            best_yaw_err_ = yaw_err;
          }
        } else {
          best_yaw_err_ = yaw_err;
        }
        last_progress_time_s_ = check_time_s;
      } else if ((check_time_s - last_progress_time_s_) > stall_timeout_s_) {
        reset_progress_tracker();
        in_goal_yaw_align_ = false;
        reset_cmd_slew_state();
        engine_.set_applied_control(prev_cmd_);
        if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
          StateVec stop_aux = engine_.state();
          stop_aux[3] = 0.0;
          stop_aux[4] = 0.0;
          engine_.update_auxiliary_state(stop_aux);
        }
        throw nav2_core::ControllerException("AutoTuneMPC local progress stall");
      }
    }
  }

  const double dt_tick = compute_tick_dt(now_s, steady_now);

  // Stateful in-place terminal yaw alignment for non-Ackermann robots once inside XY goal tolerance.
  // Keeps OdomWatchdog and near-goal yaw progress stall detection active; Ackermann is completely unaffected.
  if constexpr (!kIsAckermann && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    if (plan_size_ > 0 && std::isfinite(pose.pose.position.x) && std::isfinite(pose.pose.position.y)) {
      const double goal_dist = std::hypot(
          goal_pose_msg_.position.x - pose.pose.position.x,
          goal_pose_msg_.position.y - pose.pose.position.y);
      double eff_xy_tol = rotate_to_goal_xy_tol_;
      bool has_checker_tol = false;
      if (goal_checker != nullptr) {
        geometry_msgs::msg::Pose pose_tol{};
        geometry_msgs::msg::Twist vel_tol{};
        if (goal_checker->getTolerances(pose_tol, vel_tol) &&
            std::isfinite(pose_tol.position.x) && pose_tol.position.x > 0.0) {
          eff_xy_tol = std::min(eff_xy_tol, pose_tol.position.x);
          has_checker_tol = true;
        }
      }
      const double latch_in_tol = has_checker_tol ? (0.85 * eff_xy_tol) : eff_xy_tol;
      const double latch_out_tol = has_checker_tol ? (0.98 * eff_xy_tol) : (eff_xy_tol * 1.5);
      if (eff_xy_tol > 0.0 && goal_dist <= latch_in_tol) {
        in_goal_yaw_align_ = true;
        in_goal_bearing_align_ = false;
      } else if (in_goal_yaw_align_ && eff_xy_tol > 0.0 && goal_dist > latch_out_tol) {
        in_goal_yaw_align_ = false;
      }

      // Anti-orbit in-place bearing turn for non-holonomic diff-drive robots near the goal:
      // if slightly outside XY goal tolerance (<= 0.40 m) and facing away from the goal (> 40 deg),
      // rotate cleanly in place (v = 0) toward the goal bearing instead of orbiting with R = v/w > tol.
      double bearing_err = 0.0;
      if constexpr (!kIsOmniMecanum) {
        if (!in_goal_yaw_align_ && eff_xy_tol > 0.0 && goal_dist > latch_in_tol && goal_dist <= 0.40 &&
            rem_s <= 0.55 && std::isfinite(pose_yaw)) {
          const double goal_bearing = std::atan2(
              goal_pose_msg_.position.y - pose.pose.position.y,
              goal_pose_msg_.position.x - pose.pose.position.x);
          bearing_err = wrap_angle(goal_bearing - pose_yaw);
          if (std::abs(bearing_err) > 0.70) {
            in_goal_bearing_align_ = true;
          } else if (in_goal_bearing_align_ && std::abs(bearing_err) <= 0.25) {
            in_goal_bearing_align_ = false;
          }
        } else {
          in_goal_bearing_align_ = false;
        }
      }

      if (in_goal_yaw_align_ || in_goal_bearing_align_) {
        const auto& wd = engine_.watchdog();
        const bool odom_healthy =
            wd.seen_once() && !wd.timed_out() && std::isfinite(pose_yaw) &&
            (!wd.has_last_valid() || (now_s - wd.last_valid_s()) <= odom_timeout_s_);
        if (odom_healthy) {
          const double yaw_diff = in_goal_yaw_align_
                                      ? wrap_angle(tracked_goal_yaw_ - pose_yaw)
                                      : bearing_err;
          const double abs_err = std::abs(yaw_diff);
          double w_raw = rotate_to_goal_gain_ * yaw_diff;
          constexpr double kTaperBandRad = 0.06;
          const double min_w_eff =
              rotate_to_goal_min_w_ * std::clamp(abs_err / kTaperBandRad, 0.0, 1.0);
          if (std::abs(w_raw) < min_w_eff) {
            w_raw = (yaw_diff >= 0.0) ? min_w_eff : -min_w_eff;
          }
          const double w_lo_align =
              (kIsAccelInputDiffDrive && kNx >= 5)
                  ? live_x_min_[4]
                  : ((kIsOmniMecanum && kNx >= 6) ? live_x_min_[5] : live_u_min_[1]);
          const double w_hi_align =
              (kIsAccelInputDiffDrive && kNx >= 5)
                  ? live_x_max_[4]
                  : ((kIsOmniMecanum && kNx >= 6) ? live_x_max_[5] : live_u_max_[1]);
          const double prev_w_align =
              (kIsAccelInputDiffDrive && kNx >= 5)
                  ? prev_vel_cmd_[1]
                  : ((kIsOmniMecanum && kNx >= 6) ? prev_omni_vel_cmd_[2] : prev_cmd_[1]);
          const double w_target = std::clamp(w_raw, w_lo_align, w_hi_align);
          const double max_dw = max_ang_accel_ * dt_tick * cmd_slew_scale_;
          double w_applied = std::clamp(w_target, prev_w_align - max_dw, prev_w_align + max_dw);
          w_applied = std::clamp(w_applied, w_lo_align, w_hi_align);
          if constexpr (kIsAccelInputDiffDrive && kNx >= 5) {
            prev_vel_cmd_[0] = 0.0;
            prev_vel_cmd_[1] = w_applied;
            prev_cmd_ = safe_stop_command();
            reset_sgf_history(prev_cmd_);
            engine_.set_applied_control(prev_cmd_);
            StateVec align_aux = engine_.state();
            align_aux[3] = 0.0;
            align_aux[4] = w_applied;
            engine_.update_auxiliary_state(align_aux);
          } else if constexpr (kIsOmniMecanum && kNx >= 6) {
            prev_omni_vel_cmd_[0] = 0.0;
            prev_omni_vel_cmd_[1] = 0.0;
            prev_omni_vel_cmd_[2] = w_applied;
            prev_cmd_ = safe_stop_command();
            reset_sgf_history(prev_cmd_);
            engine_.set_applied_control(prev_cmd_);
            StateVec align_aux = engine_.state();
            align_aux[3] = 0.0;
            align_aux[4] = 0.0;
            align_aux[5] = w_applied;
            engine_.update_auxiliary_state(align_aux);
          } else {
            prev_cmd_[0] = 0.0;
            prev_cmd_[1] = w_applied;
            reset_sgf_history(prev_cmd_);
            engine_.set_applied_control(prev_cmd_);
          }
          cmd.twist.linear.x = 0.0;
          cmd.twist.angular.z = w_applied;
          return;
        }
      }
    }
  }

  if (enable_online_terrain_adaptation_) {
    if (has_imu_sample_.load(std::memory_order_relaxed)) {
      engine_.on_imu_sample(
          imu_wz_.load(std::memory_order_relaxed),
          imu_az_.load(std::memory_order_relaxed),
          true);
    } else if (std::isfinite(velocity.angular.z)) {
      engine_.on_imu_sample(velocity.angular.z, 9.81, true);
    }
  }
  if (enable_tilt_guard_) {
    const int fault_code = tilt_imu_fault_code_.load(std::memory_order_relaxed);
    const double stamp_s = tilt_pub_stamp_s_.load(std::memory_order_relaxed);
    const bool arrived = has_filtered_tilt_.load(std::memory_order_acquire) ||
                         has_tilt_imu_sample_.load(std::memory_order_relaxed);
    if (fault_code != 0) {
      const char* reason = "tilt_imu_missing";
      if (fault_code == 2) {
        reason = "tilt_imu_stale";
      } else if (fault_code == 3) {
        reason = "tilt_imu_tf";
      } else if (fault_code == 4) {
        reason = "tilt_imu_nan_accel";
      } else if (fault_code == 5) {
        reason = "tilt_imu_zero_accel";
      } else if (fault_code == 6) {
        reason = "tilt_imu_nan_gyro";
      } else if (fault_code == 7) {
        reason = "tilt_imu_seqlock";
      }
      engine_.note_tilt_imu_fault(reason);
    } else if (!arrived) {
      engine_.note_tilt_imu_fault("tilt_imu_missing");
    } else if (!std::isfinite(stamp_s) || (now_s - stamp_s) > tilt_imu_timeout_s_) {
      engine_.note_tilt_imu_fault("tilt_imu_stale");
    } else if (has_filtered_tilt_.load(std::memory_order_acquire)) {
      double f_roll = 0.0;
      double f_pitch = 0.0;
      double stamp_try = stamp_s;
      bool seqlock_ok = false;
      for (int attempt = 0; attempt < 3; ++attempt) {
        const std::uint64_t s1 = tilt_pub_seq_.load(std::memory_order_acquire);
        if ((s1 & 1U) != 0U) {
          continue;
        }
        const double r_try = tilt_pub_roll_.load(std::memory_order_relaxed);
        const double p_try = tilt_pub_pitch_.load(std::memory_order_relaxed);
        stamp_try = tilt_pub_stamp_s_.load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        const std::uint64_t s2 = tilt_pub_seq_.load(std::memory_order_relaxed);
        if (s1 == s2) {
          f_roll = r_try;
          f_pitch = p_try;
          seqlock_ok = true;
          break;
        }
      }
      if (!seqlock_ok) {
        engine_.note_tilt_imu_fault("tilt_imu_seqlock");
      } else if (!std::isfinite(stamp_try) || (now_s - stamp_try) > tilt_imu_timeout_s_) {
        engine_.note_tilt_imu_fault("tilt_imu_stale");
      } else if (!std::isfinite(f_roll) || !std::isfinite(f_pitch)) {
        engine_.note_tilt_imu_fault("tilt_imu_nan_accel");
      } else {
        engine_.note_tilt_imu_ok(stamp_try, f_pitch, f_roll);
      }
    } else {
      const double ax_s = tilt_ax_.load(std::memory_order_relaxed);
      const double ay_s = tilt_ay_.load(std::memory_order_relaxed);
      const double az_s = tilt_az_.load(std::memory_order_relaxed);
      engine_.on_imu_tilt_sample(
          ax_s,
          ay_s,
          az_s,
          tilt_gx_.load(std::memory_order_relaxed),
          tilt_gy_.load(std::memory_order_relaxed),
          dt_tick);
      const double sample_roll = std::atan2(ay_s, az_s);
      const double sample_pitch = std::atan2(-ax_s, std::hypot(ay_s, az_s));
      engine_.note_tilt_imu_ok(stamp_s, sample_pitch, sample_roll);
    }
  }
  const bool dyn_sim_clock = (clock_ != nullptr) && clock_->ros_time_is_active();
  const double dyn_eval_time_s =
      (!dyn_sim_clock && has_stamp && std::isfinite(stamp_s) && std::abs(now_s - stamp_s) > 10.0)
          ? stamp_s
          : now_s;
  if (costmap_ros_) {
    update_corridors_from_costmap(
        costmap_ros_->getCostmap(), engine_.state(), x_win_buf_, dyn_eval_time_s);
  } else if (enable_dynamic_obstacle_feed_) {
    update_corridors_from_costmap(nullptr, engine_.state(), x_win_buf_, dyn_eval_time_s);
  }
  if (shape_crossing_yield_reference_noalloc(
          engine_.state(), anchor_speed, x_win_buf_, u_win_buf_, costmap_ros_ != nullptr) &&
      costmap_ros_) {
    update_corridors_from_costmap(
        costmap_ros_->getCostmap(), engine_.state(), x_win_buf_, dyn_eval_time_s);
  }
  engine_.set_reference_window(x_win_buf_, u_win_buf_);

  // Non-SIL engineering note: SafetyHeartbeat is advisory and does not replace a hardware interlock.
  const StepOutput out = engine_.step(now_s);
  last_health_state_ = out.health.state;
  last_solver_status_ = out.health.solver_status;
  tick_solve_ms = out.health.solve_ms;
  tick_solver_status = static_cast<std::int32_t>(out.health.solver_status);
  tick_fallback_used = out.health.fallback_used;

  const double pre_pub_tick_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tick_start).count();
  publish_health_noalloc(out.health, has_jitter_dt, jitter_dt_ms, pre_pub_tick_ms);

  InputVec u_applied = out.command;
  const bool watchdog_or_stop =
      (out.health.state != HealthState::OK && out.health.state != HealthState::SHIFTED_FALLBACK) ||
      out.health.goal_latched;
  const bool nominal_tick = (out.health.state == HealthState::OK) && !out.health.goal_latched;
  if constexpr (kIsAccelInputDiffDrive && kNx >= 5 && kNu >= 2) {
    if (watchdog_or_stop) {
      prev_cmd_ = safe_stop_command();
      prev_vel_cmd_[0] = 0.0;
      prev_vel_cmd_[1] = 0.0;
      reset_sgf_history(prev_cmd_);
      engine_.set_applied_control(prev_cmd_);
      StateVec stop_aux = engine_.state();
      stop_aux[3] = 0.0;
      stop_aux[4] = 0.0;
      engine_.update_auxiliary_state(stop_aux);
      cmd.twist.linear.x = 0.0;
      cmd.twist.angular.z = 0.0;
      return;
    }
    if (enable_horizon_sgf_ && nominal_tick && sgf_nominal_ticks_ >= 2U) {
      const InputVec u_0 = engine_.predicted_control(0);
      const InputVec u_p1 = interp_predicted_control(engine_, dt_tick);
      const InputVec u_p2 = interp_predicted_control(engine_, 2.0 * dt_tick);
      const InputVec u_sgf = apply_horizon_sgf_5pt(u_hist_m2_, u_hist_m1_, u_0, u_p1, u_p2);
      if (all_finite_input(u_sgf)) {
        u_applied = u_sgf;
      }
    }
    for (std::size_t i = 0; i < kNu; ++i) {
      u_applied[i] = std::clamp(u_applied[i], live_u_min_[i], live_u_max_[i]);
    }
    if (nominal_tick) {
      u_hist_m2_ = u_hist_m1_;
      u_hist_m1_ = u_applied;
      if (sgf_nominal_ticks_ < 2U) {
        ++sgf_nominal_ticks_;
      }
    } else {
      reset_sgf_history(u_applied);
    }
    prev_cmd_ = u_applied;
    engine_.set_applied_control(u_applied);

    double v_cmd = 0.0;
    double w_cmd = 0.0;
    if (out.has_prediction && nominal_tick && !enable_horizon_sgf_ &&
        std::isfinite(out.prediction[1][3]) && std::isfinite(out.prediction[1][4]) &&
        std::abs(dt_tick - kDt) <= 0.15 * kDt) {
      v_cmd = out.prediction[1][3];
      w_cmd = out.prediction[1][4];
    } else {
      const StateVec& st_now = engine_.state();
      v_cmd = st_now[3] + u_applied[0] * dt_tick;
      w_cmd = st_now[4] + u_applied[1] * dt_tick;
    }
    v_cmd = std::clamp(v_cmd, live_x_min_[3], live_x_max_[3]);
    w_cmd = std::clamp(w_cmd, live_x_min_[4], live_x_max_[4]);
    const double max_dv_nom = max_lin_accel_ * std::max(kDt, 1.0e-3) * cmd_slew_scale_;
    const double max_dw_nom = max_ang_accel_ * std::max(kDt, 1.0e-3) * cmd_slew_scale_;
    v_cmd = std::clamp(v_cmd, prev_vel_cmd_[0] - max_dv_nom, prev_vel_cmd_[0] + max_dv_nom);
    w_cmd = std::clamp(w_cmd, prev_vel_cmd_[1] - max_dw_nom, prev_vel_cmd_[1] + max_dw_nom);
    v_cmd = std::clamp(v_cmd, live_x_min_[3], live_x_max_[3]);
    w_cmd = std::clamp(w_cmd, live_x_min_[4], live_x_max_[4]);
    prev_vel_cmd_[0] = v_cmd;
    prev_vel_cmd_[1] = w_cmd;
    cmd.twist.linear.x = v_cmd;
    cmd.twist.angular.z = w_cmd;
    return;
  } else if constexpr (kIsOmniMecanum && kNx >= 6 && kNu >= 3) {
    if (watchdog_or_stop) {
      prev_cmd_ = safe_stop_command();
      prev_omni_vel_cmd_ = {0.0, 0.0, 0.0};
      reset_sgf_history(prev_cmd_);
      engine_.set_applied_control(prev_cmd_);
      StateVec stop_aux = engine_.state();
      stop_aux[3] = 0.0;
      stop_aux[4] = 0.0;
      stop_aux[5] = 0.0;
      engine_.update_auxiliary_state(stop_aux);
      cmd.twist.linear.x = 0.0;
      cmd.twist.linear.y = 0.0;
      cmd.twist.angular.z = 0.0;
      return;
    }
    if (enable_horizon_sgf_ && nominal_tick && sgf_nominal_ticks_ >= 2U) {
      const InputVec u_0 = engine_.predicted_control(0);
      const InputVec u_p1 = interp_predicted_control(engine_, dt_tick);
      const InputVec u_p2 = interp_predicted_control(engine_, 2.0 * dt_tick);
      const InputVec u_sgf = apply_horizon_sgf_5pt(u_hist_m2_, u_hist_m1_, u_0, u_p1, u_p2);
      if (all_finite_input(u_sgf)) {
        u_applied = u_sgf;
      }
    }
    for (std::size_t i = 0; i < kNu; ++i) {
      u_applied[i] = std::clamp(u_applied[i], live_u_min_[i], live_u_max_[i]);
    }
    if (nominal_tick) {
      u_hist_m2_ = u_hist_m1_;
      u_hist_m1_ = u_applied;
      if (sgf_nominal_ticks_ < 2U) {
        ++sgf_nominal_ticks_;
      }
    } else {
      reset_sgf_history(u_applied);
    }
    prev_cmd_ = u_applied;
    engine_.set_applied_control(u_applied);
    double vx_cmd = 0.0;
    double vy_cmd = 0.0;
    double w_cmd = 0.0;
    if (out.has_prediction && nominal_tick && !enable_horizon_sgf_ &&
        std::isfinite(out.prediction[1][3]) && std::isfinite(out.prediction[1][4]) &&
        std::isfinite(out.prediction[1][5]) && std::abs(dt_tick - kDt) <= 0.15 * kDt) {
      vx_cmd = out.prediction[1][3];
      vy_cmd = out.prediction[1][4];
      w_cmd = out.prediction[1][5];
    } else {
      const StateVec& st_now = engine_.state();
      vx_cmd = st_now[3] + u_applied[0] * dt_tick;
      vy_cmd = st_now[4] + u_applied[1] * dt_tick;
      w_cmd = st_now[5] + u_applied[2] * dt_tick;
    }
    const double max_dv = max_lin_accel_ * dt_tick * cmd_slew_scale_;
    const double max_dw = max_ang_accel_ * dt_tick * cmd_slew_scale_;
    vx_cmd = std::clamp(vx_cmd, prev_omni_vel_cmd_[0] - max_dv, prev_omni_vel_cmd_[0] + max_dv);
    vy_cmd = std::clamp(vy_cmd, prev_omni_vel_cmd_[1] - max_dv, prev_omni_vel_cmd_[1] + max_dv);
    w_cmd = std::clamp(w_cmd, prev_omni_vel_cmd_[2] - max_dw, prev_omni_vel_cmd_[2] + max_dw);
    vx_cmd = std::clamp(vx_cmd, live_x_min_[3], live_x_max_[3]);
    vy_cmd = std::clamp(vy_cmd, live_x_min_[4], live_x_max_[4]);
    w_cmd = std::clamp(w_cmd, live_x_min_[5], live_x_max_[5]);
    prev_omni_vel_cmd_ = {vx_cmd, vy_cmd, w_cmd};
    cmd.twist.linear.x = vx_cmd;
    cmd.twist.linear.y = vy_cmd;
    cmd.twist.angular.z = w_cmd;
    return;
  } else {
    if (watchdog_or_stop) {
      prev_cmd_ = u_applied;
      reset_sgf_history(u_applied);
      engine_.set_applied_control(u_applied);
    } else if constexpr (!kHoverSafe) {
      if (enable_horizon_sgf_ && nominal_tick && sgf_nominal_ticks_ >= 2U) {
        const InputVec u_0 = engine_.predicted_control(0);
        const InputVec u_p1 = interp_predicted_control(engine_, dt_tick);
        const InputVec u_p2 = interp_predicted_control(engine_, 2.0 * dt_tick);
        const InputVec u_sgf = apply_horizon_sgf_5pt(u_hist_m2_, u_hist_m1_, u_0, u_p1, u_p2);
        if (all_finite_input(u_sgf)) {
          u_applied = u_sgf;
        }
      }
      for (std::size_t i = 0; i < kNu; ++i) {
        u_applied[i] = std::clamp(u_applied[i], live_u_min_[i], live_u_max_[i]);
      }
      if constexpr (kNu >= 1) {
        const double max_dv = max_lin_accel_ * dt_tick * cmd_slew_scale_;
        u_applied[0] = std::clamp(u_applied[0], prev_cmd_[0] - max_dv, prev_cmd_[0] + max_dv);
        u_applied[0] = std::clamp(u_applied[0], live_u_min_[0], live_u_max_[0]);
      }
      if constexpr (kNu >= 2) {
        const double max_dw = max_ang_accel_ * dt_tick * cmd_slew_scale_;
        u_applied[1] = std::clamp(u_applied[1], prev_cmd_[1] - max_dw, prev_cmd_[1] + max_dw);
        u_applied[1] = std::clamp(u_applied[1], live_u_min_[1], live_u_max_[1]);
      }
      if (nominal_tick) {
        u_hist_m2_ = u_hist_m1_;
        u_hist_m1_ = u_applied;
        if (sgf_nominal_ticks_ < 2U) {
          ++sgf_nominal_ticks_;
        }
      } else {
        reset_sgf_history(u_applied);
      }
      prev_cmd_ = u_applied;
      engine_.set_applied_control(u_applied);
    } else {
      (void)dt_tick;
      prev_cmd_ = u_applied;
      reset_sgf_history(u_applied);
      engine_.set_applied_control(u_applied);
    }
  }

  if constexpr (kHoverSafe && kNu >= 3) {
    cmd.twist.angular.x = u_applied[0];
    cmd.twist.angular.y = u_applied[1];
    cmd.twist.linear.z = u_applied[2];
  } else {
    if constexpr (kNu >= 1) cmd.twist.linear.x = u_applied[0];
    if constexpr (kNu >= 2) {
      last_delta_cmd_ = u_applied[1];
      cmd.twist.angular.z = ackermann_angular_z(
          (kNu >= 1) ? u_applied[0] : 0.0, u_applied[1], ackermann_twist_mode_);
    }
  }
}

}  // namespace autotunempc

PLUGINLIB_EXPORT_CLASS(autotunempc::MpcNav2Controller, nav2_core::Controller)
