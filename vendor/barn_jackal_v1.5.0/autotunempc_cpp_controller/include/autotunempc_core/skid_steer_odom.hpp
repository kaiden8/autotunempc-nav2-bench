// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_SKID_STEER_ODOM_HPP_
#define AUTOTUNEMPC_CORE_SKID_STEER_ODOM_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "autotunempc_core/field_guards.hpp"
#include "autotunempc_core/types.hpp"

namespace autotunempc {

struct SkidSteerOdomConfig {
  double track_width_m{0.42};
  double slip{kLateralSlip};
  double track_width_factor{kTrackWidthFactor};
  double roc_delta_chi{kRocDeltaChi};
  double roc_transition_radius_m{kRocTransitionRadiusM};
  double roc_delta_x_icr{kRocDeltaXIcr};
  double longitudinal_scale{1.0};
  double turn_slip_kv{0.0};
  double max_slip_denom{2.0};
  double gravity_ref_mps2{9.81};
  bool auto_calibrate_g_ref{true};
  double intra_side_diff_thresh_mps{0.25};
  double huber_sigma_mps{0.20};
  double bump_thresh_mps2{2.5};
  double bump_scale_mps2{2.0};
  double base_var_vx{0.0025};
  double max_var_vx{25.0};
  double base_var_vy{0.0050};
  double base_var_wz{0.0010};
  double dual_slip_decay_tau_s{1.5};
  double gyro_bias_lpf_alpha{0.01};
};

struct SkidSteerOdomOutput {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double vx{0.0};
  double vy{0.0};
  double omega_z{0.0};
  double cov_vx{0.0025};
  double cov_vy{0.0050};
  double cov_wz{0.0010};
  double cov_x{0.05};
  double cov_y{0.05};
  double cov_yaw{0.02};
  bool left_wheel_unloaded{false};
  bool right_wheel_unloaded{false};
  bool left_slip{false};
  bool right_slip{false};
  bool dual_slip{false};
  bool bump_detected{false};
  double gyro_bias_z{0.0};
  double b_eff{0.42};
  double g_ref_mps2{9.81};
  double slip_denom{1.0};
  double vx_left_est{0.0};
  double vx_right_est{0.0};
  double weight_left{0.5};
  double weight_right{0.5};
};

inline bool quat_to_rotation_matrix(
    double qx_raw,
    double qy_raw,
    double qz_raw,
    double qw_raw,
    std::array<double, 9>& rot_out,
    std::array<double, 4>& quat_norm_out) noexcept {
  const double qn = std::sqrt(
      qx_raw * qx_raw + qy_raw * qy_raw + qz_raw * qz_raw + qw_raw * qw_raw);
  if (!std::isfinite(qn) || qn < 1.0e-9) {
    return false;
  }
  const double qx = qx_raw / qn;
  const double qy = qy_raw / qn;
  const double qz = qz_raw / qn;
  const double qw = qw_raw / qn;
  rot_out = {
      1.0 - 2.0 * (qy * qy + qz * qz),
      2.0 * (qx * qy - qz * qw),
      2.0 * (qx * qz + qy * qw),
      2.0 * (qx * qy + qz * qw),
      1.0 - 2.0 * (qx * qx + qz * qz),
      2.0 * (qy * qz - qx * qw),
      2.0 * (qx * qz - qy * qw),
      2.0 * (qy * qz + qx * qw),
      1.0 - 2.0 * (qx * qx + qy * qy)};
  quat_norm_out = {qx, qy, qz, qw};
  return true;
}

inline void apply_rotation_matrix(
    const std::array<double, 9>& R,
    double x_in,
    double y_in,
    double z_in,
    double& x_out,
    double& y_out,
    double& z_out) noexcept {
  x_out = R[0] * x_in + R[1] * y_in + R[2] * z_in;
  y_out = R[3] * x_in + R[4] * y_in + R[5] * z_in;
  z_out = R[6] * x_in + R[7] * y_in + R[8] * z_in;
}

inline bool imu_sample_is_stale(double now_s, double last_imu_stamp_s, double imu_timeout_s) noexcept {
  if (!std::isfinite(now_s) || !std::isfinite(last_imu_stamp_s) || !std::isfinite(imu_timeout_s) ||
      imu_timeout_s <= 0.0) {
    return true;
  }
  return (now_s - last_imu_stamp_s) > imu_timeout_s;
}

inline double wheel_differential_yaw_rate(
    double v_left_mps,
    double v_right_mps,
    double track_width_m) noexcept {
  const double width = (std::isfinite(track_width_m) && track_width_m > 0.05) ? track_width_m : 0.42;
  if (!std::isfinite(v_left_mps) || !std::isfinite(v_right_mps)) {
    return 0.0;
  }
  return (v_right_mps - v_left_mps) / width;
}

// Zero-allocation, slip- and bump-resilient skid-steer odometry estimator (REP-103:
// +X forward, +Y left, +Z up, CCW +omega_z).
// - Never derives yaw rate from geometric (v_R - v_L) / B; uses stationary-bias-compensated IMU omega_z.
// - Detects 4-wheel intra-side unloading (single wheel bump spin/stall) before side fusion.
// - Computes independent side longitudinal estimates v_x_L = v_L + 0.5*B_eff*w, v_x_R = v_R - 0.5*B_eff*w
//   and scores both against a strictly 1-step IMU velocity prediction (no open-loop slope runaway!)
//   plus vertical bump shock |a_z - g|, outputting dynamically slip-inflated covariance for robot_localization.
class SkidSteerOdomEstimator {
 public:
  SkidSteerOdomEstimator() noexcept = default;

  void configure(const SkidSteerOdomConfig& cfg) noexcept {
    cfg_ = cfg;
    cfg_.track_width_m = std::max(0.05, std::isfinite(cfg.track_width_m) ? cfg.track_width_m : 0.42);
    cfg_.track_width_factor = std::clamp(
        std::isfinite(cfg.track_width_factor) ? cfg.track_width_factor : 1.0, 0.5, 8.0);
    cfg_.roc_delta_chi = std::clamp(
        std::isfinite(cfg.roc_delta_chi) ? cfg.roc_delta_chi : 0.0, -1.0, 3.0);
    cfg_.roc_transition_radius_m = std::clamp(
        std::isfinite(cfg.roc_transition_radius_m) ? cfg.roc_transition_radius_m : 1.5, 0.1, 20.0);
    cfg_.longitudinal_scale = std::clamp(
        std::isfinite(cfg.longitudinal_scale) ? cfg.longitudinal_scale : 1.0, 0.5, 1.5);
    cfg_.turn_slip_kv = std::clamp(
        std::isfinite(cfg.turn_slip_kv) ? cfg.turn_slip_kv : 0.0, 0.0, 5.0);
    cfg_.max_slip_denom = std::clamp(
        std::isfinite(cfg.max_slip_denom) ? cfg.max_slip_denom : 2.0, 1.0, 10.0);
    cfg_.gravity_ref_mps2 = std::clamp(
        std::isfinite(cfg.gravity_ref_mps2) ? cfg.gravity_ref_mps2 : 9.81, 8.0, 12.5);
    cfg_.intra_side_diff_thresh_mps = std::max(0.05, cfg.intra_side_diff_thresh_mps);
    cfg_.huber_sigma_mps = std::max(0.02, cfg.huber_sigma_mps);
    cfg_.bump_thresh_mps2 = std::max(0.25, cfg.bump_thresh_mps2);
    cfg_.bump_scale_mps2 = std::max(0.25, cfg.bump_scale_mps2);
    cfg_.base_var_vx = std::max(1.0e-6, cfg.base_var_vx);
    cfg_.max_var_vx = std::max(cfg_.base_var_vx, cfg.max_var_vx);
    cfg_.base_var_vy = std::max(1.0e-6, cfg.base_var_vy);
    cfg_.base_var_wz = std::max(1.0e-6, cfg.base_var_wz);
    cfg_.dual_slip_decay_tau_s = std::max(0.1, cfg.dual_slip_decay_tau_s);
    cfg_.gyro_bias_lpf_alpha = std::clamp(cfg.gyro_bias_lpf_alpha, 1.0e-4, 0.25);
    reset();
  }

  void reset(double x0 = 0.0, double y0 = 0.0, double yaw0 = 0.0) noexcept {
    x_ = std::isfinite(x0) ? x0 : 0.0;
    y_ = std::isfinite(y0) ? y0 : 0.0;
    yaw_ = std::isfinite(yaw0) ? wrap_angle(yaw0) : 0.0;
    vx_ = 0.0;
    vy_ = 0.0;
    wz_ = 0.0;
    gyro_bias_z_ = 0.0;
    g_ref_ = cfg_.gravity_ref_mps2;
    g_ref_sum_ = 0.0;
    g_ref_count_ = 0;
    g_ref_locked_ = !cfg_.auto_calibrate_g_ref;
    seeded_ = false;
    last_out_ = SkidSteerOdomOutput{};
    last_out_.x = x_;
    last_out_.y = y_;
    last_out_.yaw = yaw_;
    last_out_.cov_vx = cfg_.base_var_vx;
    last_out_.cov_vy = cfg_.base_var_vy;
    last_out_.cov_wz = cfg_.base_var_wz;
    last_out_.cov_x = 0.05;
    last_out_.cov_y = 0.05;
    last_out_.cov_yaw = 0.02;
    pose_var_x_ = 0.05;
    pose_var_y_ = 0.05;
    pose_var_yaw_ = 0.02;
    gyro_bias_samples_ = 0;
    gyro_bias_ready_ = false;
    last_out_.b_eff = cfg_.track_width_m * cfg_.track_width_factor;
    last_out_.g_ref_mps2 = g_ref_;
    last_out_.slip_denom = 1.0;
  }

  void set_gravity_ref(double g_ref_mps2) noexcept {
    if (std::isfinite(g_ref_mps2)) {
      g_ref_ = std::clamp(g_ref_mps2, 8.0, 12.5);
      g_ref_locked_ = true;
    }
  }

  double gravity_ref() const noexcept { return g_ref_; }

  double slip_denom_for_omega(double wz) const noexcept {
    const double w = std::isfinite(wz) ? wz : 0.0;
    return std::min(1.0 + cfg_.turn_slip_kv * w * w, cfg_.max_slip_denom);
  }

  SkidSteerOdomOutput update_2side(
      double v_left,
      double v_right,
      double omega_imu,
      double ax,
      double ay,
      double az,
      double dt_s,
      double alpha_terrain = 1.0) noexcept {
    return update_4wheel(v_left, v_left, v_right, v_right, omega_imu, ax, ay, az, dt_s, alpha_terrain, true);
  }

  SkidSteerOdomOutput update_4wheel(
      double v_fl,
      double v_rl,
      double v_fr,
      double v_rr,
      double omega_imu,
      double ax,
      double ay,
      double az,
      double dt_s,
      double alpha_terrain = 1.0,
      bool imu_valid = true) noexcept {
    const double ay_safe = std::isfinite(ay) ? ay : 0.0;
    SkidSteerOdomOutput out = last_out_;
    if (!std::isfinite(v_fl) || !std::isfinite(v_rl) || !std::isfinite(v_fr) || !std::isfinite(v_rr) ||
        !std::isfinite(omega_imu) || !std::isfinite(ax) || !std::isfinite(az) ||
        !std::isfinite(dt_s) || !(dt_s > 1.0e-6) || dt_s > 0.5) {
      return out;
    }

    // 1. Stationary gravity reference g_ref auto-calibration (clamped [8.0, 12.5] m/s^2) and gyro bias compensation.
    const double max_w_speed = std::max(
        std::max(std::abs(v_fl), std::abs(v_rl)),
        std::max(std::abs(v_fr), std::abs(v_rr)));
    const double a_norm = std::sqrt(ax * ax + ay_safe * ay_safe + az * az);
    if (imu_valid && cfg_.auto_calibrate_g_ref && !g_ref_locked_) {
      if (max_w_speed < 0.02 && std::abs(omega_imu - gyro_bias_z_) < 0.15 &&
          std::isfinite(a_norm) && a_norm >= 6.0 && a_norm <= 15.0) {
        g_ref_sum_ += a_norm;
        ++g_ref_count_;
        g_ref_ = std::clamp(g_ref_sum_ / static_cast<double>(g_ref_count_), 8.0, 12.5);
        if (g_ref_count_ >= 50) {
          g_ref_locked_ = true;
        }
      } else if (max_w_speed >= 0.05 && g_ref_count_ >= 5) {
        g_ref_locked_ = true;
      }
    }
    const double az_dev = std::abs(az - g_ref_);
    const bool stationary = imu_valid && max_w_speed < 0.02 && az_dev < 0.5;
    const double bias_gate = gyro_bias_ready_ ? 0.05 : 0.25;
    if (imu_valid && stationary && std::isfinite(omega_imu) && std::abs(omega_imu) < 0.25 &&
        std::abs(omega_imu - gyro_bias_z_) < bias_gate) {
      gyro_bias_z_ = (1.0 - cfg_.gyro_bias_lpf_alpha) * gyro_bias_z_ + cfg_.gyro_bias_lpf_alpha * omega_imu;
      if (gyro_bias_samples_ < 1000) {
        ++gyro_bias_samples_;
      }
      if (gyro_bias_samples_ >= 25) {
        gyro_bias_ready_ = true;
      }
    }
    const double wz = imu_valid ? (omega_imu - gyro_bias_z_) : omega_imu;

    // 2. ROC effective track width B_eff, lateral ICR offset, and longitudinal straight + quadratic turn-slip gain.
    const double chi_eff = icr_effective_chi(
        vx_,
        wz,
        alpha_terrain,
        cfg_.track_width_factor,
        cfg_.roc_delta_chi,
        cfg_.roc_transition_radius_m);
    const double slip_eff = icr_effective_slip(
        vx_, wz, cfg_.slip, cfg_.roc_delta_x_icr, cfg_.roc_transition_radius_m);
    const double b_eff = cfg_.track_width_m * chi_eff;
    const double half_b = 0.5 * b_eff;
    const double slip_denom = slip_denom_for_omega(wz);
    const double long_gain = cfg_.longitudinal_scale / slip_denom;

    // 3. Strictly 1-step IMU longitudinal prediction for innovation gating ONLY (never free-integrated).
    const double ax_safe = std::clamp(ax, -8.0, 8.0);
    const double vx_imu_1step = seeded_ ? (vx_ + (ax_safe + vy_ * wz) * dt_s)
                                        : (0.25 * (v_fl + v_rl + v_fr + v_rr) * long_gain);

    // 4. 4-wheel intra-side unloading check (down-weight single-wheel bump spin or rock stall).
    const double diff_l = std::abs(v_fl - v_rl);
    const double diff_r = std::abs(v_fr - v_rr);
    const bool left_unloaded = diff_l > cfg_.intra_side_diff_thresh_mps;
    const bool right_unloaded = diff_r > cfg_.intra_side_diff_thresh_mps;

    auto fuse_pair = [&](double v_front, double v_rear, double side_sign, bool unloaded) noexcept -> double {
      if (!unloaded) {
        return 0.5 * (v_front + v_rear);
      }
      // REP-103: left (+1) -> v_x = (v_w + half_b*w) * long_gain; right (-1) -> v_x = (v_w - half_b*w) * long_gain
      const double e_f = ((v_front + side_sign * half_b * wz) * long_gain) - vx_imu_1step;
      const double e_r = ((v_rear + side_sign * half_b * wz) * long_gain) - vx_imu_1step;
      constexpr double kIntraSigma = 0.12;
      const double wf = 1.0 / (1.0 + (e_f * e_f) / (kIntraSigma * kIntraSigma));
      const double wr = 1.0 / (1.0 + (e_r * e_r) / (kIntraSigma * kIntraSigma));
      const double denom = wf + wr;
      if (denom > 1.0e-12) {
        return (wf * v_front + wr * v_rear) / denom;
      }
      return (std::abs(e_f) <= std::abs(e_r)) ? v_front : v_rear;
    };

    const double v_l_eff = fuse_pair(v_fl, v_rl, +1.0, left_unloaded);
    const double v_r_eff = fuse_pair(v_fr, v_rr, -1.0, right_unloaded);

    // 5. Independent left & right longitudinal velocity estimates (REP-103) with straight scale & quadratic turn slip.
    const double vx_l = (v_l_eff + half_b * wz) * long_gain;
    const double vx_r = (v_r_eff - half_b * wz) * long_gain;

    // 6. Vertical bump shock & Huber/Cauchy innovation scoring against 1-step IMU prediction.
    const double bump_excess = std::max(0.0, az_dev - cfg_.bump_thresh_mps2);
    const bool bump_detected = bump_excess > 0.0;
    const double bump_ratio = bump_excess / cfg_.bump_scale_mps2;
    const double w_bump = 1.0 / (1.0 + bump_ratio * bump_ratio);

    const double r_l = vx_l - vx_imu_1step;
    const double r_r = vx_r - vx_imu_1step;
    const double z_l = std::abs(r_l) / cfg_.huber_sigma_mps;
    const double z_r = std::abs(r_r) / cfg_.huber_sigma_mps;
    const double d_lr = std::abs(vx_l - vx_r);
    const double z_lr = d_lr / cfg_.huber_sigma_mps;

    // Smooth Huber-to-redescending IRLS side weights:
    // - Moderate discrepancy (e.g. post-slip recovery) pulls back smoothly.
    // - Large slip excursion (single-side mud spin / dual-side spin) is sharply rejected.
    auto side_weight = [&](double z_val) noexcept -> double {
      if (z_val <= 1.0) {
        return 1.0;
      }
      const double excess = z_val - 1.0;
      if (z_val <= 2.5) {
        return 1.0 / (1.0 + excess * excess);
      }
      return 1.0 / (1.0 + 4.0 * excess * excess * excess * excess);
    };
    const double w_l_raw = side_weight(z_l) * w_bump;
    const double w_r_raw = side_weight(z_r) * w_bump;

    const bool left_slip = (z_l > 1.75) || (z_lr > 1.75 && z_l > z_r + 0.5);
    const bool right_slip = (z_r > 1.75) || (z_lr > 1.75 && z_r > z_l + 0.5);
    const bool dual_slip = ((z_l > 2.25) && (z_r > 2.25)) || (bump_detected && w_bump < 0.35);

    // 7. Slope- & bias-safe velocity fusion:
    //    - When at least one side grips, trust the gripping side(s).
    //    - During prolonged dual-side slip / heavy bump, hold & gently damp prior vx_
    //      (NO open-loop a_x integration!) while aggressively inflating cov_vx for robot_localization.
    const double w_wheel = w_l_raw + w_r_raw;
    const double w_prior = dual_slip ? 0.85 : 0.05;
    const double decay = std::exp(-dt_s / cfg_.dual_slip_decay_tau_s);
    const double vx_prior = seeded_ ? (vx_ * decay) : (0.5 * (vx_l + vx_r));
    double vx_fused = vx_prior;
    if (w_wheel > 1.0e-6) {
      const double vx_wheel = (w_l_raw * vx_l + w_r_raw * vx_r) / w_wheel;
      const double wheel_trust = w_wheel / (w_wheel + w_prior);
      vx_fused = wheel_trust * vx_wheel + (1.0 - wheel_trust) * vx_prior;
    }
    const double vy_fused = slip_eff * wz;

    // 8. Dynamic slip- & bump-inflated twist covariance for robot_localization EKF.
    double var_mult = 1.0 + 1.5 * bump_ratio * bump_ratio;
    if (dual_slip) {
      const double z_min = std::min(z_l, z_r);
      const double z_avg = 0.5 * (z_l + z_r);
      var_mult += 80.0 + 40.0 * z_min * z_min + 25.0 * z_avg * z_avg + 30.0 * bump_ratio * bump_ratio;
    } else if (left_slip || right_slip) {
      const double z_good = std::min(z_l, z_r);
      var_mult += 2.0 + 2.0 * z_good * z_good + 0.5 * z_lr;
    }
    if (left_unloaded || right_unloaded) {
      var_mult += 1.5;
    }
    const double cov_vx = std::clamp(cfg_.base_var_vx * var_mult, cfg_.base_var_vx, cfg_.max_var_vx);
    const double cov_vy = std::clamp(
        cfg_.base_var_vy * (1.0 + 0.25 * (var_mult - 1.0)), cfg_.base_var_vy, cfg_.max_var_vx);
    const double cov_wz = cfg_.base_var_wz * (1.0 + 0.5 * bump_ratio * bump_ratio);

    // 9. Midpoint RK2 pose integration in REP-103.
    const double yaw_mid = yaw_ + 0.5 * wz * dt_s;
    const double c = std::cos(yaw_mid);
    const double s = std::sin(yaw_mid);
    x_ += (vx_fused * c - vy_fused * s) * dt_s;
    y_ += (vx_fused * s + vy_fused * c) * dt_s;
    yaw_ = wrap_angle(yaw_ + wz * dt_s);
    vx_ = vx_fused;
    vy_ = vy_fused;
    wz_ = wz;
    seeded_ = true;

    const double dist = std::hypot(vx_fused, vy_fused) * dt_s;
    pose_var_x_ = std::min(25.0, pose_var_x_ + 0.02 * dist + cov_vx * dt_s * dt_s);
    pose_var_y_ = std::min(25.0, pose_var_y_ + 0.02 * dist + cov_vy * dt_s * dt_s);
    pose_var_yaw_ = std::min(4.0, pose_var_yaw_ + 0.01 * std::abs(wz) * dt_s + cov_wz * dt_s * dt_s);

    out.x = x_;
    out.y = y_;
    out.yaw = yaw_;
    out.vx = vx_;
    out.vy = vy_;
    out.omega_z = wz_;
    out.cov_vx = cov_vx;
    out.cov_vy = cov_vy;
    out.cov_wz = cov_wz;
    out.cov_x = pose_var_x_;
    out.cov_y = pose_var_y_;
    out.cov_yaw = pose_var_yaw_;
    out.left_wheel_unloaded = left_unloaded;
    out.right_wheel_unloaded = right_unloaded;
    out.left_slip = left_slip;
    out.right_slip = right_slip;
    out.dual_slip = dual_slip;
    out.bump_detected = bump_detected;
    out.gyro_bias_z = gyro_bias_z_;
    out.b_eff = b_eff;
    out.g_ref_mps2 = g_ref_;
    out.slip_denom = slip_denom;
    out.vx_left_est = vx_l;
    out.vx_right_est = vx_r;
    const double w_tot = w_l_raw + w_r_raw;
    out.weight_left = (w_tot > 1.0e-12) ? (w_l_raw / w_tot) : 0.0;
    out.weight_right = (w_tot > 1.0e-12) ? (w_r_raw / w_tot) : 0.0;
    last_out_ = out;
    return out;
  }

  const SkidSteerOdomOutput& last_output() const noexcept { return last_out_; }
  double gyro_bias_z() const noexcept { return gyro_bias_z_; }
  bool gyro_bias_ready() const noexcept { return gyro_bias_ready_; }

 private:
  SkidSteerOdomConfig cfg_{};
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  double vx_{0.0};
  double vy_{0.0};
  double wz_{0.0};
  double gyro_bias_z_{0.0};
  double g_ref_{9.81};
  double g_ref_sum_{0.0};
  int g_ref_count_{0};
  bool g_ref_locked_{false};
  bool seeded_{false};
  bool gyro_bias_ready_{false};
  int gyro_bias_samples_{0};
  double pose_var_x_{0.05};
  double pose_var_y_{0.05};
  double pose_var_yaw_{0.02};
  SkidSteerOdomOutput last_out_{};
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_SKID_STEER_ODOM_HPP_
