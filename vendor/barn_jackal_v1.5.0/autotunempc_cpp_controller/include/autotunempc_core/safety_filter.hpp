// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_CORE_SAFETY_FILTER_HPP_
#define AUTOTUNEMPC_CORE_SAFETY_FILTER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "autotunempc_core/types.hpp"

namespace autotunempc {

inline constexpr std::size_t kMaxCbfObstacles = 8;
inline constexpr std::size_t kMaxCbfLines = kMaxCbfObstacles + 4;
inline constexpr std::size_t kMaxAciWindow = 40;

struct CbfObstacle {
  double cx{0.0};
  double cy{0.0};
  double radius{0.25};
  double vx{0.0};
  double vy{0.0};
  bool active{false};
};

struct CbfResult {
  std::array<double, 2> u_safe{0.0, 0.0};
  double min_barrier{1.0e9};
  double min_clearance_m{1.0e9};
  double slack{0.0};
  bool intervened{false};
  bool feasible{true};
};

// Header-only, zero-heap exact 2D active-set slack-QP Composite-CBF filter for planar
// differential-drive / skid-steer / unicycle robots.
// - Stage 1 solves the exact 2D active-set QP (delta == 0) over <= 12 lines (<= 66 2x2 solves).
// - Stage 2 (when conflicting obstacles + actuator box make the hard intersection empty)
//   solves the exact minimum-violation 2D+slack epigraph relaxation over [v, w, delta]
//   with braking priority (preferring v_brake = clamp(0, v_min, v_max)) so commands remain
//   finite, deterministic, and non-oscillating.
struct CompositeCbfFilter {
  std::array<double, 2> u_min{0.0, -1.9};
  std::array<double, 2> u_max{0.5, 1.9};
  std::array<double, 2> weights{4.0, 1.0};
  double gamma{1.8};
  double lookahead_m{0.08};
  double slip{0.0};
  double track_width_factor{1.0};
  double y_icr_bias{0.0};
  double slack_weight{1.0e4};
  double brake_priority_weight{20.0};
  double hull_half_len_m{0.0};
  double hull_half_wid_m{0.0};

  bool has_oriented_hull() const noexcept {
    return std::isfinite(hull_half_len_m) && hull_half_len_m > 0.0 &&
           std::isfinite(hull_half_wid_m) && hull_half_wid_m > 0.0;
  }

  double oriented_hull_radius(double th, double nx, double ny) const noexcept {
    if (!has_oriented_hull() || !std::isfinite(th) || !std::isfinite(nx) || !std::isfinite(ny)) {
      return 0.0;
    }
    const double ct = std::cos(th);
    const double st = std::sin(th);
    return hull_half_len_m * std::abs(nx * ct + ny * st) +
           hull_half_wid_m * std::abs(-nx * st + ny * ct);
  }

  CbfResult filter(
      double x,
      double y,
      double th,
      const std::array<double, 2>& u_nom,
      const std::array<CbfObstacle, kMaxCbfObstacles>& obs,
      std::size_t n_obs,
      double extra_margin_m = 0.0) const noexcept {
    CbfResult res{};
    const double v_lo = u_min[0];
    const double v_hi = (u_max[0] >= u_min[0]) ? u_max[0] : u_min[0];
    const double w_lo = u_min[1];
    const double w_hi = (u_max[1] >= u_min[1]) ? u_max[1] : u_min[1];

    std::array<double, 2> u0{
        std::isfinite(u_nom[0]) ? std::clamp(u_nom[0], v_lo, v_hi) : std::clamp(0.0, v_lo, v_hi),
        std::isfinite(u_nom[1]) ? std::clamp(u_nom[1], w_lo, w_hi) : std::clamp(0.0, w_lo, w_hi)};
    res.u_safe = u0;

    const std::size_t obs_count = std::min(n_obs, kMaxCbfObstacles);
    if (obs_count == 0U || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(th)) {
      return res;
    }

    const double c = std::cos(th);
    const double s = std::sin(th);
    const double ell = std::max(0.02, lookahead_m);
    const double eff_gamma = std::max(0.05, gamma);
    const double px = x + ell * c;
    const double py = y + ell * s;
    const double eff_arm = ell + slip;
    const double inv_chi = 1.0 / std::max(0.25, track_width_factor);
    const double j00 = c;
    const double j01 = (y_icr_bias * c - eff_arm * s) * inv_chi;
    const double j10 = s;
    const double j11 = (y_icr_bias * s + eff_arm * c) * inv_chi;

    std::array<Halfspace, kMaxCbfObstacles> hs{};
    std::size_t m = 0U;
    double min_h = 1.0e9;
    double min_clr = 1.0e9;
    const double margin = (std::isfinite(extra_margin_m) && extra_margin_m > 0.0) ? extra_margin_m : 0.0;
    const bool use_rect_hull = has_oriented_hull();

    for (std::size_t i = 0; i < obs_count; ++i) {
      const auto& o = obs[i];
      if (!o.active || !std::isfinite(o.cx) || !std::isfinite(o.cy) || !std::isfinite(o.radius)) {
        continue;
      }
      const double ovx = std::isfinite(o.vx) ? o.vx : 0.0;
      const double ovy = std::isfinite(o.vy) ? o.vy : 0.0;
      const double dx = px - o.cx;
      const double dy = py - o.cy;
      const double dist = std::hypot(dx, dy);
      const double rx_o = x - o.cx;
      const double ry_o = y - o.cy;
      const double center_dist = std::hypot(rx_o, ry_o);
      double r_hull = 0.0;
      if (use_rect_hull) {
        double nx_o = c;
        double ny_o = s;
        if (center_dist > 1.0e-9) {
          nx_o = rx_o / center_dist;
          ny_o = ry_o / center_dist;
        } else if (dist > 1.0e-9) {
          nx_o = dx / dist;
          ny_o = dy / dist;
        }
        r_hull = oriented_hull_radius(th, nx_o, ny_o);
      }
      const double r_base = std::max(0.01, o.radius + r_hull + margin);
      const double r_eff = r_base + ell;
      const double base_clr = center_dist - r_base;
      if (base_clr < min_clr) {
        min_clr = base_clr;
      }
      const double h = dist * dist - r_eff * r_eff;
      if (h < min_h) {
        min_h = h;
      }
      if (dist > r_eff + 1.25) {
        continue;
      }
      const double a0 = 2.0 * (j00 * dx + j10 * dy);
      const double a1 = 2.0 * (j01 * dx + j11 * dy);
      const double rhs = 2.0 * (dx * ovx + dy * ovy) - eff_gamma * h;
      if (std::hypot(a0, a1) > 1.0e-9 && m < kMaxCbfObstacles) {
        hs[m++] = Halfspace{a0, a1, rhs};
      }
    }

    res.min_barrier = min_h;
    res.min_clearance_m = min_clr;
    if (m == 0U) {
      return res;
    }

    // Fast path: nominal command already satisfies all active CBF halfspaces.
    bool nom_ok = true;
    for (std::size_t i = 0; i < m; ++i) {
      if (hs[i].a0 * u0[0] + hs[i].a1 * u0[1] < hs[i].b - 1.0e-9) {
        nom_ok = false;
        break;
      }
    }
    if (nom_ok) {
      return res;
    }

    // Stage 1: exact 2D active-set QP (delta == 0).
    std::array<double, 2> u_exact{};
    if (solve_exact_feasible_qp(u0, hs, m, v_lo, v_hi, w_lo, w_hi, u_exact)) {
      res.u_safe = u_exact;
      res.feasible = true;
      res.slack = 0.0;
      res.intervened = std::hypot(u_exact[0] - u0[0], u_exact[1] - u0[1]) > 1.0e-5;
      return res;
    }

    // Stage 2: empty hard intersection -> exact minimum-violation slack-QP with braking priority.
    std::array<double, 2> u_slack{};
    double slack_val = 0.0;
    solve_infeasible_slack_qp(u0, hs, m, v_lo, v_hi, w_lo, w_hi, u_slack, slack_val);
    res.u_safe = u_slack;
    res.feasible = false;
    res.slack = slack_val;
    res.intervened = std::hypot(u_slack[0] - u0[0], u_slack[1] - u0[1]) > 1.0e-5;
    return res;
  }

 private:
  struct Halfspace {
    double a0{0.0};
    double a1{0.0};
    double b{0.0};
  };

  bool solve_exact_feasible_qp(
      const std::array<double, 2>& u0,
      const std::array<Halfspace, kMaxCbfObstacles>& hs,
      std::size_t m,
      double v_lo,
      double v_hi,
      double w_lo,
      double w_hi,
      std::array<double, 2>& u_out) const noexcept {
    const double w0 = std::max(1.0e-4, weights[0]);
    const double w1 = std::max(1.0e-4, weights[1]);
    const double w0_sqrt = std::sqrt(w0);
    const double w1_sqrt = std::sqrt(w1);
    const double w0_inv = 1.0 / w0_sqrt;
    const double w1_inv = 1.0 / w1_sqrt;

    const double z0x = w0_sqrt * u0[0];
    const double z0y = w1_sqrt * u0[1];
    const double z_min0 = w0_sqrt * v_lo;
    const double z_max0 = w0_sqrt * v_hi;
    const double z_min1 = w1_sqrt * w_lo;
    const double z_max1 = w1_sqrt * w_hi;

    std::array<Halfspace, kMaxCbfLines> lines{};
    std::size_t n_lines = 0U;
    for (std::size_t i = 0; i < m; ++i) {
      lines[n_lines++] = Halfspace{hs[i].a0 * w0_inv, hs[i].a1 * w1_inv, hs[i].b};
    }
    lines[n_lines++] = Halfspace{1.0, 0.0, z_min0};
    lines[n_lines++] = Halfspace{-1.0, 0.0, -z_max0};
    lines[n_lines++] = Halfspace{0.0, 1.0, z_min1};
    lines[n_lines++] = Halfspace{0.0, -1.0, -z_max1};

    constexpr double kTol = 1.0e-7;
    double best_cost = std::numeric_limits<double>::infinity();
    bool found = false;
    double best_zx = z0x;
    double best_zy = z0y;

    auto consider = [&](double zx, double zy) noexcept {
      if (!std::isfinite(zx) || !std::isfinite(zy)) {
        return;
      }
      if (zx < z_min0 - kTol || zx > z_max0 + kTol || zy < z_min1 - kTol || zy > z_max1 + kTol) {
        return;
      }
      for (std::size_t i = 0; i < m; ++i) {
        if (lines[i].a0 * zx + lines[i].a1 * zy < lines[i].b - kTol) {
          return;
        }
      }
      const double dz0 = zx - z0x;
      const double dz1 = zy - z0y;
      const double cost = dz0 * dz0 + dz1 * dz1;
      if (cost < best_cost) {
        best_cost = cost;
        best_zx = zx;
        best_zy = zy;
        found = true;
      }
    };

    // 1-active constraint candidates: orthogonal projections of z0 onto each line.
    for (std::size_t i = 0; i < n_lines; ++i) {
      const double denom = lines[i].a0 * lines[i].a0 + lines[i].a1 * lines[i].a1;
      if (denom <= 1.0e-14) {
        continue;
      }
      const double step = (lines[i].b - (lines[i].a0 * z0x + lines[i].a1 * z0y)) / denom;
      consider(z0x + step * lines[i].a0, z0y + step * lines[i].a1);
    }

    // 2-active constraint candidates: exact pairwise line intersections.
    for (std::size_t i = 0; i < n_lines; ++i) {
      for (std::size_t j = i + 1U; j < n_lines; ++j) {
        const double det = lines[i].a0 * lines[j].a1 - lines[i].a1 * lines[j].a0;
        if (std::abs(det) <= 1.0e-12) {
          continue;
        }
        const double zx = (lines[i].b * lines[j].a1 - lines[i].a1 * lines[j].b) / det;
        const double zy = (lines[i].a0 * lines[j].b - lines[i].b * lines[j].a0) / det;
        consider(zx, zy);
      }
    }

    if (!found) {
      return false;
    }
    u_out[0] = std::clamp(best_zx * w0_inv, v_lo, v_hi);
    u_out[1] = std::clamp(best_zy * w1_inv, w_lo, w_hi);
    return true;
  }

  void solve_infeasible_slack_qp(
      const std::array<double, 2>& u0,
      const std::array<Halfspace, kMaxCbfObstacles>& hs,
      std::size_t m,
      double v_lo,
      double v_hi,
      double w_lo,
      double w_hi,
      std::array<double, 2>& u_out,
      double& slack_out) const noexcept {
    constexpr std::size_t kMaxCand = 256;
    std::array<std::array<double, 2>, kMaxCand> cand{};
    std::size_t n_cand = 0U;
    auto push_cand = [&](double vv, double ww) noexcept {
      if (n_cand < kMaxCand && std::isfinite(vv) && std::isfinite(ww)) {
        cand[n_cand++] = {std::clamp(vv, v_lo, v_hi), std::clamp(ww, w_lo, w_hi)};
      }
    };

    const double v_brake = std::clamp(0.0, v_lo, v_hi);
    const double w0 = u0[1];
    push_cand(v_lo, w_lo);
    push_cand(v_lo, w_hi);
    push_cand(v_hi, w_lo);
    push_cand(v_hi, w_hi);
    push_cand(v_brake, w_lo);
    push_cand(v_brake, w_hi);
    push_cand(v_brake, w0);
    push_cand(u0[0], w0);

    std::array<double, 3> v_lines{v_lo, v_hi, v_brake};
    const std::size_t n_v_lines = (v_lo < v_brake && v_brake < v_hi) ? 3U : 2U;
    for (std::size_t vl = 0; vl < n_v_lines; ++vl) {
      const double v_fix = v_lines[vl];
      for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = i + 1U; j < m; ++j) {
          const double dw_coef = hs[i].a1 - hs[j].a1;
          if (std::abs(dw_coef) > 1.0e-12) {
            const double w_eq = ((hs[i].b - hs[j].b) - (hs[i].a0 - hs[j].a0) * v_fix) / dw_coef;
            if (w_eq >= w_lo - 1.0e-9 && w_eq <= w_hi + 1.0e-9) {
              push_cand(v_fix, w_eq);
            }
          }
        }
      }
    }

    const std::array<double, 2> w_lines{w_lo, w_hi};
    for (double w_fix : w_lines) {
      for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t j = i + 1U; j < m; ++j) {
          const double dv_coef = hs[i].a0 - hs[j].a0;
          if (std::abs(dv_coef) > 1.0e-12) {
            const double v_eq = ((hs[i].b - hs[j].b) - (hs[i].a1 - hs[j].a1) * w_fix) / dv_coef;
            if (v_eq >= v_lo - 1.0e-9 && v_eq <= v_hi + 1.0e-9) {
              push_cand(v_eq, w_fix);
            }
          }
        }
      }
    }

    for (std::size_t i = 0; i < m; ++i) {
      for (std::size_t j = i + 1U; j < m; ++j) {
        const double d10 = hs[i].a0 - hs[j].a0;
        const double d11 = hs[i].a1 - hs[j].a1;
        const double r1 = hs[i].b - hs[j].b;
        for (std::size_t k = j + 1U; k < m; ++k) {
          const double d20 = hs[i].a0 - hs[k].a0;
          const double d21 = hs[i].a1 - hs[k].a1;
          const double r2 = hs[i].b - hs[k].b;
          const double det = d10 * d21 - d11 * d20;
          if (std::abs(det) <= 1.0e-12) {
            continue;
          }
          const double vv = (r1 * d21 - d11 * r2) / det;
          const double ww = (d10 * r2 - r1 * d20) / det;
          if (vv >= v_lo - 1.0e-9 && vv <= v_hi + 1.0e-9 && ww >= w_lo - 1.0e-9 && ww <= w_hi + 1.0e-9) {
            push_cand(vv, ww);
          }
        }
      }
    }

    auto slack_at = [&](double vv, double ww) noexcept {
      double worst = 0.0;
      for (std::size_t i = 0; i < m; ++i) {
        const double viol = hs[i].b - (hs[i].a0 * vv + hs[i].a1 * ww);
        if (viol > worst) {
          worst = viol;
        }
      }
      return worst;
    };

    double min_delta = std::numeric_limits<double>::infinity();
    for (std::size_t c = 0; c < n_cand; ++c) {
      const double d = slack_at(cand[c][0], cand[c][1]);
      if (d < min_delta) {
        min_delta = d;
      }
    }

    std::array<Halfspace, kMaxCbfObstacles> shifted{};
    for (std::size_t i = 0; i < m; ++i) {
      shifted[i] = Halfspace{hs[i].a0, hs[i].a1, hs[i].b - (min_delta + 1.0e-6)};
    }
    std::array<double, 2> u_facet{};
    if (solve_exact_feasible_qp({v_brake, w0}, shifted, m, v_lo, v_hi, w_lo, w_hi, u_facet)) {
      push_cand(u_facet[0], u_facet[1]);
    }

    const double wv = std::max(1.0e-4, weights[0]);
    const double ww_wt = std::max(1.0e-4, weights[1]);
    const double rho = std::max(1.0, slack_weight);
    const double w_brk = std::max(0.0, brake_priority_weight);

    double best_obj = std::numeric_limits<double>::infinity();
    std::array<double, 2> best_u{v_brake, std::clamp(0.0, w_lo, w_hi)};
    double best_delta = slack_at(best_u[0], best_u[1]);
    for (std::size_t c = 0; c < n_cand; ++c) {
      const double vv = cand[c][0];
      const double ww = cand[c][1];
      const double delta = slack_at(vv, ww);
      const double dv_nom = vv - u0[0];
      const double dw_nom = ww - w0;
      const double dv_brk = vv - v_brake;
      const double obj = rho * delta + 0.5 * rho * delta * delta + w_brk * dv_brk * dv_brk +
                         0.5 * (wv * dv_nom * dv_nom + ww_wt * dw_nom * dw_nom);
      if (obj < best_obj) {
        best_obj = obj;
        best_u = {vv, ww};
        best_delta = delta;
      }
    }
    u_out[0] = std::clamp(best_u[0], v_lo, v_hi);
    u_out[1] = std::clamp(best_u[1], w_lo, w_hi);
    slack_out = best_delta;
  }
};

// Online clamped Adaptive Conformal Inference (ACI) rolling tube-margin calibrator.
// Zero heap allocation (fixed ring buffer + fixed sort scratch).
// Engineering note: clamping alpha_t in [alpha_min, alpha_max] and capping pad_m <= max_pad_m
// intentionally trades off the unbounded ACI O(1/T) asymptotic coverage theorem in favor of
// bounded deadlock prevention ("frozen robot" avoidance) in tight spaces.
struct ConformalTubeCalibrator {
  double alpha{0.10};
  double gamma{0.05};
  double alpha_min{0.005};
  double alpha_max{0.50};
  double max_pad_m{0.15};
  double scale{1.0};
  std::size_t window{kMaxAciWindow};
  std::size_t min_samples{8};

  std::array<double, kMaxAciWindow> ring_{};
  std::array<double, kMaxAciWindow> scratch_{};
  std::size_t head_{0};
  std::size_t count_{0};
  double alpha_t_{0.10};
  double pad_m_{0.0};
  std::uint64_t n_eval_{0};
  std::uint64_t n_miscovered_{0};

  void reset() noexcept {
    ring_.fill(0.0);
    scratch_.fill(0.0);
    head_ = 0U;
    count_ = 0U;
    alpha_t_ = std::clamp(alpha, std::max(1.0e-4, alpha_min), std::min(0.999, alpha_max));
    pad_m_ = 0.0;
    n_eval_ = 0U;
    n_miscovered_ = 0U;
  }

  double update(double residual_norm) noexcept {
    if (!std::isfinite(residual_norm) || residual_norm < 0.0) {
      return pad_m_;
    }
    const std::size_t eff_win = std::clamp(window, std::size_t{4}, kMaxAciWindow);
    const std::size_t eff_min = std::max<std::size_t>(1U, min_samples);
    const double eff_a_min = std::clamp(alpha_min, 1.0e-4, 0.99);
    const double eff_a_max = std::clamp(alpha_max, eff_a_min, 0.999);
    const double eff_alpha = std::clamp(alpha, eff_a_min, eff_a_max);

    if (count_ >= eff_min) {
      const double err_t = (residual_norm > pad_m_ + 1.0e-12) ? 1.0 : 0.0;
      ++n_eval_;
      if (err_t > 0.5) {
        ++n_miscovered_;
      }
      if (std::isfinite(gamma) && gamma > 0.0) {
        alpha_t_ = std::clamp(alpha_t_ + gamma * (eff_alpha - err_t), eff_a_min, eff_a_max);
      }
    }

    ring_[head_] = residual_norm;
    head_ = (head_ + 1U) % eff_win;
    if (count_ < eff_win) {
      ++count_;
    }
    if (count_ < eff_min) {
      return pad_m_;
    }

    for (std::size_t i = 0; i < count_; ++i) {
      scratch_[i] = ring_[i];
    }
    std::sort(scratch_.begin(), scratch_.begin() + static_cast<std::ptrdiff_t>(count_));

    const double q_idx_d = std::ceil((1.0 - alpha_t_) * static_cast<double>(count_ + 1U)) - 1.0;
    const std::size_t rank = (q_idx_d <= 0.0)
                                 ? 0U
                                 : std::min<std::size_t>(count_ - 1U, static_cast<std::size_t>(q_idx_d));
    const double raw_pad = scratch_[rank] * std::max(0.0, scale);
    pad_m_ = std::clamp(raw_pad, 0.0, std::max(0.0, max_pad_m));
    return pad_m_;
  }

  double update_from_xy(double meas_x, double meas_y, double pred_x, double pred_y) noexcept {
    if (!std::isfinite(meas_x) || !std::isfinite(meas_y) || !std::isfinite(pred_x) || !std::isfinite(pred_y)) {
      return pad_m_;
    }
    return update(std::hypot(meas_x - pred_x, meas_y - pred_y));
  }

  double pad_m() const noexcept { return pad_m_; }
  double alpha_t() const noexcept { return alpha_t_; }
  std::size_t count() const noexcept { return count_; }
  double empirical_miscoverage() const noexcept {
    return (n_eval_ > 0U) ? (static_cast<double>(n_miscovered_) / static_cast<double>(n_eval_)) : 0.0;
  }
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_CORE_SAFETY_FILTER_HPP_
