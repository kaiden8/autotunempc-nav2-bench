// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>

#include "autotunempc_core/controller_engine.hpp"
#include "autotunempc_core/field_guards.hpp"
#include "autotunempc_core/observer.hpp"
#include "autotunempc_core/safety_filter.hpp"
#include "autotunempc_core/skid_steer_odom.hpp"

using namespace autotunempc;

TEST(FieldGuardsTest, DegenerateQuaternionReturnsNaNAndRejected) {
  EXPECT_TRUE(std::isnan(yaw_from_quaternion(0.0, 0.0, 0.0, 0.0)));
  EXPECT_TRUE(std::isnan(yaw_from_quaternion(std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 1.0)));
  EXPECT_NEAR(yaw_from_quaternion(0.0, 0.0, 0.0, 1.0), 0.0, 1.0e-12);
}

TEST(FieldGuardsTest, WatchdogTeleportZeroDtFrozenStampAndHysteresis) {
  OdomWatchdog wd;
  wd.configure(0.15, 3, 0.85, 8.0, 3, 1.5, 3.0, 4);

  StateVec p{};
  p.fill(0.0);
  std::array<double, 3> tw{0.0, 0.0, 0.0};
  EXPECT_TRUE(wd.on_odom(0.00, 1.00, true, p, tw, true));

  // Non-monotonic / zero dt_gap must not crash or divide by zero.
  EXPECT_TRUE(wd.on_odom(0.00, 1.02, true, p, tw, true));
  EXPECT_TRUE(wd.on_odom(-0.01, 1.04, true, p, tw, true));

  // Frozen header.stamp: 4 identical consecutive non-zero stamps trigger rejection.
  for (int i = 0; i < 3; ++i) {
    EXPECT_TRUE(wd.on_odom(0.02 + 0.02 * i, 1.04, true, p, tw, true));
  }
  EXPECT_FALSE(wd.on_odom(0.08, 1.04, true, p, tw, true));
  EXPECT_GE(wd.frozen_stamp_events(), 1U);

  // Resume fresh stamp.
  EXPECT_TRUE(wd.on_odom(0.10, 1.10, true, p, tw, true));

  // 5 m pose teleport: first 3 packets rejected (tripping ODOM_TIMEOUT), 4th consistent packet relocalizes.
  StateVec p_far = p;
  p_far[0] = 5.00;
  EXPECT_FALSE(wd.on_odom(0.12, 1.12, true, p_far, tw, true));
  p_far[0] = 5.01;
  EXPECT_FALSE(wd.on_odom(0.14, 1.14, true, p_far, tw, true));
  p_far[0] = 5.02;
  EXPECT_FALSE(wd.on_odom(0.16, 1.16, true, p_far, tw, true));
  EXPECT_TRUE(wd.timed_out());

  p_far[0] = 5.03;
  EXPECT_TRUE(wd.on_odom(0.18, 1.18, true, p_far, tw, true));
  EXPECT_FALSE(wd.timed_out());
  EXPECT_TRUE(wd.consume_relocalized());
  EXPECT_FALSE(wd.consume_relocalized());
}

TEST(FieldGuardsTest, ShiftedHorizonFallbackRampsSmoothlyToEstop) {
  ShiftedHorizonFallback fb;
  const InputVec stop = safe_stop_command();
  InputVec active{};
  for (std::size_t i = 0; i < kNu; ++i) {
    active[i] = std::clamp(stop[i] + 0.5 * (kUMax[i] - stop[i]), kUMin[i], kUMax[i]);
  }
  HorizonInputs h{};
  for (std::size_t k = 0; k < kHorizon; ++k) {
    h[k] = active;
  }
  fb.update_valid(h);

  InputVec prev = active;
  const int limit = 2;
  for (int step = 0; step < limit + 3; ++step) {
    const auto res = fb.step_fallback(prev, stop, kUMin, kUMax, kDuMin, kDuMax, limit, "solver_overrun");
    EXPECT_TRUE(all_finite_input(res.command));
    for (std::size_t i = 0; i < kNu; ++i) {
      EXPECT_GE(res.command[i] - prev[i], kDuMin[i] - 1.0e-9);
      EXPECT_LE(res.command[i] - prev[i], kDuMax[i] + 1.0e-9);
    }
    if (step < limit) {
      EXPECT_EQ(res.health_state, HealthState::SHIFTED_FALLBACK);
      EXPECT_FALSE(res.stopped);
    } else {
      EXPECT_EQ(res.health_state, HealthState::ESTOP);
      EXPECT_TRUE(res.stopped);
    }
    prev = res.command;
  }
}

TEST(ControllerEngineTest, BlockedStopRespectsSlewBounds) {
  ControllerEngine engine;
  ControllerParams params{};
  ASSERT_TRUE(engine.configure(params));

  StateVec p = kX0;
  std::array<double, 3> tw{0.0, 0.0, 0.0};
  EXPECT_TRUE(engine.on_odom(0.0, 0.0, false, p, tw, true));
  StateVec far_goal = kX0;
  far_goal[0] += 3.0;
  engine.set_goal(far_goal);

  // Drive a few ticks to build velocity.
  InputVec u_before{};
  for (int k = 0; k < 5; ++k) {
    const double t = 0.05 * (k + 1);
    EXPECT_TRUE(engine.on_odom(t, t, true, p, tw, true));
    const auto out = engine.step(t);
    u_before = out.command;
    p = nominal_step(p, out.command, kNominalDisturbance);
  }

  // Trigger BLOCKED and verify slew-bounded convergence to stop_command.
  engine.set_plan_ok(false);
  InputVec prev = u_before;
  for (int k = 0; k < 15; ++k) {
    const double t = 0.30 + 0.05 * k;
    EXPECT_TRUE(engine.on_odom(t, t, true, p, tw, true));
    const auto out = engine.step(t);
    EXPECT_EQ(out.health.state, HealthState::BLOCKED);
    for (std::size_t i = 0; i < kNu; ++i) {
      EXPECT_GE(out.command[i] - prev[i], kDuMin[i] - 1.0e-9);
      EXPECT_LE(out.command[i] - prev[i], kDuMax[i] + 1.0e-9);
    }
    prev = out.command;
  }
  const InputVec stop = safe_stop_command();
  for (std::size_t i = 0; i < kNu; ++i) {
    EXPECT_NEAR(prev[i], stop[i], 1.0e-6);
  }
}

TEST(ObserverTest, ZeroPhantomDhatAt20HzOnDt0p1) {
  OffsetFreePredictor pred;
  pred.configure(1, true, 0.35, 1.0, false, 0.0);

  StateVec x = kX0;
  InputVec u_const{};
  for (std::size_t i = 0; i < kNu; ++i) {
    u_const[i] = std::clamp(0.4 * kUMax[i], kUMin[i], kUMax[i]);
  }
  DistVec zero_d{};
  zero_d.fill(0.0);

  // Simulate exact 2*dt at 5 Hz (elapsed_s = 2*kDt) and half-step 20 Hz (two ticks per kDt).
  StateVec bias_5hz{};
  for (int tick = 0; tick < 10; ++tick) {
    const auto c = pred.correct(x, tick == 0 ? 0.0 : 2.0 * kDt);
    bias_5hz = c.d_hat;
    pred.push(x, u_const, u_const);
    x = augmented_step(x, u_const, zero_d);
    x = augmented_step(x, u_const, zero_d);
  }
  double norm_5hz = 0.0;
  for (double v : bias_5hz) norm_5hz += v * v;
  EXPECT_LT(std::sqrt(norm_5hz), 1.0e-3);

  // 20 Hz loop on dt = kDt (using linear half-step midpoint interpolation over exact augmented_step)
  pred.reset();
  x = kX0;
  StateVec bias_20hz{};
  for (int tick = 0; tick < 20; ++tick) {
    const double elapsed = (tick == 0) ? 0.0 : (0.5 * kDt);
    const auto c = pred.correct(x, elapsed);
    bias_20hz = c.d_hat;
    pred.push(x, u_const, u_const);
    if (tick % 2 == 0) {
      const StateVec x_full = augmented_step(x, u_const, zero_d);
      StateVec x_mid{};
      for (std::size_t i = 0; i < kNx; ++i) {
        double d = x_full[i] - x[i];
        if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
          if (i == static_cast<std::size_t>(kHeadingIndex)) d = wrap_angle(d);
        }
        x_mid[i] = x[i] + 0.5 * d;
      }
      x = x_mid;
    } else {
      // Exact full step completed from even anchor.
      const StateVec anchor = x;
      const StateVec x_full = augmented_step(anchor, u_const, zero_d);
      StateVec x_step{};
      for (std::size_t i = 0; i < kNx; ++i) {
        double d = x_full[i] - anchor[i];
        if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
          if (i == static_cast<std::size_t>(kHeadingIndex)) d = wrap_angle(d);
        }
        x_step[i] = anchor[i] + 0.5 * d;
      }
      x = x_step;
    }
  }
  double norm_20hz = 0.0;
  for (double v : bias_20hz) norm_20hz += v * v;
  EXPECT_LT(std::sqrt(norm_20hz), 5.0e-2);
}

TEST(FieldGuardsTest, FirstOrderLagZeroDtContinuityAndAuxiliaryStateUpdate) {
  // Zero-dt continuity when tau > 0 must preserve current_val (never jump to cmd_val):
  EXPECT_DOUBLE_EQ(evolve_first_order_lag(0.12, 0.42, 0.25, 0.0), 0.12);
  EXPECT_DOUBLE_EQ(evolve_first_order_lag(0.12, 0.42, 0.25, -0.01), 0.12);
  // Zero-tau passthrough returns cmd_val immediately:
  EXPECT_DOUBLE_EQ(evolve_first_order_lag(0.12, 0.42, 0.0, 0.0), 0.42);
  // Positive dt advances smoothly between current_val and cmd_val:
  const double stepped = evolve_first_order_lag(0.0, 0.40, 0.20, 0.05);
  EXPECT_GT(stepped, 0.05);
  EXPECT_LT(stepped, 0.15);

  ControllerEngine engine;
  ControllerParams p{};
  ASSERT_TRUE(engine.configure(p));
  StateVec s0 = kX0;
  if constexpr (kNx >= 1) s0[0] = 1.25;
  if constexpr (kNx >= 2) s0[1] = -0.50;
  const std::array<double, 3> tw{0.5, 0.0, 0.1};
  ASSERT_TRUE(engine.on_odom(1.0, 1.0, true, s0, tw, true));

  StateVec aux = s0;
  if constexpr (kNx >= 1) aux[0] = 99.0;  // Must NOT overwrite pose[0..2]!
  if constexpr (kNx > 3) {
    for (std::size_t i = 3; i < kNx; ++i) {
      aux[i] = 0.33 + 0.1 * static_cast<double>(i);
    }
  }
  engine.update_auxiliary_state(aux);
  if constexpr (kNx >= 1) {
    EXPECT_DOUBLE_EQ(engine.state()[0], 1.25);
  }
  if constexpr (kNx >= 2) {
    EXPECT_DOUBLE_EQ(engine.state()[1], -0.50);
  }
  if constexpr (kNx > 3) {
    for (std::size_t i = 3; i < kNx; ++i) {
      EXPECT_DOUBLE_EQ(engine.state()[i], aux[i]);
    }
  }
  EXPECT_EQ(engine.watchdog().frozen_stamp_events(), 0U);
}

TEST(CbfFilter, ExactFeasible2DActiveSetDeflectsMovingObstacle) {
  CompositeCbfFilter cbf;
  cbf.u_min = {0.0, -1.5};
  cbf.u_max = {0.5, 1.5};
  cbf.gamma = 2.0;
  cbf.lookahead_m = 0.08;
  cbf.slip = 0.04;

  double x = 0.0;
  double y = 0.0;
  double th = 0.0;
  double ox = 0.85;
  double oy = 0.04;
  constexpr double obs_r = 0.22;
  constexpr double ovx = -0.15;
  constexpr double ovy = 0.0;
  constexpr double dt_sim = 0.05;

  bool ever_intervened = false;
  double min_dist = 1.0e9;
  for (int step = 0; step < 30; ++step) {
    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    obs[0] = CbfObstacle{ox, oy, obs_r, ovx, ovy, true};
    const CbfResult res = cbf.filter(x, y, th, {0.35, 0.0}, obs, 1U, 0.02);
    EXPECT_TRUE(std::isfinite(res.u_safe[0]));
    EXPECT_TRUE(std::isfinite(res.u_safe[1]));
    EXPECT_GE(res.u_safe[0], cbf.u_min[0] - 1.0e-9);
    EXPECT_LE(res.u_safe[0], cbf.u_max[0] + 1.0e-9);
    EXPECT_GE(res.u_safe[1], cbf.u_min[1] - 1.0e-9);
    EXPECT_LE(res.u_safe[1], cbf.u_max[1] + 1.0e-9);
    if (res.intervened) {
      ever_intervened = true;
      EXPECT_TRUE(res.feasible);
      EXPECT_DOUBLE_EQ(res.slack, 0.0);
    }
    const double v = res.u_safe[0];
    const double w = res.u_safe[1];
    x += (v * std::cos(th) - cbf.slip * w * std::sin(th)) * dt_sim;
    y += (v * std::sin(th) + cbf.slip * w * std::cos(th)) * dt_sim;
    th = wrap_angle(th + w * dt_sim);
    ox += ovx * dt_sim;
    oy += ovy * dt_sim;
    min_dist = std::min(min_dist, std::hypot(x - ox, y - oy));
  }
  EXPECT_TRUE(ever_intervened);
  EXPECT_GE(min_dist, obs_r - 0.02);
}

TEST(CbfFilter, EmptyIntersectionTwoObstaclePinchBrakesDeterministically) {
  CompositeCbfFilter cbf;
  cbf.u_min = {0.0, -1.0};
  cbf.u_max = {0.5, 1.0};
  cbf.gamma = 1.8;
  cbf.lookahead_m = 0.08;
  cbf.slip = 0.04;

  // Symmetric pinch: two closing obstacles ahead with non-reversing v >= 0 -> empty hard intersection.
  std::array<CbfObstacle, kMaxCbfObstacles> obs_sym{};
  obs_sym[0] = CbfObstacle{0.22, +0.18, 0.24, -0.25, -0.10, true};
  obs_sym[1] = CbfObstacle{0.22, -0.18, 0.24, -0.25, +0.10, true};

  const CbfResult res1 = cbf.filter(0.0, 0.0, 0.0, {0.45, 0.15}, obs_sym, 2U);
  const CbfResult res2 = cbf.filter(0.0, 0.0, 0.0, {0.45, 0.15}, obs_sym, 2U);
  EXPECT_FALSE(res1.feasible);
  EXPECT_TRUE(res1.intervened);
  EXPECT_GT(res1.slack, 0.0);
  EXPECT_TRUE(std::isfinite(res1.u_safe[0]));
  EXPECT_TRUE(std::isfinite(res1.u_safe[1]));
  EXPECT_NEAR(res1.u_safe[0], res2.u_safe[0], 1.0e-12);
  EXPECT_NEAR(res1.u_safe[1], res2.u_safe[1], 1.0e-12);
  EXPECT_NEAR(res1.u_safe[0], 0.0, 1.0e-9);
  EXPECT_GE(res1.u_safe[1], -1.0 - 1.0e-9);
  EXPECT_LE(res1.u_safe[1], 1.0 + 1.0e-9);

  // Verify global optimality of slack against dense brute-force grid over [u_min, u_max].
  const double px = 0.08;
  const double py = 0.0;
  const double eff_arm = 0.08 + 0.04;
  std::array<double, 2> a0_arr{};
  std::array<double, 2> a1_arr{};
  std::array<double, 2> b_arr{};
  for (std::size_t i = 0; i < 2U; ++i) {
    const double dx = px - obs_sym[i].cx;
    const double dy = py - obs_sym[i].cy;
    const double r_eff = obs_sym[i].radius + 0.08;
    const double h = dx * dx + dy * dy - r_eff * r_eff;
    a0_arr[i] = 2.0 * dx;
    a1_arr[i] = 2.0 * eff_arm * dy;
    b_arr[i] = 2.0 * (dx * obs_sym[i].vx + dy * obs_sym[i].vy) - 1.8 * h;
  }
  double grid_best = std::numeric_limits<double>::infinity();
  for (int iv = 0; iv <= 40; ++iv) {
    const double vv = 0.5 * static_cast<double>(iv) / 40.0;
    for (int iw = 0; iw <= 80; ++iw) {
      const double ww = -1.0 + 2.0 * static_cast<double>(iw) / 80.0;
      double sl = 0.0;
      for (std::size_t i = 0; i < 2U; ++i) {
        sl = std::max(sl, b_arr[i] - (a0_arr[i] * vv + a1_arr[i] * ww));
      }
      grid_best = std::min(grid_best, sl);
    }
  }
  EXPECT_LE(res1.slack, grid_best + 1.0e-4);

  // Asymmetric pinch: tighter left obstacle -> must brake to 0 and steer right (w < 0).
  std::array<CbfObstacle, kMaxCbfObstacles> obs_asym{};
  obs_asym[0] = CbfObstacle{0.20, +0.14, 0.24, -0.25, -0.12, true};
  obs_asym[1] = CbfObstacle{0.25, -0.24, 0.24, -0.15, +0.05, true};
  const CbfResult res_asym = cbf.filter(0.0, 0.0, 0.0, {0.40, 0.0}, obs_asym, 2U);
  EXPECT_FALSE(res_asym.feasible);
  EXPECT_NEAR(res_asym.u_safe[0], 0.0, 1.0e-9);
  EXPECT_LT(res_asym.u_safe[1], 0.0);
}

TEST(ConformalAci, AdaptsUnderShiftRelaxesAndRespectsMaxPad) {
  ConformalTubeCalibrator cal;
  cal.alpha = 0.10;
  cal.gamma = 0.05;
  cal.window = 20;
  cal.min_samples = 5;
  cal.max_pad_m = 0.15;
  cal.reset();

  for (int i = 0; i < 10; ++i) {
    cal.update(0.02);
  }
  const double alpha_calm = cal.alpha_t();
  const double pad_calm = cal.pad_m();
  EXPECT_NEAR(pad_calm, 0.02, 1.0e-9);

  for (int i = 0; i < 6; ++i) {
    cal.update(0.12);
  }
  EXPECT_LT(cal.alpha_t(), alpha_calm);
  EXPECT_GT(cal.pad_m(), pad_calm);
  cal.update(0.30);
  EXPECT_LE(cal.pad_m(), 0.15 + 1.0e-12);

  const double alpha_shifted = cal.alpha_t();
  for (int i = 0; i < 25; ++i) {
    cal.update(0.01);
  }
  EXPECT_GT(cal.alpha_t(), alpha_shifted);
  EXPECT_NEAR(cal.pad_m(), 0.01, 1.0e-9);

  ConformalTubeCalibrator cal_fixed;
  cal_fixed.alpha = 0.10;
  cal_fixed.gamma = 0.0;
  cal_fixed.window = 20;
  cal_fixed.min_samples = 5;
  cal_fixed.max_pad_m = 0.15;
  cal_fixed.reset();
  for (int i = 0; i < 6; ++i) cal_fixed.update(0.01);
  for (int i = 0; i < 6; ++i) cal_fixed.update(0.12);
  EXPECT_NEAR(cal_fixed.alpha_t(), 0.10, 1.0e-12);
}

TEST(StampLatency, ClockSkewRejectionAndValidAgeClamping) {
  OdomWatchdog wd;
  wd.configure(0.25, 3, 0.85, 8.0, 3, 1.5, 3.0, 5);
  StateVec p{};
  p.fill(0.0);
  const std::array<double, 3> tw{0.0, 0.0, 0.0};

  // Valid header stamp 0.04 s older than monotonic receipt -> exact 0.04 s age.
  ASSERT_TRUE(wd.on_odom(10.00, 9.96, true, p, tw, true));
  EXPECT_TRUE(wd.has_valid_stamp_age());
  EXPECT_NEAR(wd.last_stamp_age_s(), 0.04, 1.0e-9);
  EXPECT_NEAR(wd.stamp_age_at(10.02), 0.06, 1.0e-9);

  // Large but non-skewed delay (0.40 s <= 1.0 s) -> clamped to 0.25 s ceiling.
  ASSERT_TRUE(wd.on_odom(10.05, 9.65, true, p, tw, true));
  EXPECT_TRUE(wd.has_valid_stamp_age());
  EXPECT_NEAR(wd.last_stamp_age_s(), 0.25, 1.0e-9);
  EXPECT_NEAR(wd.stamp_age_at(10.05), 0.25, 1.0e-9);

  // Clock-skew spike (|now_s - stamp_s| > 1.0 s) -> rejected; falls back cleanly to now_s - last_valid_s_.
  ASSERT_TRUE(wd.on_odom(10.10, 5000.0, true, p, tw, true));
  EXPECT_FALSE(wd.has_valid_stamp_age());
  EXPECT_GE(wd.stamp_skew_events(), 1U);
  EXPECT_NEAR(wd.last_odom_dt_s(), 0.05, 1.0e-9);
  EXPECT_NEAR(wd.stamp_age_at(10.10), 0.0, 1.0e-9);
  EXPECT_NEAR(wd.stamp_age_at(10.13), 0.03, 1.0e-9);
}

TEST(ContextSchedule, SoftensNearObstacleAndBoostsOnTurns) {
  ControllerEngine engine;
  ControllerParams params{};
  params.obstacle_q_soften = 0.5;
  params.curvature_rd_boost = 2.0;
  params.enable_goal_latch = false;
  ASSERT_TRUE(engine.configure(params));

  StateVec p = kX0;
  const std::array<double, 3> tw{0.0, 0.0, 0.0};
  ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, tw, true));

  // Place obstacle within 0.53 m band and give turning reference window.
  std::array<CbfObstacle, kMaxCbfObstacles> obs{};
  obs[0] = CbfObstacle{(kNx >= 1 ? p[0] + 0.35 : 0.35), (kNx >= 2 ? p[1] : 0.0), 0.20, 0.0, 0.0, true};
  engine.set_cbf_obstacles(obs, 1U);

  HorizonStates x_win{};
  HorizonInputs u_win{};
  for (std::size_t k = 0; k <= kHorizon; ++k) {
    x_win[k] = p;
    if constexpr (kNx >= 1) x_win[k][0] = p[0] + 0.1 * static_cast<double>(k);
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      x_win[k][static_cast<std::size_t>(kHeadingIndex)] = 0.25 * static_cast<double>(k > 0 ? 1 : 0);
    }
  }
  for (std::size_t k = 0; k < kHorizon; ++k) {
    u_win[k] = safe_stop_command();
  }
  engine.set_reference_window(x_win, u_win);
  const StepOutput out = engine.step(0.05);
  EXPECT_TRUE(all_finite_input(out.command));
  if constexpr (kNx >= 2) {
    EXPECT_LT(engine.last_q_scale(), 1.0);
    EXPECT_GE(engine.last_q_scale(), 0.5 - 1.0e-9);
  }
  if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
    EXPECT_GT(engine.last_rd_scale(), 1.0);
    EXPECT_LE(engine.last_rd_scale(), 2.0 + 1.0e-9);
  }
}

TEST(TerrainAdapterTest, DelayAlignmentStraightawayFreezeBumpGateAndConvergence) {
  TerrainIcrAdapter adapter;
  TerrainIcrAdapter::Config cfg{};
  cfg.enabled = true;
  cfg.delay_steps = 2;
  cfg.omega_min = 0.15;
  cfg.bump_thresh_mps2 = 2.5;
  cfg.forgetting_factor = 0.96;
  cfg.max_step_rate = 0.08;
  cfg.track_width_factor = 1.5;
  cfg.roc_delta_chi = 0.35;
  cfg.roc_transition_radius_m = 1.5;
  cfg.tau_omega = 0.15;
  adapter.configure(cfg);

  // 1. Straightaway: |w_imu| == 0 -> alpha_terrain and covariance P must stay strictly frozen.
  const double p0 = adapter.covariance();
  for (int k = 0; k < 40; ++k) {
    const double a = adapter.update(0.9, 0.0, 0.0, 9.81, 0.05, true);
    EXPECT_DOUBLE_EQ(a, 1.0);
    EXPECT_DOUBLE_EQ(adapter.covariance(), p0);
    EXPECT_FALSE(adapter.last_gate_passed());
  }
  EXPECT_EQ(adapter.updates_accepted(), 0U);

  // 2. Dry-to-wet soil shift (true alpha_terrain = 1.45) with 2-step delay + tau_omega=0.15 s lag:
  constexpr double kTrueAlpha = 1.45;
  std::array<double, 2> delay_q{0.0, 0.0};
  double w_true = 0.0;
  for (int k = 0; k < 140; ++k) {
    const double v_k = 0.75;
    const double w_cmd = (k % 60 < 30) ? 1.25 : -1.25;
    const double w_del = delay_q[0];
    delay_q[0] = delay_q[1];
    delay_q[1] = w_cmd;
    const double chi_true = icr_effective_chi(v_k, w_true, kTrueAlpha, cfg.track_width_factor, cfg.roc_delta_chi, cfg.roc_transition_radius_m);
    w_true = evolve_first_order_lag(w_true, w_del / chi_true, cfg.tau_omega, 0.05);
    // Inject vertical bump shocks every 15 ticks (must be gated out cleanly)
    const double az = (k % 15 == 7) ? 15.0 : 9.81;
    adapter.update(v_k, w_cmd, w_true, az, 0.05, true);
    if (k % 15 == 7) {
      EXPECT_FALSE(adapter.last_gate_passed());
    }
  }
  EXPECT_GT(adapter.updates_accepted(), 40U);
  EXPECT_NEAR(adapter.alpha_terrain(), kTrueAlpha, 0.12);
}

TEST(SkidSteerOdomTest, FourWheelUnloadingSingleSideMudAndSlopeSafeDualSlip) {
  SkidSteerOdomEstimator odom;
  SkidSteerOdomConfig cfg{};
  cfg.track_width_m = 0.42;
  cfg.slip = -0.08;
  cfg.track_width_factor = 1.50;
  cfg.roc_delta_chi = 0.25;
  cfg.roc_transition_radius_m = 1.5;
  odom.configure(cfg);

  constexpr double dt = 0.05;
  // Stationary gyro bias convergence (true bias = +0.025 rad/s)
  for (int k = 0; k < 120; ++k) {
    odom.update_4wheel(0.0, 0.0, 0.0, 0.0, 0.025, 0.0, 0.0, 9.81, dt, 1.0);
  }
  EXPECT_NEAR(odom.gyro_bias_z(), 0.025, 0.008);

  // Clean acceleration ramp from 0 -> 0.80 m/s, w_z = 0 -> 0.40 rad/s (physically consistent ax)
  const double chi_nom = icr_effective_chi(0.80, 0.40, 1.0, cfg.track_width_factor, cfg.roc_delta_chi, cfg.roc_transition_radius_m);
  const double half_b = 0.5 * cfg.track_width_m * chi_nom;
  const double v_l_true = 0.80 - half_b * 0.40;
  const double v_r_true = 0.80 + half_b * 0.40;
  SkidSteerOdomOutput clean{};
  double v_cur = 0.0;
  for (int k = 0; k < 40; ++k) {
    const double v_next = std::min(0.80, v_cur + 1.0 * dt);
    const double ax_k = (v_next - v_cur) / dt;
    v_cur = v_next;
    const double w_k = 0.40 * (v_cur / 0.80);
    const double chi_k = icr_effective_chi(v_cur, w_k, 1.0, cfg.track_width_factor, cfg.roc_delta_chi, cfg.roc_transition_radius_m);
    const double hb_k = 0.5 * cfg.track_width_m * chi_k;
    const double vl_k = v_cur - hb_k * w_k;
    const double vr_k = v_cur + hb_k * w_k;
    clean = odom.update_4wheel(vl_k, vl_k, vr_k, vr_k, w_k + 0.025, ax_k, 0.0, 9.81, dt, 1.0);
  }
  EXPECT_NEAR(clean.vx, 0.80, 0.03);
  EXPECT_FALSE(clean.left_slip);
  EXPECT_FALSE(clean.right_slip);
  EXPECT_FALSE(clean.dual_slip);
  const double clean_cov_vx = clean.cov_vx;

  // Single-wheel bump unloading (FL spins +2.2 m/s while RL, FR, RR remain grounded)
  const auto unload = odom.update_4wheel(v_l_true + 2.2, v_l_true, v_r_true, v_r_true, 0.40 + 0.025, 0.0, 0.0, 9.81, dt, 1.0);
  EXPECT_TRUE(unload.left_wheel_unloaded);
  EXPECT_FALSE(unload.right_wheel_unloaded);
  EXPECT_NEAR(unload.vx, 0.80, 0.08);

  // Single-side mud spin (both left wheels spin +1.8 m/s faster, right side grips cleanly)
  const auto mud = odom.update_4wheel(v_l_true + 1.8, v_l_true + 1.8, v_r_true, v_r_true, 0.40 + 0.025, 0.0, 0.0, 9.81, dt, 1.0);
  EXPECT_TRUE(mud.left_slip);
  EXPECT_FALSE(mud.dual_slip);
  EXPECT_NEAR(mud.vx, 0.80, 0.08);

  // Prolonged dual-side slip on a slope with uncompensated +2.0 m/s^2 gravity bias in a_x:
  // Must NOT run away in velocity and MUST aggressively inflate cov_vx for robot_localization!
  SkidSteerOdomOutput dual{};
  for (int k = 0; k < 60; ++k) {
    dual = odom.update_4wheel(v_l_true + 2.0, v_l_true + 2.0, v_r_true + 2.0, v_r_true + 2.0, 0.40 + 0.025, 2.0, 0.0, 9.81, dt, 1.0);
  }
  EXPECT_TRUE(dual.dual_slip);
  EXPECT_GT(dual.cov_vx, clean_cov_vx * 40.0);
  EXPECT_LT(std::abs(dual.vx), 1.5);  // No slope-bias velocity runaway (open-loop ax*t would hit +6.8 m/s!)
}

TEST(SkidSteerOdomTest, LongitudinalScaleTurnSlipClampAndRotatedOakdImuGref) {
  // 1. Rotated +90 deg Y-pitched oakd_front_imu_frame -> base_link with ||a_rest|| = 11.19 m/s^2:
  //    In oakd_front_imu_frame, gravity reads a_imu = (-11.19, 0, 0) and base +wz reads w_imu = (-wz, 0, 0).
  std::array<double, 9> R{};
  std::array<double, 4> qn{};
  const double half_pi_over_2 = 0.25 * 3.14159265358979323846;
  ASSERT_TRUE(quat_to_rotation_matrix(0.0, std::sin(half_pi_over_2), 0.0, std::cos(half_pi_over_2), R, qn));

  SkidSteerOdomEstimator odom;
  SkidSteerOdomConfig cfg{};
  cfg.track_width_m = 0.42;
  cfg.track_width_factor = 1.94;
  cfg.longitudinal_scale = 0.970;
  cfg.turn_slip_kv = 0.38;
  cfg.max_slip_denom = 2.0;
  cfg.auto_calibrate_g_ref = true;
  odom.configure(cfg);

  constexpr double dt = 0.02;
  // Stationary calibration (60 ticks): rotated a_imu = (-11.19, 0, 0) -> a_base = (0, 0, +11.19),
  // gyro bias in base +z = +0.02 rad/s -> w_imu = (-0.02, 0, 0).
  for (int k = 0; k < 60; ++k) {
    double ax_b = 0.0, ay_b = 0.0, az_b = 0.0;
    double gx_b = 0.0, gy_b = 0.0, gz_b = 0.0;
    apply_rotation_matrix(R, -11.19, 0.0, 0.0, ax_b, ay_b, az_b);
    apply_rotation_matrix(R, -0.02, 0.0, 0.0, gx_b, gy_b, gz_b);
    const auto st = odom.update_4wheel(0.0, 0.0, 0.0, 0.0, gz_b, ax_b, ay_b, az_b, dt, 1.0);
    EXPECT_FALSE(st.bump_detected);
  }
  EXPECT_NEAR(odom.gravity_ref(), 11.19, 0.05);
  EXPECT_GT(odom.gyro_bias_z(), 0.005);  // Stationary bias gate passes despite ||a|| = 11.19 != 9.81!

  // Real vertical bump (+3.5 m/s^2 above g_ref=11.19 -> a_base_z = 14.69) must trigger bump_detected.
  {
    double ax_b = 0.0, ay_b = 0.0, az_b = 0.0;
    apply_rotation_matrix(R, -14.69, 0.0, 0.0, ax_b, ay_b, az_b);
    const auto bump = odom.update_4wheel(0.0, 0.0, 0.0, 0.0, odom.gyro_bias_z(), ax_b, ay_b, az_b, dt, 1.0);
    EXPECT_TRUE(bump.bump_detected);
  }

  // 2. Straight-line scale: v_raw = 0.72 m/s, wz = 0 -> vx_eff = 0.970 * 0.72 = 0.6984 m/s.
  cfg.gyro_bias_lpf_alpha = 1.0e-4;
  odom.configure(cfg);
  odom.set_gravity_ref(11.19);
  SkidSteerOdomOutput straight{};
  for (int k = 0; k < 40; ++k) {
    straight = odom.update_4wheel(0.72, 0.72, 0.72, 0.72, 0.0, 0.0, 0.0, 11.19, dt, 1.0);
  }
  EXPECT_NEAR(straight.slip_denom, 1.0, 1.0e-9);
  EXPECT_NEAR(straight.vx, 0.970 * 0.72, 0.005);
  EXPECT_FALSE(straight.bump_detected);

  // 3. Quadratic turn-slip attenuation: v_raw = 0.72 m/s, wz = 0.50 rad/s
  //    -> slip_denom = 1.0 + 0.38 * 0.25 = 1.095, vx_eff = 0.970 * 0.72 / 1.095 = 0.6378 m/s.
  const double wz_turn = 0.50;
  const double half_b = 0.5 * cfg.track_width_m * cfg.track_width_factor;
  const double vl_turn = 0.72 - half_b * wz_turn;
  const double vr_turn = 0.72 + half_b * wz_turn;
  SkidSteerOdomOutput turn{};
  for (int k = 0; k < 40; ++k) {
    double ax_b = 0.0, ay_b = 0.0, az_b = 0.0;
    double gx_b = 0.0, gy_b = 0.0, gz_b = 0.0;
    apply_rotation_matrix(R, -11.19, 0.0, 0.0, ax_b, ay_b, az_b);
    apply_rotation_matrix(R, -wz_turn, 0.0, 0.0, gx_b, gy_b, gz_b);
    turn = odom.update_4wheel(vl_turn, vl_turn, vr_turn, vr_turn, gz_b, ax_b, ay_b, az_b, dt, 1.0);
  }
  EXPECT_NEAR(turn.slip_denom, 1.095, 1.0e-6);
  EXPECT_NEAR(turn.vx, 0.970 * 0.72 / 1.095, 0.008);
  EXPECT_NEAR(turn.omega_z, wz_turn, 1.0e-6);

  // 4. max_slip_denom clamping under extreme spin: wz = 3.0 rad/s -> 1 + 0.38*9 = 4.42 -> clamped to 2.0.
  const double wz_spin = 3.0;
  const double vl_spin = 0.72 - half_b * wz_spin;
  const double vr_spin = 0.72 + half_b * wz_spin;
  SkidSteerOdomOutput clamped{};
  for (int k = 0; k < 40; ++k) {
    clamped = odom.update_4wheel(vl_spin, vl_spin, vr_spin, vr_spin, wz_spin, 0.0, 0.0, 11.19, dt, 1.0);
  }
  EXPECT_DOUBLE_EQ(clamped.slip_denom, 2.0);
  EXPECT_NEAR(clamped.vx, 0.970 * 0.72 / 2.0, 0.01);
}

TEST(ControllerEngineAuditTest, WoundUpEsoCannotBypassCbfOrScrubEnvelope) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && !kIsAccelInputDiffDrive && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_body_velocity_eso = true;
    params.enable_cbf_safety_filter = true;
    params.enable_goal_latch = false;
    params.enable_observer = false;
    ASSERT_TRUE(engine.configure(params));
    engine.set_scrub_envelope(true, 0.60, 0.20);

    StateVec p = kX0;
    p[0] = 0.0;
    p[1] = 0.0;
    p[2] = 0.0;
    StateVec goal = p;
    goal[0] = 5.0;
    engine.set_goal(goal);

    // Wind up negative ESO disturbance d_v by holding robot stationary while commanding forward motion.
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    double t = 0.0;
    for (int k = 0; k < 40; ++k) {
      t += kDt;
      ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
      (void)engine.step(t);
    }
    EXPECT_LT(engine.body_eso_dv(), kIsIcrLagged ? -0.15 : -0.30);

    // Place a symmetric pinch ahead of the CBF lookahead point so CBF strictly requires v_safe <= 0.
    const double pinch_x = std::max(0.22, params.cbf_lookahead_m + 0.14);
    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    obs[0] = CbfObstacle{pinch_x, +0.18, 0.24, -0.20, -0.05, true};
    obs[1] = CbfObstacle{pinch_x, -0.18, 0.24, -0.20, +0.05, true};
    engine.set_cbf_obstacles(obs, 2U);

    t += kDt;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    const StepOutput out = engine.step(t);
    EXPECT_TRUE(out.health.cbf_intervened);
    EXPECT_LE(out.command[0], 1.0e-6);
    const double scrub_cap = 0.60 + 0.20 * std::abs(out.command[0]);
    EXPECT_LE(std::abs(out.command[1]), scrub_cap + 1.0e-9);
  }
}

TEST(ControllerEngineAuditTest, GoalLatched50TicksDoesNotWindUpEso) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_body_velocity_eso = true;
    params.enable_goal_latch = true;
    params.enable_observer = false;
    params.goal_pos_tol = 0.12;
    params.goal_yaw_tol = 0.20;
    ASSERT_TRUE(engine.configure(params));

    StateVec p = kX0;
    p[0] = 0.0;
    p[1] = 0.0;
    p[2] = 0.0;
    StateVec far_goal = p;
    far_goal[0] = 4.0;
    engine.set_goal(far_goal);

    // Drive a few ticks so eso_has_prev_ is true with a non-zero previous command.
    double t = 0.0;
    for (int k = 0; k < 5; ++k) {
      t += kDt;
      const std::array<double, 3> tw{engine.last_command()[0], 0.0, engine.last_command()[1]};
      ASSERT_TRUE(engine.on_odom(t, t, true, p, tw, true));
      const StepOutput out = engine.step(t);
      p = nominal_step(p, out.command, kNominalDisturbance);
    }
    const double dv_before = engine.body_eso_dv();
    const double dw_before = engine.body_eso_domega();
    const double dl_before = engine.body_eso_dlat();

    // Latch at current pose and stay parked for 50 ticks.
    engine.set_goal(p);
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    for (int k = 0; k < 50; ++k) {
      t += kDt;
      ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
      const StepOutput out = engine.step(t);
      EXPECT_TRUE(out.health.goal_latched);
    }
    EXPECT_DOUBLE_EQ(engine.body_eso_dv(), dv_before);
    EXPECT_DOUBLE_EQ(engine.body_eso_domega(), dw_before);
    EXPECT_DOUBLE_EQ(engine.body_eso_dlat(), dl_before);

    // Leaving latch must not inject stale windup on the first unlatched tick.
    StateVec next_goal = p;
    next_goal[0] += 3.0;
    engine.set_goal(next_goal);
    t += kDt;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    const StepOutput unlatch = engine.step(t);
    EXPECT_FALSE(unlatch.health.goal_latched);
    EXPECT_DOUBLE_EQ(engine.body_eso_dv(), dv_before);
    EXPECT_DOUBLE_EQ(engine.body_eso_domega(), dw_before);
  }
}

TEST(ControllerEngineAuditTest, KinematicNx3BrakingMarginUsesMeasuredOdomVx) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx == 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_cbf_safety_filter = true;
    params.enable_goal_latch = false;
    params.enable_conformal_tube = false;
    params.robot_radius_m = 0.0;
    params.cbf_extra_margin_m = 0.0;
    ASSERT_TRUE(engine.configure(params));
    engine.set_braking_margin(true, 2.0, 0.10);

    StateVec p{};
    p.fill(0.0);
    engine.set_goal(p);  // Zero tracking error -> command[0] == 0.

    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    obs[0] = CbfObstacle{1.20, 0.0, 0.25, 0.0, 0.0, true};
    engine.set_cbf_obstacles(obs, 1U);

    // Stationary odom: braking margin must be ~0.
    const std::array<double, 3> tw_zero{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, tw_zero, true));
    const StepOutput out_zero = engine.step(0.05);
    EXPECT_NEAR(out_zero.command[0], 0.0, 1.0e-5);
    EXPECT_NEAR(engine.last_cbf_extra_margin_m(), 0.0, 1.0e-5);

    // Moving forward at 1.0 m/s while command[0] == 0 -> braking margin = 1^2/(2*2) + 1*0.1 = 0.35 m.
    const std::array<double, 3> tw_fast{1.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.10, 0.10, true, p, tw_fast, true));
    const StepOutput out_fast = engine.step(0.10);
    EXPECT_NEAR(out_fast.command[0], 0.0, 1.0e-5);
    EXPECT_NEAR(engine.last_cbf_extra_margin_m(), 0.35, 1.0e-5);
    EXPECT_NEAR(engine.last_cbf_result().min_clearance_m, 1.20 - (0.25 + 0.35), 1.0e-4);
  }
}

TEST(ControllerEngineAuditTest, CustomOutdoorGoalTolerancesAndIgnoreGoalYaw) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = true;
    params.goal_pos_tol = 0.035;
    params.goal_yaw_tol = 0.08;
    params.ignore_goal_yaw = false;
    ASSERT_TRUE(engine.configure(params));

    StateVec goal = kX0;
    goal[0] = 0.0;
    goal[1] = 0.0;
    goal[2] = 0.0;
    engine.set_goal(goal);

    // 0.12 m position error, 0.20 rad yaw error: outside default 0.035 m / 0.08 rad.
    StateVec p = goal;
    p[0] = 0.12;
    p[2] = 0.20;
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));
    EXPECT_FALSE(engine.step(0.05).health.goal_latched);

    // Relaxed outdoor tolerances at runtime without recompiling headers.
    engine.set_goal_tolerances(0.15, 0.25, false, 1.5);
    ASSERT_TRUE(engine.on_odom(0.10, 0.10, true, p, zero_tw, true));
    const StepOutput latched = engine.step(0.10);
    EXPECT_TRUE(latched.health.goal_latched);

    // Ignore-yaw mode latches with large yaw error when inside position tolerance.
    StateVec p_yaw = goal;
    p_yaw[0] = 0.10;
    p_yaw[2] = 1.50;
    engine.set_goal_tolerances(0.15, 0.25, false, 1.5);
    ASSERT_TRUE(engine.on_odom(0.15, 0.15, true, p_yaw, zero_tw, true));
    EXPECT_FALSE(engine.step(0.15).health.goal_latched);

    engine.set_goal_tolerances(0.15, 0.25, true, 1.5);
    ASSERT_TRUE(engine.on_odom(0.20, 0.20, true, p_yaw, zero_tw, true));
    EXPECT_TRUE(engine.step(0.20).health.goal_latched);
  }
}

TEST(ControllerEngineAuditTest, ObstacleSortingSelectsClosestFourForOcp) {
  if constexpr (kNx >= 2 && kNu >= 1) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    ASSERT_TRUE(engine.configure(params));

    StateVec p = kX0;
    p[0] = 0.0;
    p[1] = 0.0;
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));

    // Unsorted 8 obstacles; closest 4 by surface distance are at x = 0.9, 1.4, 2.0, 2.6.
    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    const double xs[8] = {6.0, 2.6, 5.5, 0.9, 4.2, 2.0, 7.1, 1.4};
    for (std::size_t i = 0; i < 8U; ++i) {
      obs[i] = CbfObstacle{xs[i], 0.0, 0.30, 0.0, 0.0, true};
    }
    engine.set_cbf_obstacles(obs, 8U);

    const auto& packed = engine.ocp_obstacles();
    EXPECT_NEAR(packed[0], 0.9, 1.0e-9);
    EXPECT_NEAR(packed[5], 1.4, 1.0e-9);
    EXPECT_NEAR(packed[10], 2.0, 1.0e-9);
    EXPECT_NEAR(packed[15], 2.6, 1.0e-9);
  }
}

TEST(ControllerEngineAuditTest, UnifiedRobotRadiusSharedByOcpAndCbf) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_cbf_safety_filter = true;
    params.enable_goal_latch = false;
    params.enable_conformal_tube = false;
    params.enable_body_velocity_eso = false;
    params.robot_radius_m = 0.30;
    params.cbf_extra_margin_m = 0.05;
    ASSERT_TRUE(engine.configure(params));
    engine.set_braking_margin(false, 2.0, 0.08);
    engine.set_cbf_tuning(0.25, 1.5, 0.5);

    EXPECT_NEAR(engine.robot_radius_m(), 0.30, 1.0e-9);
    EXPECT_NEAR(engine.ocp_obstacle_clearance_base_m(), 0.35, 1.0e-9);
    EXPECT_NEAR(engine.cbf_lookahead_m(), 0.25, 1.0e-9);
    EXPECT_NEAR(engine.cbf_weights()[0], 1.5, 1.0e-9);
    EXPECT_NEAR(engine.cbf_weights()[1], 0.5, 1.0e-9);

    StateVec p = kX0;
    p.fill(0.0);
    engine.set_goal(p);
    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    obs[0] = CbfObstacle{1.50, 0.0, 0.35, 0.0, 0.0, true};
    engine.set_cbf_obstacles(obs, 1U);

    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));
    (void)engine.step(0.05);

    // Both OCP base clearance and CBF extra margin equal robot_radius_m + cbf_extra_margin_m = 0.35 m.
    EXPECT_NEAR(engine.last_cbf_extra_margin_m(), engine.ocp_obstacle_clearance_base_m(), 1.0e-9);
    EXPECT_NEAR(engine.last_cbf_result().min_clearance_m, 1.50 - (0.35 + 0.35), 1.0e-4);
  }
}

TEST(ControllerEngineAuditTest, SparsePlanArcLengthResamplingTracksSmoothly) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.enable_observer = false;
    params.enable_body_velocity_eso = false;
    ASSERT_TRUE(engine.configure(params));

    // 4 sparse waypoints spaced ~2.5 m apart (detour around y = +0.9 m).
    StateVec wp[4]{};
    for (auto& w : wp) w.fill(0.0);
    wp[0][0] = 0.0; wp[0][1] = 0.0; wp[0][2] = 0.0;
    wp[1][0] = 2.5; wp[1][1] = 0.9; wp[1][2] = 0.0;
    wp[2][0] = 5.0; wp[2][1] = 0.9; wp[2][2] = 0.0;
    wp[3][0] = 7.0; wp[3][1] = 0.0; wp[3][2] = 0.0;
    engine.set_plan(wp, 4U);

    StateVec p = wp[0];
    double t = 0.0;
    double max_y = 0.0;
    for (int k = 0; k < 20; ++k) {
      t += kDt;
      const std::array<double, 3> tw{engine.last_command()[0], 0.0, engine.last_command()[1]};
      ASSERT_TRUE(engine.on_odom(t, t, true, p, tw, true));
      const StepOutput out = engine.step(t);
      EXPECT_TRUE(std::isfinite(out.command[0]));
      EXPECT_TRUE(std::isfinite(out.command[1]));
      p = nominal_step(p, out.command, kNominalDisturbance);
      if (p[1] > max_y) max_y = p[1];
    }
    // Must advance smoothly along the first sparse segment toward +x and +y (not jump to terminal x=7, y=0).
    EXPECT_GT(p[0], 0.15);
    EXPECT_GT(max_y, 0.02);
  }
}

TEST(ControllerEngineAuditTest, DeadbandNoiseFloorAndCbfSkip) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_cbf_safety_filter = true;
    params.enable_goal_latch = false;
    params.enable_observer = false;
    params.enable_body_velocity_eso = false;
    params.deadband_noise_floor = 0.015;
    ASSERT_TRUE(engine.configure(params));
    InputVec db{};
    db.fill(0.0);
    db[0] = 0.12;
    db[1] = 0.12;
    engine.set_actuator_deadband(true, db);
    EXPECT_NEAR(engine.deadband_noise_floor(), 0.015, 1.0e-12);

    // 1. Sub-noise-floor tracking error -> deadband does NOT kick command up to 0.12.
    StateVec p{};
    p.fill(0.0);
    StateVec tiny_goal = p;
    tiny_goal[0] = 0.0005;
    engine.set_goal(tiny_goal);
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));
    const StepOutput out_tiny = engine.step(0.05);
    EXPECT_LT(std::abs(out_tiny.command[0]), 0.11);

    // 2. When CBF intervenes on a tight obstacle, deadband is skipped completely (both v and w).
    StateVec far_goal = p;
    far_goal[0] = 3.0;
    far_goal[1] = 0.2;
    engine.set_goal(far_goal);
    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    obs[0] = CbfObstacle{0.26, 0.0, 0.25, 0.0, 0.0, true};
    engine.set_cbf_obstacles(obs, 1U);
    ASSERT_TRUE(engine.on_odom(0.10, 0.10, true, p, zero_tw, true));
    const StepOutput out_cbf = engine.step(0.10);
    EXPECT_TRUE(out_cbf.health.cbf_intervened);
    EXPECT_LE(out_cbf.command[0], 1.0e-6);
  }
}

TEST(ControllerEngineAuditTest, SolveOverrunFaultAlignedWithOverrunLimit) {
  if constexpr (kNx >= 1 && kNu >= 1) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.solve_overrun_s = 1.0;  // Generous 1000 ms overrun limit.
    ASSERT_TRUE(engine.configure(params));

    StateVec p = kX0;
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));
    const StepOutput out_ok = engine.step(0.05);
    EXPECT_EQ(out_ok.safety.fault_mask & kFaultSolveOverrun, 0U);
    EXPECT_TRUE(out_ok.safety.safe_to_actuate);

    // Set impossibly tight overrun limit (1 nanosecond) -> triggers BOTH fallback AND kFaultSolveOverrun.
    params.solve_overrun_s = 1.0e-9;
    ASSERT_TRUE(engine.configure(params));
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));
    const StepOutput out_over = engine.step(0.05);
    EXPECT_TRUE(out_over.health.fallback_used);
    EXPECT_NE(out_over.safety.fault_mask & kFaultSolveOverrun, 0U);
    EXPECT_FALSE(out_over.safety.safe_to_actuate);
  }
}

TEST(ControllerEngineAuditTest, TiltGuardRejectsGravelRutImpulseAndLatchesSustainedRollover) {
  if constexpr (kNx >= 1 && kNu >= 1) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.solve_overrun_s = 1.0;
    ASSERT_TRUE(engine.configure(params));
    engine.set_tilt_guard_params(0.45, 0.30, 6, 2.5, 0.05);

    StateVec p = kX0;
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    double t = 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    engine.on_imu_tilt_sample(0.0, 0.0, 9.81, 0.0, 0.0, 0.05);
    StepOutput out = engine.step(t);
    EXPECT_EQ(out.safety.fault_mask, 0U);
    EXPECT_FALSE(engine.tilt_latched());

    // (a) 40 ms gravel-rut wheel bounce: base-frame a_z unloads to -0.6 m/s^2 (||a||=0.6, |0.6-9.81|>2.5).
    for (int k = 0; k < 4; ++k) {
      engine.on_imu_tilt_sample(0.0, 0.0, -0.6, 0.0, 0.0, 0.01);
    }
    t += 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    out = engine.step(t);
    EXPECT_EQ(out.safety.fault_mask & kFaultTiltExceeded, 0U);
    EXPECT_FALSE(engine.tilt_latched());
    EXPECT_NEAR(engine.pitch_rad(), 0.0, 1.0e-6);
    EXPECT_NEAR(engine.roll_rad(), 0.0, 1.0e-6);

    // Also verify a 40 ms 1g transient bounce (1 tick < 0.30 s) produces 0 faults and resets cleanly.
    t += 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    engine.on_imu_tilt_sample(-9.81 * std::sin(0.7854), 0.0, 9.81 * std::cos(0.7854), 0.0, 0.0, 0.04);
    out = engine.step(t);
    EXPECT_EQ(out.safety.fault_mask & kFaultTiltExceeded, 0U);
    EXPECT_FALSE(engine.tilt_latched());
    // Return flat -> debounce counter resets.
    for (int k = 0; k < 4; ++k) {
      t += 0.05;
      ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
      engine.on_imu_tilt_sample(0.0, 0.0, 9.81, 0.0, 0.0, 0.05);
      out = engine.step(t);
      EXPECT_EQ(out.safety.fault_mask & kFaultTiltExceeded, 0U);
    }

    // (b) Sustained 400 ms 45-deg tilt (8 ticks at 20 Hz) must latch kFaultTiltExceeded cleanly.
    const double ax_45 = -9.81 * std::sin(0.78539816339);
    const double az_45 = 9.81 * std::cos(0.78539816339);
    bool tripped = false;
    for (int k = 0; k < 8; ++k) {
      t += 0.05;
      ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
      engine.on_imu_tilt_sample(ax_45, 0.0, az_45, 0.0, 0.0, 0.05);
      out = engine.step(t);
      if ((out.safety.fault_mask & kFaultTiltExceeded) != 0U) {
        tripped = true;
      }
    }
    EXPECT_TRUE(tripped);
    EXPECT_TRUE(engine.tilt_latched());
    EXPECT_EQ(out.health.state, HealthState::ESTOP);
    EXPECT_FALSE(out.safety.safe_to_actuate);
    EXPECT_DOUBLE_EQ(out.command[0], 0.0);

    // (c) clear_tilt_fault() clears non-estop tilt latch cleanly once flat, without clearing external estop.
    for (int k = 0; k < 5; ++k) {
      engine.on_imu_tilt_sample(0.0, 0.0, 9.81, 0.0, 0.0, 0.05);
    }
    engine.clear_tilt_fault();
    EXPECT_FALSE(engine.tilt_latched());
    t += 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    out = engine.step(t);
    EXPECT_EQ(out.safety.fault_mask & kFaultTiltExceeded, 0U);
    EXPECT_TRUE(out.safety.safe_to_actuate);

    engine.set_external_estop(true);
    engine.clear_tilt_fault();
    t += 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    out = engine.step(t);
    EXPECT_NE(out.safety.fault_mask & kFaultEstopLatched, 0U);
  }
}

TEST(ControllerEngineAuditTest, TiltImuGuardFailsClosedOnMissingStaleNanAndZero) {
  if constexpr (kNx >= 1 && kNu >= 1) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.solve_overrun_s = 1.0;
    ASSERT_TRUE(engine.configure(params));
    engine.set_tilt_guard_params(0.45, 0.30, 6, 2.5, 0.05);
    engine.set_tilt_imu_guard(true, 0.50);

    StateVec p = kX0;
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    double t = 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    StepOutput out = engine.step(t);
    EXPECT_TRUE(engine.tilt_latched());
    EXPECT_TRUE(out.health.reason != nullptr && std::strcmp(out.health.reason, "tilt_imu_missing") == 0);
    EXPECT_EQ(out.health.state, HealthState::ESTOP);
    EXPECT_DOUBLE_EQ(out.command[0], 0.0);
    EXPECT_FALSE(out.safety.safe_to_actuate);

    engine.note_tilt_imu_ok(t, 0.0, 0.0);
    EXPECT_FALSE(engine.tilt_latched());
    t += 0.05;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    out = engine.step(t);
    EXPECT_FALSE(engine.tilt_latched());

    t += 0.60;
    ASSERT_TRUE(engine.on_odom(t, t, true, p, zero_tw, true));
    out = engine.step(t);
    EXPECT_TRUE(engine.tilt_latched());
    EXPECT_TRUE(out.health.reason != nullptr && std::strcmp(out.health.reason, "tilt_imu_stale") == 0);
    EXPECT_DOUBLE_EQ(out.command[0], 0.0);

    engine.note_tilt_imu_fault("tilt_imu_nan_accel");
    EXPECT_TRUE(engine.tilt_fault_reason() != nullptr && std::strcmp(engine.tilt_fault_reason(), "tilt_imu_nan_accel") == 0);
    engine.note_tilt_imu_ok(t, 0.0, 0.0);
    EXPECT_FALSE(engine.tilt_latched());

    engine.note_tilt_imu_fault("tilt_imu_zero_accel");
    EXPECT_TRUE(engine.tilt_latched());
    EXPECT_TRUE(engine.tilt_fault_reason() != nullptr && std::strcmp(engine.tilt_fault_reason(), "tilt_imu_zero_accel") == 0);
    engine.clear_tilt_fault();
    EXPECT_TRUE(engine.tilt_latched());
    engine.note_tilt_imu_ok(t + 0.01, 0.0, 0.0);
    EXPECT_FALSE(engine.tilt_latched());
  }
}

TEST(ControllerEngineAuditTest, HeadingBoundsUnboundedAndNanSanitization) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.enable_cbf_safety_filter = true;
    params.control_rate_hz = std::numeric_limits<double>::quiet_NaN();
    ASSERT_TRUE(engine.configure(params));

    // [B5] NaN control_rate_hz falls back to finite kDt.
    EXPECT_NEAR(engine.period_s(), kDt, 1.0e-12);

    // [A1] Heading box bounds remain widened even after tight live_state_bounds.
    StateVec tight_lo = kXMin;
    StateVec tight_hi = kXMax;
    tight_lo[2] = -3.14;
    tight_hi[2] = 3.14;
    engine.set_live_state_bounds(tight_lo, tight_hi);
    EXPECT_LE(engine.solver_state_min()[2], -1.0e5);
    EXPECT_GE(engine.solver_state_max()[2], 1.0e5);

    // [B2] step(NaN) and step(-Inf) fail closed to ODOM_TIMEOUT without poisoning timer.
    StateVec p{};
    p.fill(0.0);
    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p, zero_tw, true));
    const StepOutput out_nan = engine.step(std::numeric_limits<double>::quiet_NaN());
    EXPECT_EQ(out_nan.health.state, HealthState::ODOM_TIMEOUT);
    const StepOutput out_ninf = engine.step(-std::numeric_limits<double>::infinity());
    EXPECT_EQ(out_ninf.health.state, HealthState::ODOM_TIMEOUT);

    // [B3] Negative-radius obstacle is sanitized to inactive (no phantom CBF barrier).
    std::array<CbfObstacle, kMaxCbfObstacles> obs{};
    obs[0] = CbfObstacle{0.10, 0.0, -1.0, 0.0, 0.0, true};
    engine.set_cbf_obstacles(obs, 1U);
    ASSERT_TRUE(engine.on_odom(0.10, 0.10, true, p, zero_tw, true));
    ASSERT_TRUE(engine.on_odom(0.15, 0.15, true, p, zero_tw, true));
    ASSERT_TRUE(engine.on_odom(0.20, 0.20, true, p, zero_tw, true));
    const StepOutput out_ok = engine.step(0.20);
    EXPECT_FALSE(out_ok.health.cbf_intervened);
  }
}

TEST(ControllerEngineAuditTest, HairpinLocalArcLengthWindowPreventsTeleport) {
  if constexpr (kIsUnicycleLike && !kHoverSafe && kNx >= 3 && kNu >= 2) {
    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.enable_observer = false;
    params.enable_body_velocity_eso = false;
    ASSERT_TRUE(engine.configure(params));

    // Hairpin U-turn: outbound y=0 (s in [0, 4]), turn (s in [4, 4.4]), return y=0.4 (s in [4.4, 8.4]).
    StateVec wp[4]{};
    for (auto& w : wp) w.fill(0.0);
    wp[0][0] = 0.0; wp[0][1] = 0.0;
    wp[1][0] = 4.0; wp[1][1] = 0.0;
    wp[2][0] = 4.0; wp[2][1] = 0.4;
    wp[3][0] = 0.0; wp[3][1] = 0.4;
    engine.set_plan(wp, 4U);

    const std::array<double, 3> zero_tw{0.0, 0.0, 0.0};
    StateVec p0 = wp[0];
    p0[0] = 0.5; p0[1] = 0.0;
    ASSERT_TRUE(engine.on_odom(0.05, 0.05, true, p0, zero_tw, true));
    (void)engine.step(0.05);
    EXPECT_NEAR(engine.last_plan_s(), 0.5, 0.1);

    // Perturb laterally to y=0.25 (geometrically closer to return leg y=0.4 at s=7.4 than outbound y=0 at s=1.0).
    // Local window [last_s - 0.5, last_s + 2.5] MUST keep s on the outbound leg (~1.0), NOT teleport to ~7.4!
    StateVec p1 = wp[0];
    p1[0] = 1.0; p1[1] = 0.25;
    ASSERT_TRUE(engine.on_odom(0.10, 0.10, true, p1, zero_tw, true));
    (void)engine.step(0.10);
    EXPECT_LT(engine.last_plan_s(), 2.5);
    EXPECT_GT(engine.last_plan_s(), 0.5);
  }
}

TEST(ControllerEngineAuditTest, LargeWorldOdomUnboundedPositionSolve) {
  if constexpr (kUnboundedWorldXY && !kHoverSafe && kNx >= 3 && kNu >= 1) {
    // Metadata & default bounds for world XY (and wrapping heading) must be widened to +-1e6.
    EXPECT_LE(kXMin[0], -1.0e6);
    EXPECT_GE(kXMax[0], 1.0e6);
    EXPECT_LE(kXMin[1], -1.0e6);
    EXPECT_GE(kXMax[1], 1.0e6);
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      EXPECT_LE(kXMin[static_cast<std::size_t>(kHeadingIndex)], -1.0e6);
      EXPECT_GE(kXMax[static_cast<std::size_t>(kHeadingIndex)], 1.0e6);
    }

    ControllerEngine engine;
    ControllerParams params{};
    params.enable_goal_latch = false;
    params.enable_observer = false;
    params.enable_body_velocity_eso = false;
    params.enable_cbf_safety_filter = false;
    ASSERT_TRUE(engine.configure(params));

    // Tightening live state bounds to +-50 m / +-100 rad must keep world XY and heading unbounded.
    StateVec tight_lo = kXMin;
    StateVec tight_hi = kXMax;
    tight_lo[0] = -50.0;
    tight_hi[0] = 50.0;
    tight_lo[1] = -50.0;
    tight_hi[1] = 50.0;
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      tight_lo[static_cast<std::size_t>(kHeadingIndex)] = -100.0;
      tight_hi[static_cast<std::size_t>(kHeadingIndex)] = 100.0;
    }
    engine.set_live_state_bounds(tight_lo, tight_hi);
    EXPECT_LE(engine.solver_state_min()[0], -1.0e6);
    EXPECT_GE(engine.solver_state_max()[0], 1.0e6);
    EXPECT_LE(engine.solver_state_min()[1], -1.0e6);
    EXPECT_GE(engine.solver_state_max()[1], 1.0e6);
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      EXPECT_LE(engine.solver_state_min()[static_cast<std::size_t>(kHeadingIndex)], -1.0e6);
      EXPECT_GE(engine.solver_state_max()[static_cast<std::size_t>(kHeadingIndex)], 1.0e6);
    }

    // Solve far outside the old +-50 m box at odom = (250.0, -180.0) toward (254.0, -180.0).
    StateVec p = kX0;
    p[0] = 250.0;
    p[1] = -180.0;
    if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
      p[static_cast<std::size_t>(kHeadingIndex)] = 0.0;
    }
    if constexpr ((kIsIcrLagged || kIsAccelInputDiffDrive || kIsAckermannLagged) && kNx >= 5) {
      p[3] = 0.0;
      p[4] = 0.0;
    } else if constexpr (kIsOmniMecanum && kNx >= 6) {
      p[3] = 0.0;
      p[4] = 0.0;
      p[5] = 0.0;
    }
    StateVec goal = p;
    goal[0] = 254.0;
    goal[1] = -180.0;
    engine.set_goal(goal);

    double t = 0.0;
    double max_u0 = -1.0e9;
    for (int k = 0; k < 20; ++k) {
      t += kDt;
      const double vx_meas = (kNx >= 4 && (kIsIcrLagged || kIsAccelInputDiffDrive || kIsAckermannLagged || kIsOmniMecanum))
                                 ? p[3]
                                 : 0.0;
      const double wz_meas = (kNx >= 5 && (kIsIcrLagged || kIsAccelInputDiffDrive))
                                 ? p[4]
                                 : ((kIsOmniMecanum && kNx >= 6) ? p[5] : 0.0);
      ASSERT_TRUE(engine.on_odom(t, t, true, p, {vx_meas, 0.0, wz_meas}, true));
      const StepOutput out = engine.step(t);
      EXPECT_EQ(out.health.state, HealthState::OK);
      EXPECT_EQ(out.health.solver_status, 0);
      EXPECT_EQ(out.health.fallback_count, 0U);
      max_u0 = std::max(max_u0, out.command[0]);
      p = nominal_step(p, out.command, kNominalDisturbance, 1.0);
      if constexpr (kHeadingIndex >= 0 && static_cast<std::size_t>(kHeadingIndex) < kNx) {
        p[static_cast<std::size_t>(kHeadingIndex)] = wrap_angle(p[static_cast<std::size_t>(kHeadingIndex)]);
      }
    }
    EXPECT_GT(max_u0, 0.25);
    EXPECT_GT(p[0], 250.25);
  }
}
