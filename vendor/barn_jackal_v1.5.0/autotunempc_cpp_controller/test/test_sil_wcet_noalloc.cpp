// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <new>
#include <sstream>
#include <vector>

#include "autotunempc_core/controller_engine.hpp"
#include "autotunempc_core/observer.hpp"
#include "autotunempc_core/residual_model.hpp"
#include "autotunempc_core/skid_steer_odom.hpp"

namespace {
thread_local bool g_track_allocs = false;
thread_local std::size_t g_alloc_count = 0;
}  // namespace

void* operator new(std::size_t size) {
  if (g_track_allocs) {
    ++g_alloc_count;
  }
  void* ptr = std::malloc(size == 0 ? 1U : size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

void* operator new[](std::size_t size) {
  if (g_track_allocs) {
    ++g_alloc_count;
  }
  void* ptr = std::malloc(size == 0 ? 1U : size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

void operator delete(void* ptr) noexcept {
  std::free(ptr);
}

void operator delete[](void* ptr) noexcept {
  std::free(ptr);
}

void operator delete(void* ptr, std::size_t) noexcept {
  std::free(ptr);
}

void operator delete[](void* ptr, std::size_t) noexcept {
  std::free(ptr);
}

using namespace autotunempc;

TEST(SilWcetNoAllocTest, ZeroHeapAllocationsAndWcetWithinBudgetOver50Ticks) {
  ControllerEngine engine;
  ControllerParams params{};
  ASSERT_TRUE(engine.configure(params));

  StateVec state = kX0;
  std::array<double, 3> twist{0.0, 0.0, 0.0};
  engine.set_goal(kXRef);

  // Warm up 3 ticks before arming allocation counter and timing stats.
  double t = 0.0;
  for (int k = 0; k < 3; ++k) {
    t += kDt;
    ASSERT_TRUE(engine.on_odom(t, t, true, state, twist, true));
    const auto out = engine.step(t);
    ASSERT_TRUE(all_finite_input(out.command));
    state = nominal_step(state, out.command, kNominalDisturbance);
  }

  std::array<double, 50> solve_ms{};
  char json_buf[640];

  // Arm strict zero-allocation guard across 50 closed-loop step() + health JSON format calls!
  g_alloc_count = 0;
  g_track_allocs = true;
  for (std::size_t k = 0; k < 50; ++k) {
    t += kDt;
    const bool ok_odom = engine.on_odom(t, t, true, state, twist, true);
    const StepOutput out = engine.step(t);
    const std::size_t n = format_health_json(out.health, json_buf, sizeof(json_buf));
    solve_ms[k] = out.health.solve_ms;
    state = nominal_step(state, out.command, kNominalDisturbance);
    if (!ok_odom || n == 0 || !all_finite_input(out.command) ||
        out.health.solver_status != 0 || out.health.fallback_used) {
      g_track_allocs = false;
      FAIL() << "Invalid odom/output/json/status during zero-alloc loop at tick " << k;
    }
  }
  g_track_allocs = false;

  EXPECT_EQ(g_alloc_count, 0U) << "Detected " << g_alloc_count
                               << " heap allocations inside real-time step()/format_health_json() hot path!";
  EXPECT_NE(std::strstr(json_buf, "\"state\":"), nullptr);

  std::array<double, 50> sorted = solve_ms;
  std::sort(sorted.begin(), sorted.end());
  double sum = 0.0;
  for (double v : solve_ms) sum += v;
  const double mean_ms = sum / 50.0;
  const double p95_ms = sorted[47];
  const double wcet_ms = sorted[49];
  const double budget_ms = kDt * 1000.0;

  std::printf(
      "[BENCH %s] 50 ticks: mean=%.3f ms p95=%.3f ms wcet=%.3f ms budget=%.1f ms allocs=%zu\n",
      engine.backend_name(),
      mean_ms,
      p95_ms,
      wcet_ms,
      budget_ms,
      g_alloc_count);

  EXPECT_LT(p95_ms, budget_ms);
  EXPECT_LT(wcet_ms, budget_ms * 1.5);
}

TEST(SilWcetNoAllocTest, ZeroHeapAllocationsWithCbfAciAndLongBaseFrameOver50Ticks) {
  ControllerEngine engine;
  ControllerParams params{};
  params.enable_cbf_safety_filter = true;
  params.enable_conformal_tube = true;
  params.enable_stamp_latency_comp = true;
  params.obstacle_q_soften = 0.6;
  params.curvature_rd_boost = 1.8;
  // 31-character TF frame (>15-char SSO threshold in libstdc++/libc++).
  constexpr const char* kLongFrame = "turtlebot4_ns_01/base_footprint";
  params.set_base_frame(kLongFrame);
  ASSERT_TRUE(engine.configure(params));
  EXPECT_EQ(std::strcmp(engine.base_frame(), kLongFrame), 0);

  StateVec state = kX0;
  std::array<double, 3> twist{0.0, 0.0, 0.0};
  engine.set_goal(kXRef);

  std::array<CbfObstacle, kMaxCbfObstacles> obs{};
  obs[0] = CbfObstacle{
      (kNx >= 1 ? state[0] + 0.65 : 0.65),
      (kNx >= 2 ? state[1] + 0.12 : 0.12),
      0.22,
      -0.05,
      0.0,
      true};
  obs[1] = CbfObstacle{
      (kNx >= 1 ? state[0] + 1.20 : 1.20),
      (kNx >= 2 ? state[1] - 0.18 : -0.18),
      0.22,
      0.0,
      0.0,
      true};
  engine.set_cbf_obstacles(obs, 2U);

  double t = 0.0;
  for (int k = 0; k < 3; ++k) {
    t += kDt;
    ASSERT_TRUE(engine.on_odom(t, t - 0.01, true, state, twist, true));
    const auto out = engine.step(t);
    ASSERT_TRUE(all_finite_input(out.command));
    state = nominal_step(state, out.command, kNominalDisturbance);
  }

  std::array<double, 50> solve_ms{};
  char json_buf[640];

  g_alloc_count = 0;
  g_track_allocs = true;
  for (std::size_t k = 0; k < 50; ++k) {
    t += kDt;
    engine.set_cbf_obstacles(obs, 2U);
    const bool ok_odom = engine.on_odom(t, t - 0.01, true, state, twist, true);
    const StepOutput out = engine.step(t);
    const std::size_t n = format_health_json(out.health, json_buf, sizeof(json_buf));
    solve_ms[k] = out.health.solve_ms;
    state = nominal_step(state, out.command, kNominalDisturbance);
    if (!ok_odom || n == 0 || !all_finite_input(out.command) ||
        std::strcmp(out.health.base_frame, kLongFrame) != 0) {
      g_track_allocs = false;
      FAIL() << "Invalid odom/output/frame during CBF+ACI zero-alloc loop at tick " << k;
    }
  }
  g_track_allocs = false;

  EXPECT_EQ(g_alloc_count, 0U)
      << "Detected " << g_alloc_count
      << " heap allocations inside CBF+ACI+long-base_frame real-time loop!";

  std::array<double, 50> sorted = solve_ms;
  std::sort(sorted.begin(), sorted.end());
  const double p95_ms = sorted[47];
  const double wcet_ms = sorted[49];
  const double budget_ms = kDt * 1000.0;
  EXPECT_LT(p95_ms, budget_ms);
  EXPECT_LT(wcet_ms, budget_ms * 1.5);
}

TEST(SilWcetNoAllocTest, ResidualModelZeroAllocOodAndOverhead) {
  StateVec r_out{};
  std::array<double, 1000> eval_us{};
  double last_g = 0.0;
  g_alloc_count = 0;
  g_track_allocs = true;
  for (std::size_t k = 0; k < 1000; ++k) {
    const auto t0 = std::chrono::steady_clock::now();
    const double g = ResidualModel::eval(kX0.data(), kHoverCommand.data(), r_out.data());
    const auto t1 = std::chrono::steady_clock::now();
    last_g = g;
    eval_us[k] = std::chrono::duration<double, std::micro>(t1 - t0).count();
    if (!std::isfinite(g) || g < 0.0 || g > 1.0) {
      g_track_allocs = false;
      FAIL() << "Invalid residual gate " << g;
    }
    for (std::size_t i = 0; i < kNx; ++i) {
      if (!std::isfinite(r_out[i])) {
        g_track_allocs = false;
        FAIL() << "Non-finite residual output";
      }
    }
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U) << "ResidualModel::eval performed heap allocations!";

  // Strict OOD excursion -> must decay identically to 0.0
  StateVec x_ood = kX0;
  InputVec u_ood = kHoverCommand;
  for (std::size_t i = 0; i < kNx; ++i) {
    x_ood[i] += 1.0e4;
  }
  for (std::size_t i = 0; i < kNu; ++i) {
    u_ood[i] += 1.0e4;
  }
  StateVec r_ood{};
  const double g_ood = ResidualModel::eval(x_ood.data(), u_ood.data(), r_ood.data());
  EXPECT_DOUBLE_EQ(g_ood, 0.0);
  for (std::size_t i = 0; i < kNx; ++i) {
    EXPECT_DOUBLE_EQ(r_ood[i], 0.0);
  }

  // Non-finite guard -> must return 0.0 safely
  StateVec x_nan = kX0;
  x_nan[0] = std::numeric_limits<double>::quiet_NaN();
  StateVec r_nan{};
  const double g_nan = ResidualModel::eval(x_nan.data(), kHoverCommand.data(), r_nan.data());
  EXPECT_DOUBLE_EQ(g_nan, 0.0);
  for (std::size_t i = 0; i < kNx; ++i) {
    EXPECT_DOUBLE_EQ(r_nan[i], 0.0);
  }

  std::array<double, 1000> sorted = eval_us;
  std::sort(sorted.begin(), sorted.end());
  double sum = 0.0;
  for (double v : eval_us) {
    sum += v;
  }
  std::printf(
      "[BENCH_RESIDUAL enabled=%d gate=%.3f] 1000 evals: mean=%.3f us p95=%.3f us wcet=%.3f us (N=%zu tick_est=%.3f us) allocs=%zu\n",
      kEnableResidualDynamics ? 1 : 0,
      last_g,
      sum / 1000.0,
      sorted[949],
      sorted[999],
      kHorizon,
      (sum / 1000.0) * static_cast<double>(kHorizon),
      g_alloc_count);
}

TEST(SilWcetNoAllocTest, ZeroHeapAllocationsWithTerrainAdaptationAndSkidSteerOdom) {
  ControllerEngine engine;
  ControllerParams params{};
  params.enable_online_terrain_adaptation = true;
  params.enable_observer = true;
  ASSERT_TRUE(engine.configure(params));

  SkidSteerOdomEstimator odom;
  SkidSteerOdomConfig ocfg{};
  odom.configure(ocfg);

  StateVec state = kX0;
  std::array<double, 3> twist{0.0, 0.0, 0.0};
  engine.set_goal(kXRef);

  double t = 0.0;
  for (int k = 0; k < 3; ++k) {
    t += kDt;
    engine.on_imu_sample(twist[2], 9.81, true);
    ASSERT_TRUE(engine.on_odom(t, t, true, state, twist, true));
    const auto out = engine.step(t);
    ASSERT_TRUE(all_finite_input(out.command));
    state = nominal_step(state, out.command, kNominalDisturbance, out.health.alpha_terrain);
  }

  char json_buf[640];
  g_alloc_count = 0;
  g_track_allocs = true;
  for (std::size_t k = 0; k < 50; ++k) {
    t += kDt;
    const double v_ref = (kNx >= 4) ? state[3] : 0.6;
    const double w_ref = (kNx >= 5) ? state[4] : 0.3;
    const auto od = odom.update_4wheel(
        v_ref - 0.21 * w_ref, v_ref - 0.21 * w_ref, v_ref + 0.21 * w_ref, v_ref + 0.21 * w_ref,
        w_ref, 0.0, 0.0, 9.81, kDt, engine.alpha_terrain());
    engine.on_imu_sample(od.omega_z, 9.81, true);
    const bool ok_odom = engine.on_odom(t, t, true, state, {od.vx, od.vy, od.omega_z}, true);
    const StepOutput out = engine.step(t);
    const std::size_t n = format_health_json(out.health, json_buf, sizeof(json_buf));
    state = nominal_step(state, out.command, kNominalDisturbance, out.health.alpha_terrain);
    if (!ok_odom || n == 0 || !all_finite_input(out.command) || !std::isfinite(od.cov_vx)) {
      g_track_allocs = false;
      FAIL() << "Invalid output during terrain-adaptation + SkidSteerOdom zero-alloc loop at tick " << k;
    }
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U)
      << "Detected " << g_alloc_count
      << " heap allocations inside terrain-adaptation + SkidSteerOdom hot loop!";
  EXPECT_NE(std::strstr(json_buf, "\"alpha_terrain\":"), nullptr);
}
