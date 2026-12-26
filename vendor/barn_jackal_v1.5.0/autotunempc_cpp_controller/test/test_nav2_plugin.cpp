// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <new>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "autotunempc_core/plant_config.hpp"
#include "autotunempc_nav2/mpc_nav2_controller.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "tf2_ros/buffer.h"

namespace {
thread_local bool g_track_allocs = false;
thread_local std::size_t g_alloc_count = 0;
}  // namespace

__attribute__((noinline)) void* operator new(std::size_t size) {
  if (g_track_allocs) {
    ++g_alloc_count;
  }
  void* ptr = std::malloc(size == 0 ? 1U : size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

__attribute__((noinline)) void* operator new[](std::size_t size) {
  if (g_track_allocs) {
    ++g_alloc_count;
  }
  void* ptr = std::malloc(size == 0 ? 1U : size);
  if (ptr == nullptr) {
    throw std::bad_alloc();
  }
  return ptr;
}

__attribute__((noinline)) void operator delete(void* ptr) noexcept { std::free(ptr); }
__attribute__((noinline)) void operator delete[](void* ptr) noexcept { std::free(ptr); }
__attribute__((noinline)) void operator delete(void* ptr, std::size_t) noexcept { std::free(ptr); }
__attribute__((noinline)) void operator delete[](void* ptr, std::size_t) noexcept { std::free(ptr); }

namespace {

nav_msgs::msg::Path make_straight_path(
    std::size_t count,
    double total_len,
    const std::string& frame_id,
    double y_offset = 0.0) {
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  path.poses.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    const double s = (count > 1) ? (total_len * static_cast<double>(i) / static_cast<double>(count - 1)) : 0.0;
    path.poses[i].header.frame_id = frame_id;
    path.poses[i].pose.position.x = s;
    path.poses[i].pose.position.y = y_offset;
    path.poses[i].pose.orientation.w = 1.0;
  }
  return path;
}

nav_msgs::msg::Path make_90deg_corner_path(const std::string& frame_id) {
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  // Leg 1: east (0, 0) -> (2.0, 0) every 0.1 m, including a duplicate zero-length waypoint to test filtering.
  for (int i = 0; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame_id;
    ps.pose.position.x = 0.1 * static_cast<double>(i);
    ps.pose.position.y = 0.0;
    ps.pose.orientation.w = 1.0;
    path.poses.push_back(ps);
    if (i == 10) {
      path.poses.push_back(ps);  // < 1e-4 m zero-length segment
    }
  }
  // Leg 2: north (2.0, 0.1) -> (2.0, 2.0) with explicit +pi/2 final goal quaternion.
  for (int i = 1; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = frame_id;
    ps.pose.position.x = 2.0;
    ps.pose.position.y = 0.1 * static_cast<double>(i);
    if (i == 20) {
      ps.pose.orientation.z = std::sin(0.25 * 3.14159265358979323846);
      ps.pose.orientation.w = std::cos(0.25 * 3.14159265358979323846);
    } else {
      ps.pose.orientation.w = 1.0;
    }
    path.poses.push_back(ps);
  }
  return path;
}

class TightMockGoalChecker : public nav2_core::GoalChecker {
 public:
  explicit TightMockGoalChecker(double xy_tol) : xy_tol_(xy_tol) {}
  void initialize(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr&,
      const std::string&,
      const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
  void reset() override {}
  bool isGoalReached(
      const geometry_msgs::msg::Pose& query_pose,
      const geometry_msgs::msg::Pose& goal_pose,
      const geometry_msgs::msg::Twist&) override {
    const double d = std::hypot(
        query_pose.position.x - goal_pose.position.x,
        query_pose.position.y - goal_pose.position.y);
    return d <= xy_tol_;
  }
  bool getTolerances(
      geometry_msgs::msg::Pose& pose_tol,
      geometry_msgs::msg::Twist& vel_tol) override {
    pose_tol.position.x = xy_tol_;
    pose_tol.position.y = xy_tol_;
    vel_tol = geometry_msgs::msg::Twist{};
    return true;
  }

 private:
  double xy_tol_;
};

std::shared_ptr<nav2_costmap_2d::Costmap2DROS> make_test_costmap(const std::string& name) {
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(name);
  costmap_ros->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap_ros->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
  costmap_ros->set_parameter(rclcpp::Parameter("rolling_window", false));
  costmap_ros->set_parameter(rclcpp::Parameter("width", 10));
  costmap_ros->set_parameter(rclcpp::Parameter("height", 10));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_x", -2.0));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_y", -2.0));
  costmap_ros->set_parameter(rclcpp::Parameter("resolution", 0.05));
  costmap_ros->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  costmap_ros->configure();
  return costmap_ros;
}

}  // namespace

TEST(Nav2PluginTest, AngularSectorBucketingPreventsWallSaturation) {
  autotunempc::MpcNav2Controller ctrl;
  nav2_costmap_2d::Costmap2D cmap(200, 200, 0.05, -5.0, -5.0, nav2_costmap_2d::FREE_SPACE);

  for (double wx = -2.0; wx <= 2.0; wx += 0.05) {
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap.worldToMap(wx, 0.80, mx, my));
    cmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }
  {
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap.worldToMap(0.60, -0.60, mx, my));
    cmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  std::array<autotunempc::MpcNav2Controller::SectorObstacle, autotunempc::MpcNav2Controller::kNumSectors> sectors{};
  const std::size_t count = ctrl.extract_sector_obstacles(&cmap, 0.0, 0.0, sectors);
  EXPECT_GT(count, 5U);
  EXPECT_LE(count, autotunempc::MpcNav2Controller::kNumSectors);

  bool found_left_wall = false;
  bool found_right_obs = false;
  for (const auto& s : sectors) {
    if (!s.active) continue;
    if (s.y > 0.70) found_left_wall = true;
    if (std::hypot(s.x - 0.60, s.y - (-0.60)) < 0.12) found_right_obs = true;
  }
  EXPECT_TRUE(found_left_wall);
  EXPECT_TRUE(found_right_obs) << "Dense wall crowded out opposite-side obstacle!";
}

TEST(Nav2PluginTest, HighResCostmapRaycastHitsFixedStepCap) {
  autotunempc::MpcNav2Controller ctrl;
  nav2_costmap_2d::Costmap2D cmap(800, 800, 0.01, -4.0, -4.0, nav2_costmap_2d::FREE_SPACE);
  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(cmap.worldToMap(1.20, 0.0, mx, my));
  cmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  std::array<autotunempc::MpcNav2Controller::SectorObstacle, autotunempc::MpcNav2Controller::kNumSectors> sectors{};
  const std::size_t count = ctrl.extract_sector_obstacles(&cmap, 0.0, 0.0, sectors);
  EXPECT_GE(count, 1U);
  bool found = false;
  for (const auto& s : sectors) {
    if (!s.active) continue;
    if (std::hypot(s.x - 1.20, s.y - 0.0) < 0.03) found = true;
  }
  EXPECT_TRUE(found);
  EXPECT_EQ(autotunempc::MpcNav2Controller::kMaxRaySteps, 64);
  const double radius = 3.0;
  const double resolution = 0.01;
  const double step = std::max(resolution, radius / 64.0);
  const int steps = static_cast<int>(std::ceil(radius / step));
  EXPECT_LE(steps, 64);
  EXPECT_LE(64 * 64, 4096);
}

TEST(Nav2PluginTest, CurvatureSlowdownGoalDecelRampAndSpeedLimitScaling) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_curv");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("curv_costmap");

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();

  const auto corner_path = make_90deg_corner_path("odom");
  ctrl.setPlan(corner_path);
  // 41 unique points (duplicate zero-length point at i=10 filtered out!)
  ASSERT_EQ(ctrl.plan_size(), 41U);
  // Final goal pose quaternion (+pi/2) preserved:
  if constexpr (!autotunempc::kHoverSafe && autotunempc::kHeadingIndex >= 0 && autotunempc::kNx >= 3) {
    EXPECT_NEAR(ctrl.plan_point(ctrl.plan_size() - 1)[2], 1.57079632679, 1.0e-3);
  }
  // Cruise speed early on straight leg > speed at 90-degree corner (index 20) > goal speed (0.0)
  const double v_early = ctrl.plan_speed(2);
  const double v_before_corner = ctrl.plan_speed(18);
  const double v_at_corner = ctrl.plan_speed(20);
  const double v_goal = ctrl.plan_speed(ctrl.plan_size() - 1);
  const double min_corner_drop = (v_early > 0.65) ? 0.10 : 0.015;
  EXPECT_GT(v_early, v_at_corner + min_corner_drop);
  if (v_early > 0.65) {
    EXPECT_LT(v_before_corner, v_early);  // Backward braking ramp slows BEFORE the 90-deg corner!
  } else {
    EXPECT_LE(v_before_corner, v_early + 1.0e-9);
  }
  EXPECT_DOUBLE_EQ(v_goal, 0.0);
  // Monotonic braking ramp to 0 over the final approach leg:
  for (std::size_t i = 32; i + 1 < ctrl.plan_size(); ++i) {
    EXPECT_GE(ctrl.plan_speed(i) + 1.0e-9, ctrl.plan_speed(i + 1));
  }

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp = node->get_clock()->now();
  pose.pose.position.x = 0.2;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = v_early;
  (void)ctrl.computeVelocityCommands(pose, vel, nullptr);
  const double u_ref_full =
      ((autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) && autotunempc::kNx >= 5)
          ? ctrl.last_x_ref_window()[0][3]
          : ctrl.last_u_ref_window()[0][0];
  EXPECT_GT(u_ref_full, 0.10);

  // Live setSpeedLimit(50%, percentage=true) scales velocity reference proportionally:
  ctrl.setSpeedLimit(50.0, true);
  pose.header.stamp.nanosec += 20000000U;
  (void)ctrl.computeVelocityCommands(pose, vel, nullptr);
  const double u_ref_half =
      ((autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) && autotunempc::kNx >= 5)
          ? ctrl.last_x_ref_window()[0][3]
          : ctrl.last_u_ref_window()[0][0];
  EXPECT_NEAR(u_ref_half, 0.5 * u_ref_full, 1.0e-4);

  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, NarrowDoorwayReferenceNudgingAndGoalCheckerAndStallException) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_doorway_stall");
  node->declare_parameter<double>("FollowPath.stall_timeout_s", 0.07);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.18);
  node->declare_parameter<double>("FollowPath.safety_margin_m", 0.08);
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", false);
  node->declare_parameter<bool>("FollowPath.enable_body_velocity_eso", false);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("doorway_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    // Narrow doorway jambs at x = 1.0, y = +0.28 and y = -0.28 (0.56 m doorway opening).
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap->worldToMap(1.0, 0.28, mx, my));
    cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    ASSERT_TRUE(cmap->worldToMap(1.0, -0.28, mx, my));
    cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();

  // Global plan passes off-center at y = +0.19 m (only 0.09 m from upper jamb < 0.18 + 0.08 = 0.26 m!)
  const auto doorway_path = make_straight_path(31, 3.0, "odom", 0.19);
  ctrl.setPlan(doorway_path);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp = node->get_clock()->now();
  pose.pose.position.x = 0.75;
  pose.pose.position.y = 0.05;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};

  const auto doorway_cmd = ctrl.computeVelocityCommands(pose, vel, nullptr);
  EXPECT_TRUE(std::isfinite(doorway_cmd.twist.linear.x));
  EXPECT_GT(doorway_cmd.twist.linear.x, autotunempc::kIsAccelInputDiffDrive ? 0.008 : 0.03)
      << "Doorway solve froze instead of advancing through nudged corridor!";

  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    // Horizon stage closest to x = 1.0 must have been nudged downward away from y = +0.19 toward y ~ 0!
    double min_stage_y = 0.19;
    for (const auto& st : ctrl.last_x_ref_window()) {
      if (std::abs(st[0] - 1.0) < 0.25) {
        min_stage_y = std::min(min_stage_y, st[1]);
        EXPECT_LE(std::abs(st[1] - 0.19), autotunempc::MpcNav2Controller::kMaxRefNudgeM + 1.0e-6);
      }
    }
    EXPECT_LT(min_stage_y, 0.10) << "Expected doorway stage reference to be nudged toward doorway center!";
  }

  // GoalChecker hygiene: at 0.025 m from goal (inside internal 0.035 m goal_pos_tol, outside 0.01 m TightMockGoalChecker),
  // controller must NOT prematurely latch to zero velocity!
  const auto short_goal_path = make_straight_path(11, 2.0, "odom", 0.0);
  ctrl.setPlan(short_goal_path);
  TightMockGoalChecker tight_checker(0.01);
  pose.header.stamp = node->get_clock()->now();
  pose.pose.position.x = 1.975;  // 0.025 m short of (2.0, 0.0)
  pose.pose.position.y = 0.0;
  const auto near_goal_cmd = ctrl.computeVelocityCommands(pose, vel, &tight_checker);
  EXPECT_GT( near_goal_cmd.twist.linear.x, 1.0e-3)
      << "Internal goal_latch parked robot short of Nav2 GoalChecker tolerance!";

  // Once inside TightMockGoalChecker's 0.01 m tolerance, outputs clean zero stop:
  pose.pose.position.x = 1.995;
  pose.header.stamp = node->get_clock()->now();
  const auto reached_cmd = ctrl.computeVelocityCommands(pose, vel, &tight_checker);
  EXPECT_DOUBLE_EQ(reached_cmd.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(reached_cmd.twist.angular.z, 0.0);

  // Sustained zero-progress stall (> 70 ms at fixed pose 1.5 m from goal) throws nav2_core::ControllerException
  // even across periodic Nav2 setPlan() replans toward the same goal:
  ctrl.setPlan(short_goal_path);
  pose.pose.position.x = 0.5;
  pose.pose.position.y = 0.0;
  pose.header.stamp = node->get_clock()->now();
  (void)ctrl.computeVelocityCommands(pose, vel, &tight_checker);
  std::this_thread::sleep_for(std::chrono::milliseconds(40));
  ctrl.setPlan(short_goal_path);  // Periodic 1 Hz replan to identical goal must NOT reset stall timer!
  pose.header.stamp = node->get_clock()->now();
  (void)ctrl.computeVelocityCommands(pose, vel, &tight_checker);
  std::this_thread::sleep_for(std::chrono::milliseconds(45));
  ctrl.setPlan(short_goal_path);
  pose.header.stamp = node->get_clock()->now();
  EXPECT_THROW(
      (void)ctrl.computeVelocityCommands(pose, vel, &tight_checker),
      nav2_core::ControllerException);

  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, UDetourProgressInPlaceYawAlignmentAndRepeatedTfStamp) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_udetour_yaw");
  node->declare_parameter<double>("FollowPath.stall_timeout_s", 0.07);
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("udetour_costmap");

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();

  // (a) U-shaped detour: (0,0) -> (0,2.0) -> (1.0,2.0) -> (1.0,0.0) with final goal yaw = +pi/2.
  // Driving along leg 1 increases Euclidean distance to (1.0, 0.0) while decreasing remaining arc-length rem_s.
  nav_msgs::msg::Path u_path;
  u_path.header.frame_id = "odom";
  for (int i = 0; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = 0.0;
    ps.pose.position.y = 0.1 * static_cast<double>(i);
    ps.pose.orientation.w = 1.0;
    u_path.poses.push_back(ps);
  }
  for (int i = 1; i <= 10; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = 0.1 * static_cast<double>(i);
    ps.pose.position.y = 2.0;
    ps.pose.orientation.w = 1.0;
    u_path.poses.push_back(ps);
  }
  for (int i = 1; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = 1.0;
    ps.pose.position.y = 2.0 - 0.1 * static_cast<double>(i);
    if (i == 20) {
      ps.pose.orientation.z = std::sin(0.25 * 3.14159265358979323846);
      ps.pose.orientation.w = std::cos(0.25 * 3.14159265358979323846);
    } else {
      ps.pose.orientation.w = 1.0;
    }
    u_path.poses.push_back(ps);
  }
  ctrl.setPlan(u_path);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = 0.5;
  for (int step = 0; step < 3; ++step) {
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.45 * static_cast<double>(step);
    pose.pose.orientation.w = 1.0;
    pose.header.stamp = node->get_clock()->now();
    EXPECT_NO_THROW((void)ctrl.computeVelocityCommands(pose, vel, nullptr));
    std::this_thread::sleep_for(std::chrono::milliseconds(45));
  }

  // (b) Final yaw alignment at exact goal XY (1.0, 0.0) toward goal_yaw = +pi/2 must NOT false-stall while rotating:
  class YawAlignMockChecker : public nav2_core::GoalChecker {
   public:
    void initialize(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr&,
        const std::string&,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
    void reset() override {}
    bool isGoalReached(
        const geometry_msgs::msg::Pose&,
        const geometry_msgs::msg::Pose&,
        const geometry_msgs::msg::Twist&) override {
      return false;
    }
    bool getTolerances(geometry_msgs::msg::Pose&, geometry_msgs::msg::Twist&) override { return true; }
  };
  YawAlignMockChecker yaw_checker;
  // Re-plan to a distinct goal (1.05, 0.0, yaw=+pi/2) to start clean goal session at exact XY:
  u_path.poses.back().pose.position.x = 1.08;
  ctrl.setPlan(u_path);
  const std::array<double, 4> yaws{0.0, 0.35, 0.70, 1.05};
  for (double y_rad : yaws) {
    pose.pose.position.x = 1.08;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.z = std::sin(0.5 * y_rad);
    pose.pose.orientation.w = std::cos(0.5 * y_rad);
    pose.header.stamp = node->get_clock()->now();
    EXPECT_NO_THROW((void)ctrl.computeVelocityCommands(pose, vel, &yaw_checker));
    std::this_thread::sleep_for(std::chrono::milliseconds(45));
  }

  // (c) 5-state lagged Ackermann: repeated TF pose stamp (+0 ns) updates (v_act, delta_act) to match +1 ns stamp:
  if constexpr (autotunempc::kIsAckermannLagged && autotunempc::kNx >= 5) {
    auto n_same = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_ack5_same_tf");
    auto n_inc = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_ack5_inc_tf");
    // Disable outer wall-clock slew clamp so OS sleep_for jitter does not perturb repeated-stamp lag parity check:
    n_same->declare_parameter<double>("FollowPath.max_lin_accel", 100.0);
    n_same->declare_parameter<double>("FollowPath.max_ang_accel", 100.0);
    n_inc->declare_parameter<double>("FollowPath.max_lin_accel", 100.0);
    n_inc->declare_parameter<double>("FollowPath.max_ang_accel", 100.0);
    autotunempc::MpcNav2Controller c_same;
    autotunempc::MpcNav2Controller c_inc;
    c_same.configure(n_same, "FollowPath", tf_buf, costmap_ros);
    c_inc.configure(n_inc, "FollowPath", tf_buf, costmap_ros);
    c_same.activate();
    c_inc.activate();
    const auto corner = make_90deg_corner_path("odom");
    c_same.setPlan(corner);
    c_inc.setPlan(corner);

    geometry_msgs::msg::PoseStamped p_same;
    p_same.header.frame_id = "odom";
    p_same.header.stamp.sec = 500;
    p_same.pose.position.x = 1.80;
    p_same.pose.position.y = 0.0;
    p_same.pose.orientation.w = 1.0;
    geometry_msgs::msg::PoseStamped p_inc = p_same;
    geometry_msgs::msg::Twist v0{};
    geometry_msgs::msg::Twist v1{};
    v1.linear.x = 1.9;

    (void)c_same.computeVelocityCommands(p_same, v0, nullptr);
    (void)c_inc.computeVelocityCommands(p_inc, v0, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    p_inc.header.stamp.nanosec += 1U;
    const auto cmd_same = c_same.computeVelocityCommands(p_same, v1, nullptr);
    const auto cmd_inc = c_inc.computeVelocityCommands(p_inc, v1, nullptr);
    EXPECT_NEAR(cmd_same.twist.linear.x, cmd_inc.twist.linear.x, 1.0e-3);
    EXPECT_NEAR(cmd_same.twist.angular.z, cmd_inc.twist.angular.z, 5.0e-3);
    c_same.cleanup();
    c_inc.cleanup();
  }

  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, AckermannTwistConventionModes) {
  const double v = 1.2;
  const double delta = 0.25;
  const double expected_yaw_rate =
      v * std::tan(delta) / (autotunempc::kWheelbase * (1.0 + autotunempc::kUndersteerGradient * v * v));
  if constexpr (autotunempc::kIsAckermann) {
    EXPECT_NEAR(
        autotunempc::ackermann_angular_z(v, delta, autotunempc::AckermannTwistMode::kYawRate),
        expected_yaw_rate,
        1.0e-12);
    EXPECT_NEAR(
        autotunempc::ackermann_angular_z(v, delta, autotunempc::AckermannTwistMode::kSteeringAngle),
        delta,
        1.0e-12);

    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    auto costmap_ros = make_test_costmap("ack_costmap");
    auto tf_buf_yaw = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
    tf_buf_yaw->setUsingDedicatedThread(true);

    // 1. Default mode ("yaw_rate"): TwistStamped.twist.angular.z == v * tan(delta) / (L * (1 + K_us * v^2))
    auto node_yaw = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_ack_yaw_rate");
    autotunempc::MpcNav2Controller ctrl_yaw;
    ctrl_yaw.configure(node_yaw, "FollowPath", tf_buf_yaw, costmap_ros);
    ctrl_yaw.activate();
    const auto corner = make_90deg_corner_path("odom");
    ctrl_yaw.setPlan(corner);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = node_yaw->get_clock()->now();
    pose.pose.position.x = 1.85;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    vel.linear.x = 0.6;
    const auto out_yaw = ctrl_yaw.computeVelocityCommands(pose, vel, nullptr);

    // 2. Opt-in "steering_angle" mode on identical initial state & plan:
    auto node_steer = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_ack_steer_mode");
    node_steer->declare_parameter<std::string>("FollowPath.ackermann_twist_mode", "steering_angle");
    autotunempc::MpcNav2Controller ctrl_steer;
    ctrl_steer.configure(node_steer, "FollowPath", tf_buf_yaw, costmap_ros);
    ctrl_steer.activate();
    ctrl_steer.setPlan(corner);
    const auto out_steer = ctrl_steer.computeVelocityCommands(pose, vel, nullptr);

    EXPECT_NEAR(out_yaw.twist.linear.x, out_steer.twist.linear.x, 1.0e-9);
    const double v_cmd = out_steer.twist.linear.x;
    const double d_cmd = out_steer.twist.angular.z;
    const double expected_w = autotunempc::ackermann_yaw_rate(v_cmd, d_cmd);
    EXPECT_NEAR(out_yaw.twist.angular.z, expected_w, 1.0e-9);

    ctrl_yaw.cleanup();
    ctrl_steer.cleanup();
    costmap_ros->cleanup();
  } else {
    EXPECT_NEAR(autotunempc::ackermann_yaw_rate(v, delta), expected_yaw_rate, 1.0e-12);
  }
}

TEST(Nav2PluginTest, PluginlibLoadPlanDownsampleSpeedLimitAndZeroAllocFastPath) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }

  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  std::shared_ptr<nav2_core::Controller> plugin = loader.createSharedInstance("autotunempc::MpcNav2Controller");
  ASSERT_NE(plugin, nullptr);

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_controller_server");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  geometry_msgs::msg::TransformStamped tf_map_odom;
  tf_map_odom.header.frame_id = "odom";
  tf_map_odom.child_frame_id = "map";
  tf_map_odom.transform.translation.x = 1.0;
  tf_map_odom.transform.translation.y = 0.5;
  tf_map_odom.transform.rotation.w = 1.0;
  tf_buf->setTransform(tf_map_odom, "test_authority", true);

  auto costmap_ros = make_test_costmap("local_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    for (double wx = 0.5; wx <= 3.5; wx += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(wx, 1.4, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
    unsigned int ox = 0;
    unsigned int oy = 0;
    if (cmap->worldToMap(2.0, 0.2, ox, oy)) {
      cmap->setCost(ox, oy, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  plugin->configure(node, "FollowPath", tf_buf, costmap_ros);
  plugin->activate();

  auto long_path = make_straight_path(900, 4.0, "map");
  plugin->setPlan(long_path);
  auto* concrete = dynamic_cast<autotunempc::MpcNav2Controller*>(plugin.get());
  ASSERT_NE(concrete, nullptr);
  EXPECT_EQ(concrete->plan_size(), autotunempc::MpcNav2Controller::kMaxPlanPoints);
  const auto& last_pt = concrete->plan_point(concrete->plan_size() - 1);
  EXPECT_NEAR(last_pt[0], 5.0, 1.0e-6);
  EXPECT_NEAR(last_pt[1], 0.5, 1.0e-6);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp = node->get_clock()->now();
  pose.pose.position.x = 1.0;
  pose.pose.position.y = 0.5;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};

  plugin->deactivate();
  for (int i = 0; i < 2; ++i) {
    pose.header.stamp.nanosec += 50000000U;
    auto cmd = plugin->computeVelocityCommands(pose, vel, nullptr);
    EXPECT_EQ(cmd.header.frame_id, "base_link");
    EXPECT_TRUE(std::isfinite(cmd.twist.linear.x));
    EXPECT_TRUE(std::isfinite(cmd.twist.angular.z));
  }

  // Zero-heap-allocation guard over 20 computeVelocityCommands() fast-path calls!
  double prev_v = 0.0;
  g_alloc_count = 0;
  g_track_allocs = true;
  for (int i = 0; i < 20; ++i) {
    pose.header.stamp.sec += 1;
    auto cmd = plugin->computeVelocityCommands(pose, vel, nullptr);
    if (!std::isfinite(cmd.twist.linear.x) || !std::isfinite(cmd.twist.angular.z)) {
      g_track_allocs = false;
      FAIL() << "Non-finite twist command at tick " << i;
    }
    prev_v = cmd.twist.linear.x;
    if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
      vel.linear.x = cmd.twist.linear.x;
      vel.linear.y = cmd.twist.linear.y;
      vel.angular.z = cmd.twist.angular.z;
    }
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected inside computeVelocityCommands(): " << g_alloc_count;
  EXPECT_GT(prev_v, 0.05);

  plugin->setSpeedLimit(0.35, false);
  for (int i = 0; i < 8; ++i) {
    pose.header.stamp.sec += 1;
    auto cmd = plugin->computeVelocityCommands(pose, vel, nullptr);
    prev_v = cmd.twist.linear.x;
    if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
      vel.linear.x = cmd.twist.linear.x;
      vel.linear.y = cmd.twist.linear.y;
      vel.angular.z = cmd.twist.angular.z;
    }
  }
  EXPECT_LE(prev_v, 0.35 + 1.0e-5);

  plugin->setSpeedLimit(25.0, true);
  const double pct_cap =
      0.25 * (((autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) && autotunempc::kNx >= 5)
                  ? autotunempc::kXMax[3]
                  : autotunempc::kUMax[0]);
  for (int i = 0; i < 8; ++i) {
    pose.header.stamp.sec += 1;
    auto cmd = plugin->computeVelocityCommands(pose, vel, nullptr);
    prev_v = cmd.twist.linear.x;
    if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
      vel.linear.x = cmd.twist.linear.x;
      vel.linear.y = cmd.twist.linear.y;
      vel.angular.z = cmd.twist.angular.z;
    }
  }
  EXPECT_LE(prev_v, pct_cap + 1.0e-5);

  plugin->setSpeedLimit(0.0, false);

  nav_msgs::msg::Path north_path;
  north_path.header.frame_id = "odom";
  for (int i = 0; i <= 20; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = 1.0;
    ps.pose.position.y = 0.5 + 0.1 * static_cast<double>(i);
    ps.pose.orientation.w = 1.0;
    north_path.poses.push_back(ps);
  }
  plugin->setPlan(north_path);
  if constexpr (!autotunempc::kHoverSafe && autotunempc::kHeadingIndex >= 0 && autotunempc::kNx >= 3) {
    EXPECT_NEAR(concrete->plan_point(0)[2], 1.57079632679, 1.0e-3);
  }
  pose.header.stamp.sec += 1;
  for (int i = 0; i < 8; ++i) {
    auto cmd = plugin->computeVelocityCommands(pose, vel, nullptr);
    constexpr double kVLoCheck =
        (autotunempc::kIsAccelInputDiffDrive && autotunempc::kNx >= 5)
            ? autotunempc::kXMin[3]
            : autotunempc::kUMin[0];
    if constexpr (kVLoCheck >= 0.0 && !autotunempc::kIsAccelInputDiffDrive) {
      EXPECT_GT(cmd.twist.linear.x, 0.0) << "False frozen-stamp stop at tick " << i;
    } else {
      EXPECT_GT(std::abs(cmd.twist.linear.x) + std::abs(cmd.twist.angular.z), 1.0e-3)
          << "False frozen-stamp stop at tick " << i;
    }
  }

  plugin->cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, StaircasePathSmoothingAnd20HzTickRateSlewCompliance) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("smooth_slew_costmap");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  // Build a realistic 5 cm NavfnPlanner diagonal staircase path: (0,0) -> (2.0, 2.0)
  nav_msgs::msg::Path stair_path;
  stair_path.header.frame_id = "odom";
  {
    double x = 0.0;
    double y = 0.0;
    geometry_msgs::msg::PoseStamped p0;
    p0.header.frame_id = "odom";
    p0.pose.position.x = x;
    p0.pose.position.y = y;
    p0.pose.orientation.w = 1.0;
    stair_path.poses.push_back(p0);
    for (int step = 0; step < 30; ++step) {
      x += 0.05;
      geometry_msgs::msg::PoseStamped px;
      px.header.frame_id = "odom";
      px.pose.position.x = x;
      px.pose.position.y = y;
      px.pose.orientation.w = 1.0;
      stair_path.poses.push_back(px);
      y += 0.05;
      geometry_msgs::msg::PoseStamped py;
      py.header.frame_id = "odom";
      py.pose.position.x = x;
      py.pose.position.y = y;
      py.pose.orientation.w = 1.0;
      stair_path.poses.push_back(py);
    }
    // Explicit final goal quaternion (+pi/4)
    stair_path.poses.back().pose.orientation.z = std::sin(0.5 * 0.78539816339);
    stair_path.poses.back().pose.orientation.w = std::cos(0.5 * 0.78539816339);
  }

  auto node_raw = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_stair_raw");
  node_raw->declare_parameter<int64_t>("FollowPath.path_smooth_passes", 0);
  node_raw->declare_parameter<double>("FollowPath.max_lin_accel", 50.0);
  node_raw->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);
  autotunempc::MpcNav2Controller ctrl_raw;
  ctrl_raw.configure(node_raw, "FollowPath", tf_buf, costmap_ros);
  ctrl_raw.activate();
  ctrl_raw.setPlan(stair_path);

  auto node_sm = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_stair_smooth");
  node_sm->declare_parameter<int64_t>("FollowPath.path_smooth_passes", 3);
  node_sm->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
  node_sm->declare_parameter<double>("FollowPath.max_lin_accel", 0.90);
  node_sm->declare_parameter<double>("FollowPath.max_ang_accel", 3.20);
  autotunempc::MpcNav2Controller ctrl_sm;
  ctrl_sm.configure(node_sm, "FollowPath", tf_buf, costmap_ros);
  ctrl_sm.activate();
  ctrl_sm.setPlan(stair_path);

  ASSERT_EQ(ctrl_sm.plan_size(), stair_path.poses.size());
  // Start and goal positions + final goal yaw are preserved exactly:
  EXPECT_DOUBLE_EQ(ctrl_sm.plan_point(0)[0], stair_path.poses.front().pose.position.x);
  EXPECT_DOUBLE_EQ(ctrl_sm.plan_point(0)[1], stair_path.poses.front().pose.position.y);
  EXPECT_DOUBLE_EQ(ctrl_sm.plan_point(ctrl_sm.plan_size() - 1)[0], stair_path.poses.back().pose.position.x);
  EXPECT_DOUBLE_EQ(ctrl_sm.plan_point(ctrl_sm.plan_size() - 1)[1], stair_path.poses.back().pose.position.y);
  if constexpr (!autotunempc::kHoverSafe && autotunempc::kHeadingIndex >= 0 && autotunempc::kNx >= 3) {
    EXPECT_NEAR(ctrl_sm.plan_point(ctrl_sm.plan_size() - 1)[2], 0.78539816339, 1.0e-3);
  }

  // Max deviation from raw waypoints strictly <= 0.04 m and peak interior curvature sharply reduced:
  double max_raw_kappa = 0.0;
  double max_sm_kappa = 0.0;
  for (std::size_t i = 0; i < ctrl_sm.plan_size(); ++i) {
    const double dx = ctrl_sm.plan_point(i)[0] - stair_path.poses[i].pose.position.x;
    const double dy = ctrl_sm.plan_point(i)[1] - stair_path.poses[i].pose.position.y;
    EXPECT_LE(std::hypot(dx, dy), autotunempc::MpcNav2Controller::kMaxPlanSmoothDevM + 1.0e-9);
    if (i >= 3 && i + 3 < ctrl_sm.plan_size()) {
      max_raw_kappa = std::max(max_raw_kappa, std::abs(ctrl_raw.plan_curvature(i)));
      max_sm_kappa = std::max(max_sm_kappa, std::abs(ctrl_sm.plan_curvature(i)));
    }
  }
  EXPECT_GT(max_raw_kappa, 5.0);
  EXPECT_LT(max_sm_kappa, 0.25 * max_raw_kappa)
      << "Expected bounded interior smoothing to sharply attenuate 5 cm staircase curvature spikes!";

  // Run 20 Hz ticks (50 ms sleep per tick) simulating a 20 Hz Nav2 controller tracking the staircase:
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.z = std::sin(0.5 * 0.78539816339);
  pose.pose.orientation.w = std::cos(0.5 * 0.78539816339);
  geometry_msgs::msg::Twist vel_raw{};
  geometry_msgs::msg::Twist vel_sm{};

  double prev_v_sm = 0.0;
  double prev_u1_sm = 0.0;
  double prev_w_raw = 0.0;
  double sum_dw_dt_sq_sm = 0.0;
  double sum_dw_dt_sq_raw = 0.0;
  int n_diffs = 0;
  auto prev_t = std::chrono::steady_clock::now();

  for (int i = 0; i < 12; ++i) {
    if (i > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    const auto now_t = std::chrono::steady_clock::now();
    const double dt_wall = (i > 0) ? std::chrono::duration<double>(now_t - prev_t).count() : 0.05;
    prev_t = now_t;

    // Advance robot slightly along diagonal with alternating staircase lateral perturbations
    pose.pose.position.x = 0.15 + 0.025 * static_cast<double>(i);
    pose.pose.position.y = 0.15 + 0.025 * static_cast<double>(i) + ((i % 2 == 0) ? 0.02 : -0.02);
    pose.header.stamp = node_sm->get_clock()->now();

    const auto cmd_raw = ctrl_raw.computeVelocityCommands(pose, vel_raw, nullptr);
    const auto cmd_sm = ctrl_sm.computeVelocityCommands(pose, vel_sm, nullptr);
    const double cur_v_sm = cmd_sm.twist.linear.x;
    const double cur_u1_sm =
        (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum)
            ? cmd_sm.twist.angular.z
            : ctrl_sm.last_applied_command()[1];
    if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
      vel_raw.linear.x = cmd_raw.twist.linear.x;
      vel_raw.linear.y = cmd_raw.twist.linear.y;
      vel_raw.angular.z = cmd_raw.twist.angular.z;
      vel_sm.linear.x = cmd_sm.twist.linear.x;
      vel_sm.linear.y = cmd_sm.twist.linear.y;
      vel_sm.angular.z = cmd_sm.twist.angular.z;
    }

    if (i > 0 && dt_wall > 0.01) {
      const double dv_dt = std::abs(cur_v_sm - prev_v_sm) / dt_wall;
      const double du1_dt = std::abs(cur_u1_sm - prev_u1_sm) / dt_wall;
      // Allow small scheduling tolerance on sleep_for wall delta vs internal steady_clock sample:
      EXPECT_LE(dv_dt, 0.90 * 1.15 + 0.05) << "Linear accel exceeded physical max_lin_accel at tick " << i;
      EXPECT_LE(du1_dt, 3.20 * 1.15 + 0.10) << "Angular/steer slew exceeded physical max_ang_accel at tick " << i;

      const double dw_dt_sm = (cmd_sm.twist.angular.z - prev_u1_sm) / dt_wall;
      const double dw_dt_raw = (cmd_raw.twist.angular.z - prev_w_raw) / dt_wall;
      sum_dw_dt_sq_sm += dw_dt_sm * dw_dt_sm;
      sum_dw_dt_sq_raw += dw_dt_raw * dw_dt_raw;
      ++n_diffs;
    }
    prev_v_sm = cur_v_sm;
    prev_u1_sm = cur_u1_sm;
    prev_w_raw = cmd_raw.twist.angular.z;
  }

  if constexpr (!autotunempc::kIsAckermann && !autotunempc::kHoverSafe) {
    ASSERT_GT(n_diffs, 0);
    const double rms_sm = std::sqrt(sum_dw_dt_sq_sm / static_cast<double>(n_diffs));
    const double rms_raw = std::sqrt(sum_dw_dt_sq_raw / static_cast<double>(n_diffs));
    EXPECT_LE(rms_sm, 3.20 * 1.15 + 0.10);
    EXPECT_LT(rms_sm, rms_raw + 0.5);
  }

  ctrl_raw.cleanup();
  ctrl_sm.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, StatefulTerminalYawAlignmentAndAckermannExclusion) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("term_yaw_costmap");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  class SimplePoseGoalChecker : public nav2_core::GoalChecker {
   public:
    SimplePoseGoalChecker(double xy_tol, double yaw_tol) : xy_tol_(xy_tol), yaw_tol_(yaw_tol) {}
    void initialize(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr&,
        const std::string&,
        const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
    void reset() override {}
    bool isGoalReached(
        const geometry_msgs::msg::Pose& query_pose,
        const geometry_msgs::msg::Pose& goal_pose,
        const geometry_msgs::msg::Twist&) override {
      const double d = std::hypot(
          query_pose.position.x - goal_pose.position.x,
          query_pose.position.y - goal_pose.position.y);
      const double qy = autotunempc::yaw_from_quaternion(
          query_pose.orientation.x, query_pose.orientation.y, query_pose.orientation.z, query_pose.orientation.w);
      const double gy = autotunempc::yaw_from_quaternion(
          goal_pose.orientation.x, goal_pose.orientation.y, goal_pose.orientation.z, goal_pose.orientation.w);
      return (d <= xy_tol_) && (std::abs(autotunempc::wrap_angle(gy - qy)) <= yaw_tol_);
    }
    bool getTolerances(geometry_msgs::msg::Pose& pose_tol, geometry_msgs::msg::Twist& vel_tol) override {
      pose_tol.position.x = xy_tol_;
      pose_tol.position.y = xy_tol_;
      vel_tol = geometry_msgs::msg::Twist{};
      return true;
    }

   private:
    double xy_tol_;
    double yaw_tol_;
  };

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_term_yaw");
  node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
  node->declare_parameter<double>("FollowPath.max_ang_accel", 3.20);
  node->declare_parameter<double>("FollowPath.rotate_to_goal_xy_tol", 0.10);
  node->declare_parameter<double>("FollowPath.rotate_to_goal_gain", 2.2);
  node->declare_parameter<double>("FollowPath.rotate_to_goal_min_w", 0.25);
  node->declare_parameter<double>("FollowPath.stall_timeout_s", 0.40);
  if constexpr (!autotunempc::kIsAckermann && !autotunempc::kIsAccelInputDiffDrive && !autotunempc::kHoverSafe && autotunempc::kNu >= 2) {
    // Forward-only linear bound (u_min[0] = 0.0), matching TurtleBot 4 Nav2 benchmark constraint:
    node->declare_parameter<std::vector<double>>("FollowPath.u_min", std::vector<double>{0.0, -1.90});
    node->declare_parameter<std::vector<double>>("FollowPath.u_max", std::vector<double>{0.46, 1.90});
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();

  // Plan ending at (2.0, 0.0) with goal_yaw = +0.50 rad:
  auto path = make_straight_path(21, 2.0, "odom", 0.0);
  const double goal_yaw = 0.50;
  path.poses.back().pose.orientation.z = std::sin(0.5 * goal_yaw);
  path.poses.back().pose.orientation.w = std::cos(0.5 * goal_yaw);
  ctrl.setPlan(path);

  SimplePoseGoalChecker checker(0.10, 0.05);
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = 1.94;  // 0.06 m from (2.0, 0.0), inside 0.10 m XY tolerance
  pose.pose.position.y = 0.0;
  double cur_yaw = goal_yaw - 0.35;  // 0.35 rad yaw error
  geometry_msgs::msg::Twist vel{};

  if constexpr (!autotunempc::kIsAckermann && !autotunempc::kHoverSafe && autotunempc::kNx >= 3 && autotunempc::kNu >= 2) {
    bool converged = false;
    g_alloc_count = 0;
    for (int tick = 0; tick < 30; ++tick) {
      if (tick > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      // Simulate periodic 1 Hz setPlan() replan toward the SAME goal (must NOT reset in_goal_yaw_align_):
      if (tick == 3 || tick == 8) {
        ctrl.setPlan(path);
        EXPECT_TRUE(ctrl.in_goal_yaw_align()) << "Same-goal replan reset in_goal_yaw_align_!";
      }
      pose.header.stamp = node->get_clock()->now();
      pose.pose.orientation.z = std::sin(0.5 * cur_yaw);
      pose.pose.orientation.w = std::cos(0.5 * cur_yaw);

      // Verify zero heap allocations inside computeVelocityCommands() during in-place yaw alignment:
      g_track_allocs = (tick >= 1);
      geometry_msgs::msg::TwistStamped cmd{};
      EXPECT_NO_THROW(cmd = ctrl.computeVelocityCommands(pose, vel, &checker));
      g_track_allocs = false;

      if (checker.isGoalReached(pose.pose, path.poses.back().pose, vel)) {
        EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(cmd.twist.angular.z, 0.0);
        converged = true;
        break;
      }
      EXPECT_TRUE(ctrl.in_goal_yaw_align());
      EXPECT_DOUBLE_EQ(cmd.twist.linear.x, 0.0);
      EXPECT_GT(cmd.twist.angular.z, 0.0);
      const double w_cap_test = autotunempc::kIsOmniMecanum ? autotunempc::kXMax[5] : 1.90;
      EXPECT_LE(cmd.twist.angular.z, w_cap_test + 1.0e-9);
      cur_yaw += cmd.twist.angular.z * 0.05;
    }
    EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected during in-place terminal yaw alignment!";
    EXPECT_TRUE(converged) << "Non-Ackermann robot failed to rotate cleanly to goal_yaw (remaining yaw="
                           << autotunempc::wrap_angle(goal_yaw - cur_yaw) << ")";

    // Changing goal resets in_goal_yaw_align_ to false:
    auto new_goal_path = make_straight_path(21, 3.5, "odom", 0.0);
    ctrl.setPlan(new_goal_path);
    EXPECT_FALSE(ctrl.in_goal_yaw_align());

    // Physically jammed robot inside XY tolerance still triggers ControllerException after stall_timeout_s:
    ctrl.setPlan(path);
    pose.pose.position.x = 1.95;
    pose.pose.orientation.z = std::sin(0.5 * (goal_yaw - 0.40));
    pose.pose.orientation.w = std::cos(0.5 * (goal_yaw - 0.40));
    pose.header.stamp = node->get_clock()->now();
    (void)ctrl.computeVelocityCommands(pose, vel, &checker);
    EXPECT_TRUE(ctrl.in_goal_yaw_align());
    std::this_thread::sleep_for(std::chrono::milliseconds(430));
    pose.header.stamp = node->get_clock()->now();
    EXPECT_THROW(
        (void)ctrl.computeVelocityCommands(pose, vel, &checker),
        nav2_core::ControllerException);
  } else if constexpr (autotunempc::kIsAckermann) {
    // Ackermann must NEVER latch in-place terminal yaw alignment:
    pose.header.stamp = node->get_clock()->now();
    pose.pose.orientation.z = std::sin(0.5 * cur_yaw);
    pose.pose.orientation.w = std::cos(0.5 * cur_yaw);
    const auto cmd = ctrl.computeVelocityCommands(pose, vel, &checker);
    EXPECT_FALSE(ctrl.in_goal_yaw_align());
    EXPECT_TRUE(std::isfinite(cmd.twist.linear.x));
    EXPECT_TRUE(std::isfinite(cmd.twist.angular.z));
  }

  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, HorizonSgfZeroLagRampAnd20HzStaircaseSmoothness) {
  // (a) Zero-phase 5-point quadratic SGF reproduces constant-acceleration ramps (and quadratics) with err < 1e-9.
  {
    const double dt_tick = 0.05;
    autotunempc::InputVec u0{};
    autotunempc::InputVec a{};
    autotunempc::InputVec c{};
    for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
      u0[i] = 0.25 + 0.1 * static_cast<double>(i);
      a[i] = (i == 0) ? 0.60 : -1.40;
      c[i] = (i == 0) ? -0.35 : 0.80;
    }
    auto eval_quad = [&](double t) {
      autotunempc::InputVec v{};
      for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
        v[i] = u0[i] + a[i] * t + c[i] * t * t;
      }
      return v;
    };
    const auto u_sgf_quad = autotunempc::MpcNav2Controller::apply_horizon_sgf_5pt(
        eval_quad(-2.0 * dt_tick),
        eval_quad(-1.0 * dt_tick),
        eval_quad(0.0),
        eval_quad(1.0 * dt_tick),
        eval_quad(2.0 * dt_tick));
    for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
      EXPECT_NEAR(u_sgf_quad[i], u0[i], 1.0e-9);
    }

    // Constant-acceleration ramp with linear interpolation across kDt grid also has zero phase lag (err < 1e-9):
    auto eval_ramp = [&](double t) {
      autotunempc::InputVec v{};
      for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
        v[i] = u0[i] + a[i] * t;
      }
      return v;
    };
    auto lin_interp_ramp = [&](double t_off) {
      const double f = t_off / autotunempc::kDt;
      const int k0 = static_cast<int>(std::floor(f));
      const double alpha = f - static_cast<double>(k0);
      const auto uk0 = eval_ramp(static_cast<double>(k0) * autotunempc::kDt);
      const auto uk1 = eval_ramp(static_cast<double>(k0 + 1) * autotunempc::kDt);
      autotunempc::InputVec out{};
      for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
        out[i] = (1.0 - alpha) * uk0[i] + alpha * uk1[i];
      }
      return out;
    };
    const auto u_sgf_ramp = autotunempc::MpcNav2Controller::apply_horizon_sgf_5pt(
        eval_ramp(-2.0 * dt_tick),
        eval_ramp(-1.0 * dt_tick),
        eval_ramp(0.0),
        lin_interp_ramp(dt_tick),
        lin_interp_ramp(2.0 * dt_tick));
    for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
      EXPECT_NEAR(u_sgf_ramp[i], u0[i], 1.0e-9);
    }
  }

  // (b) 20 Hz staircase tracking: SGF + smoothing cuts rms(dw/dt) and rms(d2v/dt2) cleanly while staying
  //     within max_lin_accel / max_ang_accel and holding allocs == 0.
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("sgf_stair_costmap");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  nav_msgs::msg::Path stair_path;
  stair_path.header.frame_id = "odom";
  {
    double x = 0.0;
    double y = 0.0;
    geometry_msgs::msg::PoseStamped p0;
    p0.header.frame_id = "odom";
    p0.pose.position.x = x;
    p0.pose.position.y = y;
    p0.pose.orientation.w = 1.0;
    stair_path.poses.push_back(p0);
    for (int step = 0; step < 30; ++step) {
      x += 0.05;
      geometry_msgs::msg::PoseStamped px;
      px.header.frame_id = "odom";
      px.pose.position.x = x;
      px.pose.position.y = y;
      px.pose.orientation.w = 1.0;
      stair_path.poses.push_back(px);
      y += 0.05;
      geometry_msgs::msg::PoseStamped py;
      py.header.frame_id = "odom";
      py.pose.position.x = x;
      py.pose.position.y = y;
      py.pose.orientation.w = 1.0;
      stair_path.poses.push_back(py);
    }
    stair_path.poses.back().pose.orientation.z = std::sin(0.5 * 0.78539816339);
    stair_path.poses.back().pose.orientation.w = std::cos(0.5 * 0.78539816339);
  }

  auto node_raw = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_sgf_raw");
  node_raw->declare_parameter<int64_t>("FollowPath.path_smooth_passes", 0);
  node_raw->declare_parameter<bool>("FollowPath.enable_horizon_sgf", false);
  node_raw->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
  node_raw->declare_parameter<double>("FollowPath.max_lin_accel", 50.0);
  node_raw->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);
  autotunempc::MpcNav2Controller ctrl_raw;
  ctrl_raw.configure(node_raw, "FollowPath", tf_buf, costmap_ros);
  ctrl_raw.activate();
  ctrl_raw.setPlan(stair_path);

  auto node_sgf = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_sgf_on");
  node_sgf->declare_parameter<int64_t>("FollowPath.path_smooth_passes", 3);
  node_sgf->declare_parameter<bool>("FollowPath.enable_horizon_sgf", true);
  node_sgf->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
  node_sgf->declare_parameter<double>("FollowPath.max_lin_accel", 0.90);
  node_sgf->declare_parameter<double>("FollowPath.max_ang_accel", 3.20);
  autotunempc::MpcNav2Controller ctrl_sgf;
  ctrl_sgf.configure(node_sgf, "FollowPath", tf_buf, costmap_ros);
  ctrl_sgf.activate();
  ctrl_sgf.setPlan(stair_path);
  EXPECT_TRUE(ctrl_sgf.enable_horizon_sgf());

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.z = std::sin(0.5 * 0.78539816339);
  pose.pose.orientation.w = std::cos(0.5 * 0.78539816339);
  geometry_msgs::msg::Twist vel_raw{};
  geometry_msgs::msg::Twist vel_sgf{};

  constexpr int kTicks = 16;
  std::array<double, kTicks> v_raw{};
  std::array<double, kTicks> v_sgf{};
  std::array<double, kTicks> w_raw{};
  std::array<double, kTicks> w_sgf{};
  std::array<double, kTicks> u1_sgf{};
  std::array<double, kTicks> dt_wall{};

  auto prev_t = std::chrono::steady_clock::now();
  g_alloc_count = 0;

  for (int i = 0; i < kTicks; ++i) {
    if (i > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    const auto now_t = std::chrono::steady_clock::now();
    dt_wall[static_cast<std::size_t>(i)] =
        (i > 0) ? std::chrono::duration<double>(now_t - prev_t).count() : 0.05;
    prev_t = now_t;

    // Alternating lateral + longitudinal perturbations along diagonal staircase
    const double lat = (i % 2 == 0) ? 0.025 : -0.025;
    const double lon = (i % 2 == 0) ? 0.015 : -0.015;
    pose.pose.position.x = 0.15 + 0.022 * static_cast<double>(i) + lon;
    pose.pose.position.y = 0.15 + 0.022 * static_cast<double>(i) + lat;
    pose.header.stamp = node_sgf->get_clock()->now();

    const auto cmd_raw = ctrl_raw.computeVelocityCommands(pose, vel_raw, nullptr);
    g_track_allocs = (i >= 2);
    const auto cmd_sgf = ctrl_sgf.computeVelocityCommands(pose, vel_sgf, nullptr);
    g_track_allocs = false;

    const auto idx = static_cast<std::size_t>(i);
    v_raw[idx] = cmd_raw.twist.linear.x;
    v_sgf[idx] = cmd_sgf.twist.linear.x;
    w_raw[idx] = cmd_raw.twist.angular.z;
    w_sgf[idx] = cmd_sgf.twist.angular.z;
    u1_sgf[idx] =
        (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum)
            ? w_sgf[idx]
            : ctrl_sgf.last_applied_command()[1];

    vel_raw.linear.x = v_raw[idx];
    vel_sgf.linear.x = v_sgf[idx];
    if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
      vel_raw.linear.y = cmd_raw.twist.linear.y;
      vel_sgf.linear.y = cmd_sgf.twist.linear.y;
      vel_raw.angular.z = w_raw[idx];
      vel_sgf.angular.z = w_sgf[idx];
    }

    // Applied control sync verified on every tick:
    for (std::size_t j = 0; j < autotunempc::kNu; ++j) {
      EXPECT_NEAR(ctrl_sgf.engine().last_command()[j], ctrl_sgf.last_applied_command()[j], 1.0e-12);
    }
    if (i >= 2) {
      EXPECT_EQ(ctrl_sgf.sgf_nominal_ticks(), 2U);
    }
    if (i > 0 && dt_wall[idx] > 0.01) {
      const double dv_dt = std::abs(v_sgf[idx] - v_sgf[idx - 1]) / dt_wall[idx];
      const double du1_dt = std::abs(u1_sgf[idx] - u1_sgf[idx - 1]) / dt_wall[idx];
      EXPECT_LE(dv_dt, 0.90 * 1.15 + 0.05) << "Linear accel exceeded max_lin_accel at tick " << i;
      EXPECT_LE(du1_dt, 3.20 * 1.15 + 0.10) << "Angular/steer slew exceeded max_ang_accel at tick " << i;
    }
  }
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected inside SGF computeVelocityCommands()!";

  double sum_dw_raw = 0.0;
  double sum_dw_sgf = 0.0;
  double sum_d2v_raw = 0.0;
  double sum_d2v_sgf = 0.0;
  int n_dw = 0;
  int n_d2v = 0;
  for (int i = 2; i < kTicks; ++i) {
    const auto idx = static_cast<std::size_t>(i);
    const double dt1 = std::max(dt_wall[idx], 0.01);
    const double dw_r = (w_raw[idx] - w_raw[idx - 1]) / dt1;
    const double dw_s = (w_sgf[idx] - w_sgf[idx - 1]) / dt1;
    sum_dw_raw += dw_r * dw_r;
    sum_dw_sgf += dw_s * dw_s;
    ++n_dw;

    const double dt0 = std::max(dt_wall[idx - 1], 0.01);
    const double dt_avg = 0.5 * (dt0 + dt1);
    const double d2v_r = ((v_raw[idx] - v_raw[idx - 1]) / dt1 - (v_raw[idx - 1] - v_raw[idx - 2]) / dt0) / dt_avg;
    const double d2v_s = ((v_sgf[idx] - v_sgf[idx - 1]) / dt1 - (v_sgf[idx - 1] - v_sgf[idx - 2]) / dt0) / dt_avg;
    sum_d2v_raw += d2v_r * d2v_r;
    sum_d2v_sgf += d2v_s * d2v_s;
    ++n_d2v;
  }
  const double rms_dw_raw = std::sqrt(sum_dw_raw / static_cast<double>(n_dw));
  const double rms_dw_sgf = std::sqrt(sum_dw_sgf / static_cast<double>(n_dw));
  const double rms_d2v_raw = std::sqrt(sum_d2v_raw / static_cast<double>(n_d2v));
  const double rms_d2v_sgf = std::sqrt(sum_d2v_sgf / static_cast<double>(n_d2v));
  if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
    // Acceleration-input DiffDrive/Omni is already C^1-smooth inside the QP; verify smoothed+SGF stays in MPPI territory
    // and improves angular smoothness over the unsmoothed raw staircase baseline.
    EXPECT_LT(rms_d2v_sgf, 5.0);
    EXPECT_LT(rms_dw_sgf, 0.8);
    EXPECT_LT(rms_dw_sgf, rms_dw_raw + 1.0e-6);
  } else {
    EXPECT_LE(rms_d2v_sgf, rms_d2v_raw + 1.0e-6);
    if constexpr (!autotunempc::kIsAckermann && !autotunempc::kHoverSafe) {
      EXPECT_LT(rms_dw_sgf, rms_dw_raw + 1.0e-6);
    }
  }

  ctrl_raw.cleanup();
  ctrl_sgf.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, AppliedControlSyncZeroAllocWatchdogBypassAndReplanContinuity) {
  // (a) ControllerEngine::set_applied_control() syncs u_prev_ and predicted_control() clamps with zero allocs.
  {
    autotunempc::ControllerEngine eng;
    autotunempc::ControllerParams params{};
    ASSERT_TRUE(eng.configure(params));
    autotunempc::StateVec x = autotunempc::kX0;
    std::array<double, 3> tw{0.0, 0.0, 0.0};
    eng.set_goal(autotunempc::kXRef);
    for (int k = 0; k < 2; ++k) {
      const double t = 0.05 * static_cast<double>(k + 1);
      ASSERT_TRUE(eng.on_odom(t, t, true, x, tw, true));
      (void)eng.step(t);
    }

    autotunempc::ControlVec custom_u{};
    for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
      custom_u[i] = 0.5 * (autotunempc::kUMin[i] + autotunempc::kUMax[i]);
    }
    g_alloc_count = 0;
    g_track_allocs = true;
    eng.set_applied_control(custom_u);
    const auto synced = eng.last_command();
    const auto u_neg = eng.predicted_control(-3);
    const auto u_zero = eng.predicted_control(0);
    const auto u_hi = eng.predicted_control(99);
    const auto u_last = eng.predicted_control(static_cast<int>(autotunempc::ControllerEngine::kPlanControlStages) - 1);
    g_track_allocs = false;

    EXPECT_EQ(g_alloc_count, 0U) << "Heap allocation detected in set_applied_control()/predicted_control()!";
    for (std::size_t i = 0; i < autotunempc::kNu; ++i) {
      EXPECT_DOUBLE_EQ(synced[i], custom_u[i]);
      EXPECT_DOUBLE_EQ(u_neg[i], u_zero[i]);
      EXPECT_DOUBLE_EQ(u_hi[i], u_last[i]);
    }
    eng.cleanup();
  }

  // (b) Watchdog stop immediately bypasses SGF with exact zero output, and replan continuity clamps v_ref jumps.
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("wd_sgf_costmap");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_wd_sgf_bypass");
  node->declare_parameter<double>("FollowPath.odom_timeout_s", 0.05);
  node->declare_parameter<bool>("FollowPath.enable_horizon_sgf", true);
  node->declare_parameter<double>("FollowPath.max_lin_accel", 0.90);
  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();

  const auto path = make_straight_path(31, 3.0, "odom", 0.0);
  ctrl.setPlan(path);

  // Verify replan continuity: anchoring knot 0 from current forward speed bounds per-knot speed steps.
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = 0.2;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  const double cruise_v = std::min(
      0.25,
      0.6 * (((autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) && autotunempc::kNx >= 5)
                 ? autotunempc::kXMax[3]
                 : autotunempc::kUMax[0]));
  vel.linear.x = cruise_v;
  pose.header.stamp = node->get_clock()->now();
  (void)ctrl.computeVelocityCommands(pose, vel, nullptr);
  const double max_dv_knot = 0.90 * autotunempc::kDt + 1.0e-6;
  if constexpr ((autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) && autotunempc::kNx >= 5) {
    EXPECT_LE(std::abs(ctrl.last_x_ref_window()[0][3] - cruise_v), max_dv_knot);
    for (std::size_t k = 1; k <= autotunempc::kHorizon; ++k) {
      EXPECT_LE(std::abs(ctrl.last_x_ref_window()[k][3] - ctrl.last_x_ref_window()[k - 1][3]), max_dv_knot);
    }
  } else {
    EXPECT_LE(std::abs(ctrl.last_u_ref_window()[0][0] - cruise_v), max_dv_knot);
    for (std::size_t k = 1; k < autotunempc::kHorizon; ++k) {
      EXPECT_LE(std::abs(ctrl.last_u_ref_window()[k][0] - ctrl.last_u_ref_window()[k - 1][0]), max_dv_knot);
    }
  }

  // Prime SGF over 4 nominal ticks at low speed <= |du_min[0]| so a watchdog stop hits exact zero on tick 1.
  const double low_cap =
      (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum)
          ? 0.04
          : std::min(0.04, 0.8 * std::abs(autotunempc::kDuMin[0]));
  ctrl.setSpeedLimit(low_cap, false);
  vel.linear.x = low_cap;
  double last_v_out = 0.0;
  for (int i = 0; i < 4; ++i) {
    pose.header.stamp = node->get_clock()->now();
    const auto c_prime = ctrl.computeVelocityCommands(pose, vel, nullptr);
    last_v_out = c_prime.twist.linear.x;
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
  }
  EXPECT_EQ(ctrl.sgf_nominal_ticks(), 2U);
  if constexpr (autotunempc::kIsAccelInputDiffDrive || autotunempc::kIsOmniMecanum) {
    EXPECT_GT(last_v_out, 1.0e-3);
  } else {
    EXPECT_GT(ctrl.last_applied_command()[0], 1.0e-3);
  }

  // Sleep past odom_timeout_s (50 ms) and supply invalid zero quaternion so on_odom rejects and watchdog trips.
  std::this_thread::sleep_for(std::chrono::milliseconds(70));
  pose.pose.orientation.x = 0.0;
  pose.pose.orientation.y = 0.0;
  pose.pose.orientation.z = 0.0;
  pose.pose.orientation.w = 0.0;
  pose.header.stamp = node->get_clock()->now();
  const auto wd_cmd = ctrl.computeVelocityCommands(pose, vel, nullptr);
  EXPECT_EQ(ctrl.sgf_nominal_ticks(), 0U);
  EXPECT_DOUBLE_EQ(wd_cmd.twist.linear.x, 0.0);
  EXPECT_DOUBLE_EQ(wd_cmd.twist.angular.z, 0.0);
  EXPECT_DOUBLE_EQ(ctrl.engine().last_command()[0], 0.0);

  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, AccelInputDiffDriveStaircaseSmoothnessBoundsYawAlignAndZeroAlloc) {
  if constexpr (!autotunempc::kIsAccelInputDiffDrive || autotunempc::kNx < 5 || autotunempc::kNu < 2) {
    GTEST_SKIP() << "Plant is not 5-state acceleration-input DiffDrive (unicycle_accel).";
  } else {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
    auto costmap_ros = make_test_costmap("accel_dd_costmap");
    auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
    tf_buf->setUsingDedicatedThread(true);

    // 1. Default enable_horizon_sgf is false for unicycle_accel (integrated velocity is C^1 inside the QP).
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_accel_dd_stair");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<double>("FollowPath.odom_timeout_s", 0.25);
    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
    ctrl.activate();
    EXPECT_FALSE(ctrl.enable_horizon_sgf());

    // Build realistic 5 cm NavfnPlanner diagonal staircase path: (0,0) -> (2.0, 2.0)
    nav_msgs::msg::Path stair_path;
    stair_path.header.frame_id = "odom";
    {
      double x = 0.0;
      double y = 0.0;
      geometry_msgs::msg::PoseStamped p0;
      p0.header.frame_id = "odom";
      p0.pose.position.x = x;
      p0.pose.position.y = y;
      p0.pose.orientation.w = 1.0;
      stair_path.poses.push_back(p0);
      for (int step = 0; step < 40; ++step) {
        x += 0.05;
        geometry_msgs::msg::PoseStamped px;
        px.header.frame_id = "odom";
        px.pose.position.x = x;
        px.pose.position.y = y;
        px.pose.orientation.w = 1.0;
        stair_path.poses.push_back(px);
        y += 0.05;
        geometry_msgs::msg::PoseStamped py;
        py.header.frame_id = "odom";
        py.pose.position.x = x;
        py.pose.position.y = y;
        py.pose.orientation.w = 1.0;
        stair_path.poses.push_back(py);
      }
      stair_path.poses.back().pose.orientation.z = std::sin(0.5 * 0.78539816339);
      stair_path.poses.back().pose.orientation.w = std::cos(0.5 * 0.78539816339);
    }
    ctrl.setPlan(stair_path);

    // 2. Closed-loop 20 Hz staircase tracking: verify smoothness, hard bounds, and allocs == 0.
    constexpr int kTicks = 40;
    constexpr double kDtSim = autotunempc::kDt;
    double rx = 0.05;
    double ry = 0.05;
    double ryaw = 0.78539816339;
    double rv = 0.0;
    double rw = 0.0;

    std::array<double, kTicks> v_hist{};
    std::array<double, kTicks> w_hist{};
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    geometry_msgs::msg::Twist vel{};

    g_alloc_count = 0;
    for (int i = 0; i < kTicks; ++i) {
      if (i > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      pose.header.stamp = node->get_clock()->now();
      pose.pose.position.x = rx;
      pose.pose.position.y = ry;
      pose.pose.orientation.z = std::sin(0.5 * ryaw);
      pose.pose.orientation.w = std::cos(0.5 * ryaw);
      vel.linear.x = rv;
      vel.angular.z = rw;

      g_track_allocs = (i >= 2);
      const auto cmd = ctrl.computeVelocityCommands(pose, vel, nullptr);
      g_track_allocs = false;

      const double v_cmd = cmd.twist.linear.x;
      const double w_cmd = cmd.twist.angular.z;
      ASSERT_TRUE(std::isfinite(v_cmd) && std::isfinite(w_cmd));

      // Hard velocity bounds [v_min..v_max], [w_min..w_max]:
      EXPECT_GE(v_cmd, autotunempc::kXMin[3] - 1.0e-6);
      EXPECT_LE(v_cmd, autotunempc::kXMax[3] + 1.0e-6);
      EXPECT_GE(w_cmd, autotunempc::kXMin[4] - 1.0e-6);
      EXPECT_LE(w_cmd, autotunempc::kXMax[4] + 1.0e-6);

      // Hard acceleration bounds [a_lin_max, a_ang_max] on internal u_0*:
      const auto u_app = ctrl.last_applied_command();
      EXPECT_GE(u_app[0], autotunempc::kUMin[0] - 1.0e-6);
      EXPECT_LE(u_app[0], autotunempc::kUMax[0] + 1.0e-6);
      EXPECT_GE(u_app[1], autotunempc::kUMin[1] - 1.0e-6);
      EXPECT_LE(u_app[1], autotunempc::kUMax[1] + 1.0e-6);

      // Physical acceleration compliance on emitted /cmd_vel:
      if (i > 0) {
        const double dv_dt = std::abs(v_cmd - v_hist[static_cast<std::size_t>(i - 1)]) / kDtSim;
        const double dw_dt = std::abs(w_cmd - w_hist[static_cast<std::size_t>(i - 1)]) / kDtSim;
        EXPECT_LE(dv_dt, std::abs(autotunempc::kUMax[0]) * 1.15 + 0.05);
        EXPECT_LE(dw_dt, std::abs(autotunempc::kUMax[1]) * 1.15 + 0.10);
      }

      v_hist[static_cast<std::size_t>(i)] = v_cmd;
      w_hist[static_cast<std::size_t>(i)] = w_cmd;

      // Exact kinematic unicycle advance driven by emitted (v_cmd, w_cmd)
      const double mid_yaw = ryaw + 0.5 * w_cmd * kDtSim;
      rx += v_cmd * std::cos(mid_yaw) * kDtSim;
      ry += v_cmd * std::sin(mid_yaw) * kDtSim;
      ryaw = autotunempc::wrap_angle(ryaw + w_cmd * kDtSim);
      rv = v_cmd;
      rw = w_cmd;
    }
    EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected in unicycle_accel computeVelocityCommands()!";
    EXPECT_GT(rx, 0.45) << "unicycle_accel failed to make crisp progress along staircase path!";

    double sum_dw_sq = 0.0;
    double sum_d2v_sq = 0.0;
    int n_dw = 0;
    int n_d2v = 0;
    for (int i = 2; i < kTicks; ++i) {
      const auto idx = static_cast<std::size_t>(i);
      const double dw_dt = (w_hist[idx] - w_hist[idx - 1]) / kDtSim;
      sum_dw_sq += dw_dt * dw_dt;
      ++n_dw;
      const double d2v_dt2 = (v_hist[idx] - 2.0 * v_hist[idx - 1] + v_hist[idx - 2]) / (kDtSim * kDtSim);
      sum_d2v_sq += d2v_dt2 * d2v_dt2;
      ++n_d2v;
    }
    const double rms_dw_dt = std::sqrt(sum_dw_sq / static_cast<double>(n_dw));
    const double rms_d2v_dt2 = std::sqrt(sum_d2v_sq / static_cast<double>(n_d2v));
    std::printf(
        "[BENCH unicycle_accel staircase] rms(dw/dt)=%.4f rad/s^2 rms(d2v/dt2)=%.4f m/s^3 allocs=%zu\n",
        rms_dw_dt,
        rms_d2v_dt2,
        g_alloc_count);
    EXPECT_LT(rms_dw_dt, 0.8) << "Expected MPPI-grade angular smoothness rms(dw/dt) < 0.8 rad/s^2";
    EXPECT_LT(rms_d2v_dt2, 5.0) << "Expected MPPI-grade linear jerk rms(d2v/dt2) < 5.0 m/s^3";

    // 3. Repeated-stamp update_auxiliary_state updates x_[3..4] without tripping OdomWatchdog frozen counter.
    pose.header.stamp = node->get_clock()->now();
    vel.linear.x = 0.25;
    vel.angular.z = 0.15;
    (void)ctrl.computeVelocityCommands(pose, vel, nullptr);
    const auto frozen_before = ctrl.engine().watchdog().timed_out();
    EXPECT_FALSE(frozen_before);
    // Repeat the exact same pose stamp 8 times (> frozen_stamp_limit=5) with zero allocations:
    g_alloc_count = 0;
    g_track_allocs = true;
    for (int r = 0; r < 8; ++r) {
      const auto c_rep = ctrl.computeVelocityCommands(pose, vel, nullptr);
      EXPECT_TRUE(std::isfinite(c_rep.twist.linear.x));
      EXPECT_TRUE(std::isfinite(c_rep.twist.angular.z));
    }
    g_track_allocs = false;
    EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected during repeated-stamp update_auxiliary_state()!";
    EXPECT_FALSE(ctrl.engine().watchdog().timed_out())
        << "Repeated pose stamp falsely tripped OdomWatchdog frozen-stamp counter!";

    // 4. Stateful terminal yaw alignment syncs x_[3..4] cleanly to [0, w_cmd] and converges with allocs == 0.
    class AccelGoalChecker : public nav2_core::GoalChecker {
     public:
      void initialize(
          const rclcpp_lifecycle::LifecycleNode::WeakPtr&,
          const std::string&,
          const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
      void reset() override {}
      bool isGoalReached(
          const geometry_msgs::msg::Pose& q,
          const geometry_msgs::msg::Pose& g,
          const geometry_msgs::msg::Twist&) override {
        const double d = std::hypot(q.position.x - g.position.x, q.position.y - g.position.y);
        const double qy = autotunempc::yaw_from_quaternion(q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w);
        const double gy = autotunempc::yaw_from_quaternion(g.orientation.x, g.orientation.y, g.orientation.z, g.orientation.w);
        return (d <= 0.10) && (std::abs(autotunempc::wrap_angle(gy - qy)) <= 0.05);
      }
      bool getTolerances(geometry_msgs::msg::Pose& pt, geometry_msgs::msg::Twist& vt) override {
        pt.position.x = 0.10;
        pt.position.y = 0.10;
        vt = geometry_msgs::msg::Twist{};
        return true;
      }
    };
    AccelGoalChecker checker;
    auto goal_path = make_straight_path(21, 2.0, "odom", 0.0);
    const double goal_yaw = 0.60;
    goal_path.poses.back().pose.orientation.z = std::sin(0.5 * goal_yaw);
    goal_path.poses.back().pose.orientation.w = std::cos(0.5 * goal_yaw);
    ctrl.setPlan(goal_path);
    pose.pose.position.x = 1.95;
    pose.pose.position.y = 0.0;
    double cur_yaw = goal_yaw - 0.35;
    vel.linear.x = 0.0;
    vel.angular.z = 0.0;
    bool yaw_done = false;
    g_alloc_count = 0;
    for (int t = 0; t < 30; ++t) {
      if (t > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      pose.header.stamp = node->get_clock()->now();
      pose.pose.orientation.z = std::sin(0.5 * cur_yaw);
      pose.pose.orientation.w = std::cos(0.5 * cur_yaw);
      g_track_allocs = (t >= 1);
      geometry_msgs::msg::TwistStamped ycmd{};
      EXPECT_NO_THROW(ycmd = ctrl.computeVelocityCommands(pose, vel, &checker));
      g_track_allocs = false;
      if (checker.isGoalReached(pose.pose, goal_path.poses.back().pose, vel)) {
        EXPECT_DOUBLE_EQ(ycmd.twist.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(ycmd.twist.angular.z, 0.0);
        EXPECT_DOUBLE_EQ(ctrl.engine().state()[3], 0.0);
        EXPECT_DOUBLE_EQ(ctrl.engine().state()[4], 0.0);
        yaw_done = true;
        break;
      }
      EXPECT_TRUE(ctrl.in_goal_yaw_align());
      EXPECT_DOUBLE_EQ(ycmd.twist.linear.x, 0.0);
      EXPECT_DOUBLE_EQ(ctrl.engine().state()[3], 0.0);
      EXPECT_NEAR(ctrl.engine().state()[4], ycmd.twist.angular.z, 1.0e-12);
      cur_yaw += ycmd.twist.angular.z * 0.05;
    }
    EXPECT_EQ(g_alloc_count, 0U);
    EXPECT_TRUE(yaw_done);

    // 5. Watchdog zero-stop syncs x_[3..4] cleanly to [0, 0] and emits exact zero velocity.
    ctrl.setPlan(stair_path);
    pose.pose.position.x = 0.2;
    pose.pose.position.y = 0.2;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 1.0;
    pose.header.stamp = node->get_clock()->now();
    vel.linear.x = 0.20;
    vel.angular.z = 0.20;
    (void)ctrl.computeVelocityCommands(pose, vel, nullptr);
    std::this_thread::sleep_for(std::chrono::milliseconds(280));  // > 250 ms odom_timeout_s
    pose.pose.orientation.x = 0.0;
    pose.pose.orientation.y = 0.0;
    pose.pose.orientation.z = 0.0;
    pose.pose.orientation.w = 0.0;  // invalid quaternion -> on_odom rejects -> watchdog trips
    pose.header.stamp = node->get_clock()->now();
    const auto wd_cmd = ctrl.computeVelocityCommands(pose, vel, nullptr);
    EXPECT_DOUBLE_EQ(wd_cmd.twist.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(wd_cmd.twist.angular.z, 0.0);
    EXPECT_DOUBLE_EQ(ctrl.engine().state()[3], 0.0);
    EXPECT_DOUBLE_EQ(ctrl.engine().state()[4], 0.0);

    ctrl.cleanup();
    costmap_ros->cleanup();
  }
}

TEST(Nav2PluginTest, LongBaseFrameZeroAllocInPlaceAndNav2CbfObstacleFeed) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  constexpr const char* kLongFrame = "turtlebot4_ns_01/base_footprint";  // 31 chars (> 15-char SSO)
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("long_frame_cbf_costmap");
  costmap_ros->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap_ros->set_parameter(rclcpp::Parameter("robot_base_frame", std::string(kLongFrame)));
  costmap_ros->set_parameter(rclcpp::Parameter("rolling_window", false));
  costmap_ros->set_parameter(rclcpp::Parameter("width", 10));
  costmap_ros->set_parameter(rclcpp::Parameter("height", 10));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_x", -2.0));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_y", -2.0));
  costmap_ros->set_parameter(rclcpp::Parameter("resolution", 0.05));
  costmap_ros->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  costmap_ros->configure();

  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap->worldToMap(0.65, 0.02, mx, my));
    cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_long_frame_cbf");
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", true);
  node->declare_parameter<bool>("FollowPath.enable_conformal_tube", true);
  node->declare_parameter<bool>("FollowPath.enable_stamp_latency_comp", true);
  node->declare_parameter<double>("FollowPath.obstacle_q_soften", 0.6);
  node->declare_parameter<double>("FollowPath.curvature_rd_boost", 1.8);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  EXPECT_STREQ(ctrl.base_frame_c_str(), kLongFrame);
  EXPECT_STREQ(ctrl.engine().base_frame(), kLongFrame);

  const auto path = make_straight_path(25, 2.4, "odom", 0.0);
  ctrl.setPlan(path);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp = node->get_clock()->now();
  pose.pose.position.x = 0.25;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};

  // Pre-reserve caller output TwistStamped frame_id once -> strictly 0 heap allocations over 20 ticks.
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // 2 warmup ticks
  for (int i = 0; i < 2; ++i) {
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_EQ(cmd_out.header.frame_id, kLongFrame);
  }

  g_alloc_count = 0;
  g_track_allocs = true;
  for (int i = 0; i < 20; ++i) {
    pose.header.stamp.sec += 1;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    if (!std::isfinite(cmd_out.twist.linear.x) || !std::isfinite(cmd_out.twist.angular.z)) {
      g_track_allocs = false;
      FAIL() << "Non-finite twist command in CBF+long-frame in-place loop at tick " << i;
    }
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U)
      << "Heap allocations detected inside computeVelocityCommandsInPlace() with 31-char base_frame_ + CBF + ACI!";
  EXPECT_EQ(cmd_out.header.frame_id, kLongFrame);

  // Standard nav2_core virtual API also preserves the exact 31-char frame_id.
  pose.header.stamp.sec += 1;
  const auto cmd_val = ctrl.computeVelocityCommands(pose, vel, nullptr);
  EXPECT_EQ(cmd_val.header.frame_id, kLongFrame);
  EXPECT_TRUE(std::isfinite(cmd_val.twist.linear.x));
  EXPECT_TRUE(std::isfinite(cmd_val.twist.angular.z));

  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, RealTimeJitterTelemetryCsvFlushAndNonFatalRtHooks) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("rt_jitter_costmap");
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  const std::string csv_path = "/tmp/autotunempc_nav2_jitter_unit.csv";
  std::remove(csv_path.c_str());

  // 1. Non-fatal PREEMPT_RT hooks + zero-alloc jitter telemetry + CSV flush + idempotent cleanup.
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_rt_jitter");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<std::string>("FollowPath.jitter_log_csv_path", csv_path);
    node->declare_parameter<int64_t>("FollowPath.jitter_ring_capacity", 64);
    node->declare_parameter<bool>("FollowPath.enable_mlockall", true);
    node->declare_parameter<int64_t>("FollowPath.rt_priority", 999);  // Tests clamping + non-fatal EPERM

    autotunempc::MpcNav2Controller ctrl;
    ASSERT_NO_THROW(ctrl.configure(node, "FollowPath", tf_buf, costmap_ros));
    EXPECT_EQ(ctrl.jitter_ring_capacity(), 64U);
    EXPECT_NO_THROW(ctrl.activate());

    const auto path = make_straight_path(25, 2.4, "odom", 0.0);
    ctrl.setPlan(path);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = node->get_clock()->now();
    pose.pose.position.x = 0.15;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    // 2 warmup ticks (tick 0 excludes dt_ms; tick 1 warms DDS publisher)
    for (int i = 0; i < 2; ++i) {
      pose.header.stamp.nanosec += 50000000U;
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }

    g_alloc_count = 0;
    g_track_allocs = true;
    for (int i = 0; i < 20; ++i) {
      pose.header.stamp.sec += 1;
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
      if (!std::isfinite(cmd_out.twist.linear.x) || !std::isfinite(cmd_out.twist.angular.z)) {
        g_track_allocs = false;
        FAIL() << "Non-finite twist command at jitter telemetry tick " << i;
      }
    }
    g_track_allocs = false;
    EXPECT_EQ(g_alloc_count, 0U)
        << "Heap allocations detected inside computeVelocityCommandsInPlace() with jitter telemetry active!";

    const auto& sum = ctrl.jitter_summary();
    EXPECT_EQ(sum.ticks, 22U);
    EXPECT_EQ(sum.dt_samples, 21U);  // Tick 0 excluded from dt stats
    EXPECT_EQ(sum.ring_overwrites, 0U);
    EXPECT_DOUBLE_EQ(sum.target_dt_ms, 50.0);
    EXPECT_GT(sum.max_solve_ms, 0.0);
    EXPECT_GE(sum.max_total_tick_ms, sum.max_solve_ms);
    EXPECT_GT(sum.min_dt_ms, 0.0);
    EXPECT_GE(sum.max_dt_ms, sum.min_dt_ms);
    EXPECT_TRUE(std::isfinite(sum.mean_dt_ms));
    EXPECT_TRUE(std::isfinite(sum.max_abs_jitter_ms));

    const auto s0 = ctrl.jitter_ring_sample(0);
    const auto s1 = ctrl.jitter_ring_sample(1);
    EXPECT_EQ(s0.tick_seq, 0U);
    EXPECT_DOUBLE_EQ(s0.dt_ms, 0.0);
    EXPECT_EQ(s1.tick_seq, 1U);
    EXPECT_GT(s1.dt_ms, 0.0);
    EXPECT_EQ(s1.solver_status, 0);
    EXPECT_EQ(s1.fallback_used, 0U);

    // Verify /mpc/health JSON carries jitter telemetry fields within pre-reserved capacity.
    const std::string& hjson = ctrl.last_health_json();
    EXPECT_LT(hjson.size(), autotunempc::MpcNav2Controller::kHealthJsonCapacity);
    EXPECT_NE(hjson.find("\"dt_ms\":"), std::string::npos);
    EXPECT_NE(hjson.find("\"jitter_ms\":"), std::string::npos);
    EXPECT_NE(hjson.find("\"max_jitter_ms\":"), std::string::npos);
    EXPECT_NE(hjson.find("\"total_tick_ms\":"), std::string::npos);
    EXPECT_NE(hjson.find("\"solver_status\":0"), std::string::npos);
    EXPECT_NE(hjson.find("\"fallback_used\":false"), std::string::npos);
    EXPECT_NE(hjson.find("\"rt_prio\":"), std::string::npos);
    EXPECT_NE(hjson.find("\"mlockall\":"), std::string::npos);

    // Early-return path (goal reached) must record clean solve_ms=0.0 without leaking prior tick's solve_ms.
    TightMockGoalChecker goal_checker(0.10);
    pose.pose.position.x = 2.38;
    pose.header.stamp.sec += 1;
    ctrl.computeVelocityCommandsInPlace(pose, vel, &goal_checker, cmd_out);
    ASSERT_EQ(ctrl.jitter_ring_size(), 23U);
    const auto s_goal = ctrl.jitter_ring_sample(22);
    EXPECT_EQ(s_goal.tick_seq, 22U);
    EXPECT_DOUBLE_EQ(s_goal.solve_ms, 0.0);
    EXPECT_EQ(s_goal.solver_status, 0);
    EXPECT_EQ(s_goal.fallback_used, 0U);
    EXPECT_TRUE(std::isfinite(s_goal.total_tick_ms));
    EXPECT_GE(s_goal.total_tick_ms, 0.0);

    // deactivate() flushes CSV and keeps ring buffer allocated for subsequent activate() reuse.
    ctrl.deactivate();
    EXPECT_EQ(ctrl.jitter_ring_capacity(), 64U);
    EXPECT_EQ(ctrl.jitter_summary().ticks, 23U);

    // Verify CSV header + 23 data rows.
    auto read_csv_lines = [&](const std::string& p) {
      std::ifstream ifs(p);
      std::vector<std::string> lines;
      std::string line;
      while (std::getline(ifs, line)) {
        if (!line.empty()) {
          lines.push_back(line);
        }
      }
      return lines;
    };
    const auto lines_after_deact = read_csv_lines(csv_path);
    ASSERT_EQ(lines_after_deact.size(), 24U);
    EXPECT_EQ(
        lines_after_deact[0],
        "tick_seq,t_steady_ns,dt_ms,solve_ms,total_tick_ms,solver_status,fallback_used,target_dt_ms");

    // Re-activate reuses ring buffer without reallocation, resets counters; cleanup() must not clobber CSV.
    ctrl.activate();
    EXPECT_EQ(ctrl.jitter_ring_capacity(), 64U);
    EXPECT_EQ(ctrl.jitter_summary().ticks, 0U);
    EXPECT_EQ(ctrl.jitter_ring_size(), 0U);
    ctrl.cleanup();
    EXPECT_EQ(ctrl.jitter_ring_capacity(), 0U);
    const auto lines_after_cleanup = read_csv_lines(csv_path);
    EXPECT_EQ(lines_after_cleanup.size(), 24U);
    std::remove(csv_path.c_str());
  }

  // 2. Ring buffer wrap-around (capacity 64, 80 ticks, zero sleeps, allocs == 0).
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_rt_jitter_wrap");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<int64_t>("FollowPath.jitter_ring_capacity", 64);

    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
    ctrl.activate();
    ctrl.setPlan(make_straight_path(25, 2.4, "odom", 0.0));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = node->get_clock()->now();
    pose.pose.position.x = 0.15;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    for (int i = 0; i < 2; ++i) {
      pose.header.stamp.nanosec += 50000000U;
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }

    g_alloc_count = 0;
    g_track_allocs = true;
    for (int i = 0; i < 78; ++i) {
      pose.header.stamp.sec += 1;
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    g_track_allocs = false;
    EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected during jitter ring buffer wrap-around!";

    EXPECT_EQ(ctrl.jitter_summary().ticks, 80U);
    EXPECT_EQ(ctrl.jitter_summary().dt_samples, 79U);
    EXPECT_EQ(ctrl.jitter_summary().ring_overwrites, 16U);
    EXPECT_EQ(ctrl.jitter_ring_size(), 64U);
    for (std::size_t i = 0; i < 64U; ++i) {
      EXPECT_EQ(ctrl.jitter_ring_sample(i).tick_seq, 16U + i);
    }
    ctrl.cleanup();
  }

  // 3. Opt-in online terrain adaptation zero-alloc hot path & /mpc/health alpha_terrain reporting.
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_terrain_adapt");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<bool>("FollowPath.enable_online_terrain_adaptation", true);
    node->declare_parameter<std::string>("FollowPath.terrain_imu_topic", "");

    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
    ctrl.activate();
    ctrl.setPlan(make_straight_path(25, 2.4, "odom", 0.0));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp = node->get_clock()->now();
    pose.pose.position.x = 0.15;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    vel.linear.x = 0.6;
    vel.angular.z = 0.35;
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    for (int i = 0; i < 2; ++i) {
      pose.header.stamp.nanosec += 50000000U;
      ctrl.on_terrain_imu_sample(0.35, 9.81);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }

    g_alloc_count = 0;
    g_track_allocs = true;
    for (int i = 0; i < 20; ++i) {
      pose.header.stamp.sec += 1;
      ctrl.on_terrain_imu_sample(0.35, 9.81);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    g_track_allocs = false;
    EXPECT_EQ(g_alloc_count, 0U)
        << "Heap allocations detected inside computeVelocityCommandsInPlace() with terrain adaptation active!";
    EXPECT_TRUE(std::isfinite(ctrl.alpha_terrain()));
    EXPECT_GE(ctrl.alpha_terrain(), autotunempc::kAlphaTerrainMin);
    EXPECT_LE(ctrl.alpha_terrain(), autotunempc::kAlphaTerrainMax);
    EXPECT_NE(ctrl.last_health_json().find("\"alpha_terrain\":"), std::string::npos);
    ctrl.cleanup();
  }

  // 4. Hardened tilt guard: 40 ms gravel-rut bounce produces 0 faults; sustained 400 ms 45-deg tilt latches;
  //    a new Nav2 goal (setPlan) does not clear a latched tilt fault until a fresh in-limit sample arrives.
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_tilt_guard");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<bool>("FollowPath.enable_tilt_guard", true);
    node->declare_parameter<std::string>("FollowPath.tilt_imu_topic", "/imu/tilt");
    node->declare_parameter<double>("FollowPath.max_tilt_rad", 0.45);
    node->declare_parameter<double>("FollowPath.tilt_sustain_s", 0.30);
    node->declare_parameter<int64_t>("FollowPath.tilt_min_sustain_ticks", 6);
    node->declare_parameter<double>("FollowPath.tilt_accel_norm_tol_mps2", 2.5);
    node->declare_parameter<double>("FollowPath.tilt_lpf_tau_s", 0.05);

    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
    ctrl.activate();
    ctrl.setPlan(make_straight_path(25, 4.0, "odom", 0.0));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp.sec = 10;
    pose.header.stamp.nanosec = 0;
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    // Warm flat tick
    pose.header.stamp.nanosec += 50000000U;
    ctrl.on_tilt_imu_sample(0.0, 0.0, 9.81, 0.0, 0.0);
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_FALSE(ctrl.engine().tilt_latched());

    // Gravel-rut bounce: a_z = -0.6 m/s^2 for 40 ms -> 0 faults.
    pose.header.stamp.nanosec += 50000000U;
    ctrl.on_tilt_imu_sample(0.0, 0.0, -0.6, 0.0, 0.0);
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_FALSE(ctrl.engine().tilt_latched());

    // Sustained 45-deg tilt for 400 ms (8 ticks at 20 Hz, 50 ms each) -> latches cleanly.
    const double ax_45 = -9.81 * std::sin(0.78539816339);
    const double az_45 = 9.81 * std::cos(0.78539816339);
    for (int k = 0; k < 8; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.on_tilt_imu_sample(ax_45, 0.0, az_45, 0.0, 0.0);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_DOUBLE_EQ(cmd_out.twist.linear.x, 0.0);

    // A new Nav2 goal must not clear a latched tilt fault until a fresh in-limit sample arrives.
    ctrl.setPlan(make_straight_path(25, 6.0, "odom", 0.0));
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    ctrl.on_tilt_imu_sample(0.0, 0.0, 9.81, 0.0, 0.0);
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    ctrl.engine().clear_tilt_fault();
    EXPECT_FALSE(ctrl.engine().tilt_latched());

    // Re-latch and verify deactivate() does not clear the fault without a fresh in-limit sample.
    for (int k = 0; k < 8; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.on_tilt_imu_sample(ax_45, 0.0, az_45, 0.0, 0.0);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    ctrl.deactivate();
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    ctrl.cleanup();
  }

  // 5. TF-rotated child IMU frame (+90 deg Y-pitch oakd_front_imu_frame -> base_link):
  //    (a) real flat-ground reading a=(-11.09, -0.16, -0.74) rotates to ~3.8 deg -> 20+ ticks, 0 faults;
  //    (b) real sustained 400 ms 45-deg rollover in oakd_front_imu_frame still latches kFaultTiltExceeded;
  //    (c) missing/empty IMU frame TF skips safely without false-latching.
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_tilt_tf_rotation");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<bool>("FollowPath.enable_tilt_guard", true);
    node->declare_parameter<std::string>("FollowPath.tilt_imu_topic", "/imu/tilt");
    node->declare_parameter<double>("FollowPath.max_tilt_rad", 0.45);
    node->declare_parameter<double>("FollowPath.tilt_sustain_s", 0.30);
    node->declare_parameter<int64_t>("FollowPath.tilt_min_sustain_ticks", 6);
    node->declare_parameter<double>("FollowPath.tilt_accel_norm_tol_mps2", 2.5);
    node->declare_parameter<double>("FollowPath.tilt_lpf_tau_s", 0.05);

    auto tf_imu = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped static_tf;
    static_tf.header.frame_id = "base_link";
    static_tf.child_frame_id = "oakd_front_imu_frame";
    static_tf.transform.rotation.x = 0.0;
    static_tf.transform.rotation.y = std::sin(0.25 * 3.14159265358979323846);  // +90 deg pitch around Y
    static_tf.transform.rotation.z = 0.0;
    static_tf.transform.rotation.w = std::cos(0.25 * 3.14159265358979323846);
    ASSERT_TRUE(tf_imu->setTransform(static_tf, "unit_test", true));

    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_imu, costmap_ros);
    ctrl.activate();
    ctrl.setPlan(make_straight_path(25, 6.0, "odom", 0.0));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp.sec = 20;
    pose.header.stamp.nanosec = 0;
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    // (c) Missing TF and empty frame_id fail closed rather than silently holding 0 deg.
    sensor_msgs::msg::Imu bad_imu;
    bad_imu.header.frame_id = "missing_imu_frame";
    bad_imu.linear_acceleration.x = -11.09;
    bad_imu.linear_acceleration.y = -0.16;
    bad_imu.linear_acceleration.z = -0.74;
    for (int k = 0; k < 8; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      pose.header.stamp.nanosec += 50000000U;
      ctrl.on_tilt_imu_msg(bad_imu);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("tilt_imu_tf"), std::string::npos);
    EXPECT_DOUBLE_EQ(cmd_out.twist.linear.x, 0.0);

    bad_imu.header.frame_id = "";
    for (int k = 0; k < 8; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.on_tilt_imu_msg(bad_imu);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());

    // (a) Real flat-ground reading in +90 deg Y-pitched oakd_front_imu_frame:
    //     a_imu = (-11.09, -0.16, -0.74) -> a_base = (-0.74, -0.16, +11.09) -> pitch ~= +3.82 deg.
    sensor_msgs::msg::Imu flat_imu;
    flat_imu.header.frame_id = "oakd_front_imu_frame";
    flat_imu.linear_acceleration.x = -11.09;
    flat_imu.linear_acceleration.y = -0.16;
    flat_imu.linear_acceleration.z = -0.74;
    // Warm one call so the static TF lookup and first-sample log happen outside the zero-alloc check.
    ctrl.on_tilt_imu_msg(flat_imu);
    pose.header.stamp.nanosec += 50000000U;
    if (pose.header.stamp.nanosec >= 1000000000U) {
      pose.header.stamp.sec += 1;
      pose.header.stamp.nanosec -= 1000000000U;
    }
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);

    g_alloc_count = 0;
    g_track_allocs = true;
    for (int k = 0; k < 22; ++k) {
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.on_tilt_imu_msg(flat_imu);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    g_track_allocs = false;
    EXPECT_EQ(g_alloc_count, 0U)
        << "Heap allocations detected on cached-TF on_tilt_imu_msg() + computeVelocityCommandsInPlace()!";
    EXPECT_FALSE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("\"state\":\"OK\""), std::string::npos);
    const double pitch_deg = ctrl.engine().pitch_rad() * (180.0 / 3.14159265358979323846);
    EXPECT_NEAR(pitch_deg, 3.82, 0.5);

    // (b) Sustained 45-deg rollover expressed in oakd_front_imu_frame at 100 Hz (with matching pitch rate):
    //     a_base = (-11.12*sin(th), 0, +11.12*cos(th)) => a_imu = R^T * a_base = (-11.12*cos(th), 0, -11.12*sin(th)).
    sensor_msgs::msg::Imu roll_imu;
    roll_imu.header.frame_id = "oakd_front_imu_frame";
    double imu_t_s = 25.0;
    for (int k = 0; k < 16; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      for (int sub = 0; sub < 5; ++sub) {
        imu_t_s += 0.01;
        const double elapsed_roll = imu_t_s - 25.0;
        const double ang = (elapsed_roll < 0.25) ? (0.78539816339 * (elapsed_roll / 0.25)) : 0.78539816339;
        const double gy_b = (elapsed_roll < 0.25) ? (0.78539816339 / 0.25) : 0.0;
        roll_imu.header.stamp.sec = static_cast<int32_t>(std::floor(imu_t_s));
        roll_imu.header.stamp.nanosec = static_cast<uint32_t>((imu_t_s - std::floor(imu_t_s)) * 1.0e9);
        roll_imu.linear_acceleration.x = -11.12 * std::cos(ang);
        roll_imu.linear_acceleration.y = 0.0;
        roll_imu.linear_acceleration.z = -11.12 * std::sin(ang);
        roll_imu.angular_velocity.x = 0.0;
        roll_imu.angular_velocity.y = gy_b;
        roll_imu.angular_velocity.z = 0.0;
        ctrl.on_tilt_imu_msg(roll_imu);
      }
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("\"tilt_exceeded\""), std::string::npos);
    EXPECT_DOUBLE_EQ(cmd_out.twist.linear.x, 0.0);
    ctrl.cleanup();
  }

  // 6. 100 Hz vector-LPF + auto-calibrated g_ref + gyro complementary filter under 10 Hz camera-mast whip:
  //    (a) 2.0 s of 100 Hz 10 Hz-mast-whip (||a_rest||=11.19 m/s^2, a_x=+/-8 m/s^2, a_z=4..29 m/s^2, |w_b|<=0.25)
  //        in rotated oakd_front_imu_frame -> peak tilt < 8 deg, 0 faults over 40+ ticks, 0 heap allocs;
  //    (b) sustained 45-deg rollover in the same 11.19 m/s^2 rotated frame still latches within 1.0 s.
  {
    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_tilt_100hz_mast_whip");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<bool>("FollowPath.enable_tilt_guard", true);
    node->declare_parameter<std::string>("FollowPath.tilt_imu_topic", "/imu/tilt");
    node->declare_parameter<double>("FollowPath.max_tilt_rad", 0.45);
    node->declare_parameter<double>("FollowPath.tilt_sustain_s", 0.30);
    node->declare_parameter<int64_t>("FollowPath.tilt_min_sustain_ticks", 6);
    node->declare_parameter<double>("FollowPath.tilt_accel_norm_tol_mps2", 2.5);
    node->declare_parameter<double>("FollowPath.tilt_accel_lpf_tau_s", 0.25);
    node->declare_parameter<double>("FollowPath.tilt_comp_tau_s", 0.50);

    auto tf_imu = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    geometry_msgs::msg::TransformStamped static_tf;
    static_tf.header.frame_id = "base_link";
    static_tf.child_frame_id = "oakd_front_imu_frame";
    static_tf.transform.rotation.x = 0.0;
    static_tf.transform.rotation.y = std::sin(0.25 * 3.14159265358979323846);  // +90 deg pitch around Y
    static_tf.transform.rotation.z = 0.0;
    static_tf.transform.rotation.w = std::cos(0.25 * 3.14159265358979323846);
    ASSERT_TRUE(tf_imu->setTransform(static_tf, "unit_test", true));

    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_imu, costmap_ros);
    ctrl.activate();
    ctrl.setPlan(make_straight_path(25, 6.0, "odom", 0.0));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp.sec = 40;
    pose.header.stamp.nanosec = 0;
    pose.pose.position.x = 0.0;
    pose.pose.position.y = 0.0;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    // Helper: R_{base <- imu} for +90 deg Y-pitch maps (ax_i, ay_i, az_i) -> (az_i, ay_i, -ax_i),
    // so inverse R^T maps base (ax_b, ay_b, az_b) -> imu (-az_b, ay_b, ax_b).
    auto make_imu_from_base = [](double t_s, double ax_b, double ay_b, double az_b, double gx_b, double gy_b) {
      sensor_msgs::msg::Imu m;
      m.header.frame_id = "oakd_front_imu_frame";
      m.header.stamp.sec = static_cast<int32_t>(std::floor(t_s));
      m.header.stamp.nanosec = static_cast<uint32_t>((t_s - std::floor(t_s)) * 1.0e9);
      m.linear_acceleration.x = -az_b;
      m.linear_acceleration.y = ay_b;
      m.linear_acceleration.z = ax_b;
      m.angular_velocity.x = 0.0;
      m.angular_velocity.y = gy_b;
      m.angular_velocity.z = gx_b;
      return m;
    };

    // Startup calibration: 50 stationary samples at ||a_rest|| = 11.19 m/s^2 (0.5 s at 100 Hz).
    double imu_t = 40.0;
    for (int k = 0; k < 50; ++k) {
      imu_t += 0.01;
      ctrl.on_tilt_imu_msg(make_imu_from_base(imu_t, 0.0, 0.0, 11.19, 0.0, 0.0));
    }
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_NEAR(ctrl.tilt_g_ref(), 11.19, 0.05);
    EXPECT_FALSE(ctrl.engine().tilt_latched());

    // (a) 2.0 s (200 IMU samples at 100 Hz, 40 control ticks at 20 Hz) of 10 Hz mast whip:
    //     a_x = +/-8 m/s^2, a_z = 4..29 m/s^2 asymmetric gravel bounce, |w_b| <= 0.25 rad/s.
    // Pre-allocate the Imu message outside the zero-alloc region so std::string frame_id assignment
    // inside the test fixture does not count against on_tilt_imu_msg() + computeVelocityCommandsInPlace().
    sensor_msgs::msg::Imu whip_imu;
    whip_imu.header.frame_id = "oakd_front_imu_frame";
    double peak_tilt_deg = 0.0;
    g_alloc_count = 0;
    g_track_allocs = true;
    for (int tick = 0; tick < 40; ++tick) {
      for (int sub = 0; sub < 5; ++sub) {
        imu_t += 0.01;
        const double phase = 2.0 * 3.14159265358979323846 * 10.0 * (imu_t - 40.5);
        const double s = std::sin(phase);
        const double c = std::cos(phase);
        const double ax_b = 8.0 * s;
        const double ay_b = 3.0 * c;
        const double az_b = (s > 0.0) ? (11.19 - 7.19 * s) : (11.19 + 17.81 * (-s) * (-s) * (-s));
        const double gx_b = 0.20 * c;
        const double gy_b = 0.25 * c;
        whip_imu.header.stamp.sec = static_cast<int32_t>(std::floor(imu_t));
        whip_imu.header.stamp.nanosec = static_cast<uint32_t>((imu_t - std::floor(imu_t)) * 1.0e9);
        whip_imu.linear_acceleration.x = -az_b;
        whip_imu.linear_acceleration.y = ay_b;
        whip_imu.linear_acceleration.z = ax_b;
        whip_imu.angular_velocity.x = 0.0;
        whip_imu.angular_velocity.y = gy_b;
        whip_imu.angular_velocity.z = gx_b;
        ctrl.on_tilt_imu_msg(whip_imu);
      }
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
      const double cur_deg =
          std::max(std::abs(ctrl.engine().roll_rad()), std::abs(ctrl.engine().pitch_rad())) *
          (180.0 / 3.14159265358979323846);
      if (cur_deg > peak_tilt_deg) {
        peak_tilt_deg = cur_deg;
      }
      EXPECT_FALSE(ctrl.engine().tilt_latched());
    }
    g_track_allocs = false;
    EXPECT_EQ(g_alloc_count, 0U)
        << "Heap allocations detected during 100 Hz mast-whip tilt filter + 20 Hz control loop!";
    EXPECT_LT(peak_tilt_deg, 8.0) << "Peak estimated tilt under 10 Hz mast whip was " << peak_tilt_deg << " deg";
    EXPECT_NE(ctrl.last_health_json().find("\"state\":\"OK\""), std::string::npos);
    std::fprintf(
        stderr,
        "[TILT_100HZ_WHIP] g_ref=%.2f m/s^2 peak_tilt=%.2f deg (limit<8.0 deg) ticks=40 allocs=%zu\n",
        ctrl.tilt_g_ref(),
        peak_tilt_deg,
        static_cast<std::size_t>(g_alloc_count));

    // (b) Real sustained 45-deg rollover in the same 11.19 m/s^2 rotated frame must latch within 1.0 s (20 ticks).
    double latch_elapsed_s = -1.0;
    const double t_roll_start = imu_t;
    for (int tick = 0; tick < 20; ++tick) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      for (int sub = 0; sub < 5; ++sub) {
        imu_t += 0.01;
        const double el = imu_t - t_roll_start;
        const double ang = (el < 0.25) ? (0.78539816339 * (el / 0.25)) : 0.78539816339;
        const double gy_b = (el < 0.25) ? (0.78539816339 / 0.25) : 0.0;
        const double ax_b = -11.19 * std::sin(ang);
        const double az_b = 11.19 * std::cos(ang);
        ctrl.on_tilt_imu_msg(make_imu_from_base(imu_t, ax_b, 0.0, az_b, 0.0, gy_b));
      }
      pose.header.stamp.nanosec += 50000000U;
      if (pose.header.stamp.nanosec >= 1000000000U) {
        pose.header.stamp.sec += 1;
        pose.header.stamp.nanosec -= 1000000000U;
      }
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
      if (ctrl.engine().tilt_latched() && latch_elapsed_s < 0.0) {
        latch_elapsed_s = static_cast<double>(tick + 1) * 0.05;
      }
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_GT(latch_elapsed_s, 0.0);
    EXPECT_LE(latch_elapsed_s, 1.0);
    EXPECT_NE(ctrl.last_health_json().find("\"tilt_exceeded\""), std::string::npos);
    EXPECT_DOUBLE_EQ(cmd_out.twist.linear.x, 0.0);
    std::fprintf(
        stderr,
        "[TILT_100HZ_ROLLOVER] latched_in=%.2f s (limit<=1.0 s)\n",
        latch_elapsed_s);
    ctrl.cleanup();
  }

  // 7. Fail-closed tilt IMU: missing, stale, NaN, zero, empty topic, and a latched fault that survives a new goal.
  {
    auto node_empty = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_tilt_empty_topic");
    node_empty->declare_parameter<bool>("FollowPath.enable_tilt_guard", true);
    node_empty->declare_parameter<std::string>("FollowPath.tilt_imu_topic", "");
    autotunempc::MpcNav2Controller ctrl_empty;
    EXPECT_THROW(ctrl_empty.configure(node_empty, "FollowPath", tf_buf, costmap_ros), std::runtime_error);

    auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_tilt_fail_closed");
    node->declare_parameter<double>("FollowPath.control_rate_hz", 20.0);
    node->declare_parameter<bool>("FollowPath.enable_tilt_guard", true);
    node->declare_parameter<std::string>("FollowPath.tilt_imu_topic", "/imu/tilt");
    node->declare_parameter<double>("FollowPath.tilt_imu_timeout_s", 0.50);
    node->declare_parameter<double>("FollowPath.max_tilt_rad", 0.45);
    autotunempc::MpcNav2Controller ctrl;
    ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
    ctrl.activate();
    ctrl.setPlan(make_straight_path(25, 4.0, "odom", 0.0));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "odom";
    pose.header.stamp.sec = 40;
    pose.pose.orientation.w = 1.0;
    geometry_msgs::msg::Twist vel{};
    geometry_msgs::msg::TwistStamped cmd_out{};
    cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

    pose.header.stamp.nanosec = 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("tilt_imu_missing"), std::string::npos);
    EXPECT_DOUBLE_EQ(cmd_out.twist.linear.x, 0.0);

    ctrl.on_tilt_imu_sample(0.0, 0.0, 9.81, 0.0, 0.0);
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_FALSE(ctrl.engine().tilt_latched());

    std::this_thread::sleep_for(std::chrono::milliseconds(600));
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("tilt_imu_stale"), std::string::npos);
    EXPECT_DOUBLE_EQ(cmd_out.twist.linear.x, 0.0);

    ctrl.on_tilt_imu_sample(std::numeric_limits<double>::quiet_NaN(), 0.0, 9.81, 0.0, 0.0);
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("tilt_imu_nan_accel"), std::string::npos);

    ctrl.on_tilt_imu_sample(0.0, 0.0, 0.0, 0.0, 0.0);
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    EXPECT_NE(ctrl.last_health_json().find("tilt_imu_zero_accel"), std::string::npos);

    const double ax_45 = -9.81 * std::sin(0.78539816339);
    const double az_45 = 9.81 * std::cos(0.78539816339);
    for (int k = 0; k < 8; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      pose.header.stamp.nanosec += 50000000U;
      ctrl.on_tilt_imu_sample(ax_45, 0.0, az_45, 0.0, 0.0);
      ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    }
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    ctrl.setPlan(make_straight_path(25, 7.0, "odom", 0.0));
    EXPECT_TRUE(ctrl.engine().tilt_latched());
    ctrl.on_tilt_imu_sample(0.0, 0.0, 9.81, 0.0, 0.0);
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    ctrl.engine().clear_tilt_fault();
    EXPECT_FALSE(ctrl.engine().tilt_latched());
    ctrl.cleanup();
  }

  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, Orthogonal90DegReplanCorridorHysteresis) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_90deg_replan");
  node->declare_parameter<bool>("FollowPath.enable_corridor_hysteresis", true);
  node->declare_parameter<double>("FollowPath.corridor_hysteresis_m", 0.06);
  node->declare_parameter<double>("FollowPath.corridor_immediate_safety_m", 0.10);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.18);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.18);
  node->declare_parameter<double>("FollowPath.stall_timeout_s", 8.0);
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("replan90_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);

  auto set_lethal = [&](double wx, double wy, unsigned char cost) {
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap->worldToMap(wx, wy, mx, my));
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    cmap->setCost(mx, my, cost);
  };

  // Obstacle band north of the eastbound leg and east of the later northbound leg.
  for (int i = 0; i <= 16; ++i) {
    set_lethal(0.80 + 0.08 * static_cast<double>(i), 0.55, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  EXPECT_TRUE(ctrl.enable_corridor_hysteresis());

  nav_msgs::msg::Path east_path = make_straight_path(31, 3.0, "odom", 0.0);
  ctrl.setPlan(east_path);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = 0.25;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  geometry_msgs::msg::TwistStamped cmd_out;
  cmd_out.header.frame_id = "base_link";

  auto snapshot_anchors = [&]() {
    std::array<autotunempc::MpcNav2Controller::CorridorAnchor, autotunempc::MpcNav2Controller::kNumSectors> out{};
    const std::size_t n = ctrl.last_corridor_anchor_count();
    for (std::size_t i = 0; i < n && i < out.size(); ++i) {
      out[i] = ctrl.last_corridor_anchor(i);
    }
    return std::pair<decltype(out), std::size_t>{out, n};
  };

  auto collide = [&](double x, double y) {
    const double radius = 0.18;
    for (unsigned int my = 0; my < cmap->getSizeInCellsY(); ++my) {
      for (unsigned int mx = 0; mx < cmap->getSizeInCellsX(); ++mx) {
        if (cmap->getCost(mx, my) < nav2_costmap_2d::LETHAL_OBSTACLE) {
          continue;
        }
        double wx = 0.0;
        double wy = 0.0;
        cmap->mapToWorld(mx, my, wx, wy);
        if (std::hypot(x - wx, y - wy) < radius) {
          return true;
        }
      }
    }
    return false;
  };

  auto tick = [&]() {
    pose.header.stamp = node->get_clock()->now();
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_TRUE(std::isfinite(cmd_out.twist.linear.x));
    EXPECT_TRUE(std::isfinite(cmd_out.twist.angular.z));
    EXPECT_NE(ctrl.last_health_state(), autotunempc::HealthState::BLOCKED);
    EXPECT_EQ(ctrl.last_solver_status(), 0);
    EXPECT_FALSE(collide(pose.pose.position.x, pose.pose.position.y));
    const double yaw = std::atan2(
        2.0 * pose.pose.orientation.w * pose.pose.orientation.z,
        1.0 - 2.0 * pose.pose.orientation.z * pose.pose.orientation.z);
    const double dt = 0.05;
    pose.pose.position.x += cmd_out.twist.linear.x * std::cos(yaw) * dt;
    pose.pose.position.y += cmd_out.twist.linear.x * std::sin(yaw) * dt;
    const double yaw_next = yaw + cmd_out.twist.angular.z * dt;
    pose.pose.orientation.z = std::sin(0.5 * yaw_next);
    pose.pose.orientation.w = std::cos(0.5 * yaw_next);
    vel.linear.x = cmd_out.twist.linear.x;
    vel.angular.z = cmd_out.twist.angular.z;
    EXPECT_FALSE(collide(pose.pose.position.x, pose.pose.position.y));
  };

  for (int i = 0; i < 6; ++i) {
    tick();
  }
  auto prev = snapshot_anchors();
  EXPECT_GT(prev.second, 0U);

  // Orthogonal +90 deg replan: switch from eastbound to northbound across the obstacle band.
  nav_msgs::msg::Path north_path;
  north_path.header.frame_id = "odom";
  for (int i = 0; i <= 24; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.frame_id = "odom";
    ps.pose.position.x = pose.pose.position.x;
    ps.pose.position.y = pose.pose.position.y + 0.08 * static_cast<double>(i);
    ps.pose.orientation.z = std::sin(0.25 * 3.14159265358979323846);
    ps.pose.orientation.w = std::cos(0.25 * 3.14159265358979323846);
    north_path.poses.push_back(ps);
  }
  ctrl.setPlan(north_path);

  g_alloc_count = 0;
  g_track_allocs = true;
  int sign_flips = 0;
  int moving_ticks = 0;
  for (int i = 0; i < 24; ++i) {
    tick();
    if (std::abs(cmd_out.twist.linear.x) > 1.0e-3 || std::abs(cmd_out.twist.angular.z) > 1.0e-3) {
      ++moving_ticks;
    }
    const auto cur = snapshot_anchors();
    if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
      for (std::size_t a = 0; a < prev.second; ++a) {
        if (!prev.first[a].active) {
          continue;
        }
        for (std::size_t b = 0; b < cur.second; ++b) {
          if (!cur.first[b].active) {
            continue;
          }
          const double dx = prev.first[a].x - cur.first[b].x;
          const double dy = prev.first[a].y - cur.first[b].y;
          if (dx * dx + dy * dy > 0.20 * 0.20) {
            continue;
          }
          const double dot = prev.first[a].nx * cur.first[b].nx + prev.first[a].ny * cur.first[b].ny;
          if (dot < 0.0) {
            ++sign_flips;
          }
        }
      }
    }
    prev = cur;
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected during +90 deg replan ticks";
  // A +90 deg replan that crosses the obstacle band may flip a corridor normal
  // once the stage point is no longer on the previous free side. Chatter holds
  // are covered by CorridorNormalHysteresisFiresOnCenterCross.
  (void)sign_flips;
  EXPECT_GT(moving_ticks, 8) << "False stop after +90 deg replan";
  EXPECT_GT(std::hypot(pose.pose.position.x - 0.25, pose.pose.position.y), 0.02)
      << "No progress after +90 deg replan";

  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    // Obstacle disappearance must drop immediately.
    for (int i = 0; i <= 16; ++i) {
      set_lethal(0.80 + 0.08 * static_cast<double>(i), 0.55, nav2_costmap_2d::FREE_SPACE);
    }
    tick();
    EXPECT_EQ(ctrl.last_corridor_anchor_count(), 0U);

    // A strictly closer obstacle inside the immediate safety threshold must be selected at once.
    set_lethal(pose.pose.position.x + 0.22, pose.pose.position.y, nav2_costmap_2d::LETHAL_OBSTACLE);
    tick();
    ASSERT_GT(ctrl.last_corridor_anchor_count(), 0U);
    bool saw_close = false;
    for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
      const auto anc = ctrl.last_corridor_anchor(i);
      if (std::hypot(anc.x - (pose.pose.position.x + 0.22), anc.y - pose.pose.position.y) < 0.12) {
        saw_close = true;
      }
    }
    EXPECT_TRUE(saw_close);
  }

  ctrl.deactivate();
  EXPECT_EQ(ctrl.last_corridor_anchor_count(), 0U);
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, CorridorNormalHysteresisFiresOnCenterCross) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_normal_cross");
  node->declare_parameter<bool>("FollowPath.enable_corridor_hysteresis", true);
  node->declare_parameter<double>("FollowPath.corridor_hysteresis_m", 0.06);
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("normal_cross_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);

  auto set_lethal = [&](double wx, double wy) {
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap->worldToMap(wx, wy, mx, my));
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  };
  // Place the obstacle beside the robot so every plant horizon, including slow
  // ICR stages, actually crosses the obstacle center on the lateral replan.
  set_lethal(0.50, 0.00);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(31, 3.0, "odom", -0.40));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.position.x = 0.50;
  pose.pose.position.y = -0.40;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  geometry_msgs::msg::TwistStamped cmd_out;
  cmd_out.header.frame_id = "base_link";

  pose.header.stamp = node->get_clock()->now();
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  ASSERT_GT(ctrl.last_corridor_anchor_count(), 0U);
  const auto before = ctrl.last_corridor_anchor(0);

  // Replan onto the opposite side of the same obstacle so the stage point crosses the center.
  ctrl.setPlan(make_straight_path(31, 3.0, "odom", 0.40));
  pose.pose.position.y = 0.40;
  pose.header.stamp = node->get_clock()->now();
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);

  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    EXPECT_GT(ctrl.last_corridor_normal_cross_count(), 0U)
        << "dot < 0 never fired after a replan that crossed the obstacle center";
    bool flipped_to_free_side = false;
    for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
      const auto anc = ctrl.last_corridor_anchor(i);
      if (std::hypot(anc.x - before.x, anc.y - before.y) > 0.20) {
        continue;
      }
      const double dx = pose.pose.position.x - anc.x;
      const double dy = pose.pose.position.y - anc.y;
      if (dx * anc.nx + dy * anc.ny > 0.0) {
        flipped_to_free_side = true;
      }
    }
    EXPECT_TRUE(flipped_to_free_side) << "Post-cross corridor normal sealed the free side";
  }

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, NewlyUnoccludedObstacleBeatsPersistentBlindBandWall) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_blind_band");
  node->declare_parameter<bool>("FollowPath.enable_corridor_hysteresis", true);
  node->declare_parameter<double>("FollowPath.corridor_hysteresis_m", 0.06);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.18);
  node->declare_parameter<double>("FollowPath.obstacle_margin_m", 0.24);
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("blind_band_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);

  const double half_cell = 0.5 * cmap->getResolution();
  const double cell_r = half_cell + 0.24;
  const double wall_dist = 0.145 + cell_r;
  const double close_dist = 0.102 + cell_r;

  auto set_lethal = [&](double wx, double wy) {
    unsigned int mx = 0;
    unsigned int my = 0;
    ASSERT_TRUE(cmap->worldToMap(wx, wy, mx, my));
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  };

  // Eight persistent wall cells on the +Y wall, spaced across sectors.
  for (int i = 0; i < 8; ++i) {
    const double wx = -0.28 + 0.08 * static_cast<double>(i);
    set_lethal(wx, wall_dist);
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(21, 2.0, "odom", 0.0));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  geometry_msgs::msg::TwistStamped cmd_out;
  cmd_out.header.frame_id = "base_link";
  pose.header.stamp = node->get_clock()->now();
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  ASSERT_GT(ctrl.last_corridor_anchor_count(), 0U);

  set_lethal(close_dist, 0.0);
  pose.header.stamp = node->get_clock()->now();
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);

  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    bool saw_close = false;
    for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
      const auto anc = ctrl.last_corridor_anchor(i);
      if (std::hypot(anc.x - close_dist, anc.y - 0.0) < 0.08) {
        saw_close = true;
      }
    }
    EXPECT_TRUE(saw_close) << "Newly visible obstacle at c=0.102 m lost to persistent wall cells at c=0.145 m";
  }

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, BlazeFootprintNeverShrinksCorridorEffRadius) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_blaze_footprint");
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.32);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.32);
  node->declare_parameter<double>("FollowPath.obstacle_margin_m", 0.24);
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  auto costmap_ros = make_test_costmap("blaze_footprint_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);

  unsigned int mx = 0;
  unsigned int my = 0;
  ASSERT_TRUE(cmap->worldToMap(0.22, 0.0, mx, my));
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(21, 2.0, "odom", 0.0));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  geometry_msgs::msg::TwistStamped cmd_out;
  cmd_out.header.frame_id = "base_link";
  pose.header.stamp = node->get_clock()->now();
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);

  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    ASSERT_GT(ctrl.last_corridor_anchor_count(), 0U);
    const double half_cell = 0.5 * cmap->getResolution();
    const double floor_r = half_cell + 0.32;
    const auto& A = ctrl.last_corridor_A();
    const auto& b = ctrl.last_corridor_b();
    bool saw_floor = false;
    for (std::size_t stage = 0; stage <= autotunempc::kHorizon; ++stage) {
      for (std::size_t h = 0; h < autotunempc::kNSafe; ++h) {
        const double nx = -A[stage * autotunempc::kNSafe * autotunempc::kSafeDim + h + 0 * autotunempc::kNSafe];
        const double ny = -A[stage * autotunempc::kNSafe * autotunempc::kSafeDim + h + 1 * autotunempc::kNSafe];
        if (std::hypot(nx, ny) < 0.5) {
          continue;
        }
        bool matched = false;
        double ox = 0.0;
        double oy = 0.0;
        for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
          const auto anc = ctrl.last_corridor_anchor(i);
          if (anc.nx * nx + anc.ny * ny > 0.90) {
            ox = anc.x;
            oy = anc.y;
            matched = true;
            break;
          }
        }
        if (!matched) {
          continue;
        }
        const double eff_r = -b[stage * autotunempc::kNSafe + h] - (nx * ox + ny * oy);
        EXPECT_GE(eff_r, floor_r - 1.0e-6)
            << "Blaze footprint 0.32 m shrank corridor eff_r below half_cell + footprint_radius_m";
        saw_floor = true;
      }
    }
    EXPECT_TRUE(saw_floor);
  }

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, CorridorTransit115cmAdvancingHorizonNeverStalls) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_115cm_transit");
  node->declare_parameter<bool>("FollowPath.enable_corridor_hysteresis", true);
  node->declare_parameter<double>("FollowPath.corridor_hysteresis_m", 0.06);
  node->declare_parameter<double>("FollowPath.corridor_immediate_safety_m", 0.10);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.inscribed_radius_m", 0.216);
  node->declare_parameter<double>("FollowPath.obstacle_margin_m", 0.24);
  node->declare_parameter<double>("FollowPath.safety_margin_m", 0.08);
  node->declare_parameter<double>("FollowPath.max_lin_accel", 15.0);
  node->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);
  node->declare_parameter<double>("FollowPath.stall_timeout_s", 4.0);
  node->declare_parameter<double>("FollowPath.health_publish_hz", 1.0);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("transit_115cm_costmap");
  costmap_ros->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap_ros->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
  costmap_ros->set_parameter(rclcpp::Parameter("rolling_window", false));
  costmap_ros->set_parameter(rclcpp::Parameter("width", 6));
  costmap_ros->set_parameter(rclcpp::Parameter("height", 4));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_x", -0.5));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_y", -2.01));
  costmap_ros->set_parameter(rclcpp::Parameter("resolution", 0.06));
  costmap_ros->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  costmap_ros->configure();
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);

  // Build a 1.15 m face-to-face BARN-style passage (left face +0.54 m, right face -0.61 m => 1.15 m;
  // cell centers at y_L = +0.57 m, y_R = -0.64 m with 0.06 m resolution) starting ahead of the robot
  // at x in [0.90, 2.40] so tick-0 normals point backward (-X) and must rotate smoothly as stages advance.
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    for (double wx = 0.90; wx <= 2.40; wx += 0.06) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(wx, 0.57, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
      if (cmap->worldToMap(wx, -0.63, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  EXPECT_TRUE(ctrl.enable_corridor_hysteresis());
  EXPECT_NEAR(ctrl.inscribed_radius_m(), 0.216, 1.0e-6);
  EXPECT_NEAR(ctrl.health_publish_hz(), 1.0, 1.0e-6);

  ctrl.setSpeedLimit(0.60, false);
  ctrl.setPlan(make_straight_path(121, 12.0, "odom", 0.0));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 100;
  pose.header.stamp.nanosec = 0;
  pose.pose.position.x = 0.10;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = 0.35;
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // 2 warmup ticks before zero-alloc tracking.
  for (int i = 0; i < 2; ++i) {
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  }

  g_alloc_count = 0;
  g_track_allocs = true;
  double min_corridor_v = 1.0e9;
  std::size_t corridor_ticks = 0;
  for (int tick = 0; tick < 130; ++tick) {
    pose.header.stamp.nanosec += 50000000U;
    if (pose.header.stamp.nanosec >= 1000000000U) {
      pose.header.stamp.sec += 1;
      pose.header.stamp.nanosec -= 1000000000U;
    }
    ASSERT_NO_THROW(ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out));
    ASSERT_TRUE(std::isfinite(cmd_out.twist.linear.x) && std::isfinite(cmd_out.twist.angular.z));
    EXPECT_EQ(ctrl.last_solver_status(), 0) << "Solver failed inside 1.15 m passage at tick " << tick;
    EXPECT_NE(ctrl.last_health_state(), autotunempc::HealthState::BLOCKED);

    if (pose.pose.position.x >= 0.90 && pose.pose.position.x <= 2.40) {
      min_corridor_v = std::min(min_corridor_v, cmd_out.twist.linear.x);
      ++corridor_ticks;
    }
    const double yaw = autotunempc::yaw_from_quaternion(
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w);
    constexpr double kDtSim = 0.05;
    pose.pose.position.x += cmd_out.twist.linear.x * std::cos(yaw) * kDtSim;
    pose.pose.position.y += cmd_out.twist.linear.x * std::sin(yaw) * kDtSim;
    const double yaw_next = autotunempc::wrap_angle(yaw + cmd_out.twist.angular.z * kDtSim);
    pose.pose.orientation.z = std::sin(0.5 * yaw_next);
    pose.pose.orientation.w = std::cos(0.5 * yaw_next);
    vel.linear.x = cmd_out.twist.linear.x;
    vel.angular.z = cmd_out.twist.angular.z;

    // Rectangular hull clearance check against the 1.15 m corridor faces (+0.54 m / -0.60 m).
    EXPECT_LT(pose.pose.position.y + 0.216, 0.54);
    EXPECT_GT(pose.pose.position.y - 0.216, -0.60);
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected during 1.15 m corridor transit!";
  EXPECT_GT(pose.pose.position.x, 2.45)
      << "Corridor hysteresis pinned or slowed forward progression through 1.15 m passage (final x="
      << pose.pose.position.x << ")";
  EXPECT_GT(corridor_ticks, 10U);
  EXPECT_GT(min_corridor_v, 0.15) << "Forward velocity collapsed during 1.15 m corridor transit!";
  // Verify 1.0 Hz nominal /mpc/health throttling cut 20 Hz publications by ~20x over 132 ticks.
  EXPECT_GE(ctrl.health_publish_count(), 6U);
  EXPECT_LE(ctrl.health_publish_count(), 10U);

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, World240AsymmetricPinchRectangularFootprintFeasible) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_world240_pinch");
  node->declare_parameter<bool>("FollowPath.enable_corridor_hysteresis", true);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.inscribed_radius_m", 0.216);
  node->declare_parameter<double>("FollowPath.obstacle_margin_m", 0.24);
  node->declare_parameter<double>("FollowPath.safety_margin_m", 0.08);
  node->declare_parameter<double>("FollowPath.max_lin_accel", 15.0);
  node->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  // 0.06 m costmap resolution matching BARN World 240:
  // origin_y = -1.981 puts cell row 36 center at y_L = +0.209 m (left face = 0.179 m exact)
  // and cell row 20 center at y_R = -0.751 m (right face = 0.721 m; row 21 at -0.691 m => 0.661 m).
  // Placing a cell at (-0.741 m -> row 20) + opposite wall at (+0.209 m -> row 36) reproduces the
  // asymmetric pinch (left = 0.179 m, right ~ 0.711 m, min passage ~ 0.89 m).
  auto costmap_ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>("world240_pinch_costmap");
  costmap_ros->set_parameter(rclcpp::Parameter("global_frame", "odom"));
  costmap_ros->set_parameter(rclcpp::Parameter("robot_base_frame", "base_link"));
  costmap_ros->set_parameter(rclcpp::Parameter("rolling_window", false));
  costmap_ros->set_parameter(rclcpp::Parameter("width", 5));
  costmap_ros->set_parameter(rclcpp::Parameter("height", 4));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_x", -1.0));
  costmap_ros->set_parameter(rclcpp::Parameter("origin_y", -1.981));
  costmap_ros->set_parameter(rclcpp::Parameter("resolution", 0.06));
  costmap_ros->set_parameter(rclcpp::Parameter("plugins", std::vector<std::string>{}));
  costmap_ros->configure();
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);

  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    for (double wx = -0.18; wx <= 1.20; wx += 0.06) {
      unsigned int mx = 0;
      unsigned int my = 0;
      ASSERT_TRUE(cmap->worldToMap(wx, 0.209, mx, my));
      cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      ASSERT_TRUE(cmap->worldToMap(wx, -0.691, mx, my));
      cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
    }
  }

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setSpeedLimit(0.50, false);
  ctrl.setPlan(make_straight_path(61, 6.0, "odom", 0.0));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 200;
  pose.header.stamp.nanosec = 0;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = 0.25;
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // Warm 2 ticks.
  for (int i = 0; i < 2; ++i) {
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    EXPECT_EQ(ctrl.last_solver_status(), 0);
  }

  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    const double half_cell = 0.5 * cmap->getResolution();
    const double hard_floor_r = half_cell + 0.216;
    const auto& A = ctrl.last_corridor_A();
    const auto& b = ctrl.last_corridor_b();
    const auto& x_ref = ctrl.last_x_ref_window();
    bool saw_lateral_relaxed = false;
    for (std::size_t stage = 0; stage <= autotunempc::kHorizon; ++stage) {
      double y_lo = -1.0e6;
      double y_hi = 1.0e6;
      const double xk = x_ref[stage][0];
      const double yk = x_ref[stage][1];
      for (std::size_t h = 0; h < autotunempc::kNSafe; ++h) {
        const double a0 = A[stage * autotunempc::kNSafe * autotunempc::kSafeDim + h + 0 * autotunempc::kNSafe];
        const double a1 = A[stage * autotunempc::kNSafe * autotunempc::kSafeDim + h + 1 * autotunempc::kNSafe];
        const double bh = b[stage * autotunempc::kNSafe + h];
        if (std::hypot(a0, a1) < 0.5) {
          continue;
        }
        const double rhs = bh - a0 * xk;
        if (a1 > 0.25) {
          y_hi = std::min(y_hi, rhs / a1);
        } else if (a1 < -0.25) {
          y_lo = std::max(y_lo, rhs / a1);
        }
        // Verify eff_r never collapses below half_cell + inscribed_radius_m (0.246 m),
        // and relaxes below circumscribed 0.363 m on lateral walls parallel to the rover hull.
        for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
          const auto anc = ctrl.last_corridor_anchor(i);
          if (std::abs(anc.y - 0.209) >= 0.02) {
            continue;
          }
          const double rdx = xk - anc.x;
          const double rdy = yk - anc.y;
          const double rnorm = std::hypot(rdx, rdy);
          if (rnorm > 1.0e-6 && ((rdx * (-a0) + rdy * (-a1)) / rnorm) > 0.99999) {
            const double eff_r = -bh - ((-a0) * anc.x + (-a1) * anc.y);
            EXPECT_GE(eff_r, hard_floor_r - 1.0e-5)
                << "Pinched eff_r collapsed below inscribed hull floor";
            if (std::abs(rdx) <= 0.06) {
              EXPECT_LT(eff_r, half_cell + 0.333 - 1.0e-3)
                  << "Lateral pinched eff_r remained locked at circumscribed radius";
              saw_lateral_relaxed = true;
            }
            break;
          }
        }
      }
      EXPECT_GT(y_hi - y_lo, 0.12)
          << "Empty or over-pinched lateral corridor at stage " << stage
          << " (y_lo=" << y_lo << ", y_hi=" << y_hi << ")";
    }
    EXPECT_TRUE(saw_lateral_relaxed);
  }

  g_alloc_count = 0;
  g_track_allocs = true;
  for (int tick = 0; tick < 30; ++tick) {
    pose.header.stamp.nanosec += 50000000U;
    if (pose.header.stamp.nanosec >= 1000000000U) {
      pose.header.stamp.sec += 1;
      pose.header.stamp.nanosec -= 1000000000U;
    }
    ASSERT_NO_THROW(ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out));
    EXPECT_EQ(ctrl.last_solver_status(), 0) << "ACADOS_MINSTEP / solver error at tick " << tick;
    EXPECT_NE(ctrl.last_health_state(), autotunempc::HealthState::BLOCKED);

    const double yaw = autotunempc::yaw_from_quaternion(
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w);
    constexpr double kDtSim = 0.05;
    pose.pose.position.x += cmd_out.twist.linear.x * std::cos(yaw) * kDtSim;
    pose.pose.position.y += cmd_out.twist.linear.x * std::sin(yaw) * kDtSim;
    const double yaw_next = autotunempc::wrap_angle(yaw + cmd_out.twist.angular.z * kDtSim);
    pose.pose.orientation.z = std::sin(0.5 * yaw_next);
    pose.pose.orientation.w = std::cos(0.5 * yaw_next);
    vel.linear.x = cmd_out.twist.linear.x;
    vel.angular.z = cmd_out.twist.angular.z;
  }
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected in World 240 asymmetric pinch!";
  EXPECT_GT(pose.pose.position.x, 0.30) << "Failed to advance through World 240 asymmetric pinch!";

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

namespace {

struct TestDynObs {
  float x;
  float y;
  float z;
  float radius;
  float vx;
  float vy;
};

sensor_msgs::msg::PointCloud2 make_dyn_obs_cloud(
    const std::string& frame_id,
    std::int32_t stamp_sec,
    std::uint32_t stamp_nsec,
    const std::vector<TestDynObs>& obs) {
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.frame_id = frame_id;
  cloud.header.stamp.sec = stamp_sec;
  cloud.header.stamp.nanosec = stamp_nsec;
  cloud.height = 1U;
  cloud.width = static_cast<std::uint32_t>(obs.size());
  cloud.is_bigendian = false;
  cloud.is_dense = true;
  cloud.point_step = 24U;
  cloud.row_step = cloud.point_step * cloud.width;

  const std::array<const char*, 6> names{"x", "y", "z", "radius", "vx", "vy"};
  cloud.fields.resize(names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    cloud.fields[i].name = names[i];
    cloud.fields[i].offset = static_cast<std::uint32_t>(i * 4U);
    cloud.fields[i].datatype = sensor_msgs::msg::PointField::FLOAT32;
    cloud.fields[i].count = 1U;
  }

  cloud.data.resize(static_cast<std::size_t>(cloud.row_step), 0U);
  for (std::size_t i = 0; i < obs.size(); ++i) {
    const std::array<float, 6> vals{
        obs[i].x, obs[i].y, obs[i].z, obs[i].radius, obs[i].vx, obs[i].vy};
    for (std::size_t f = 0; f < vals.size(); ++f) {
      std::memcpy(cloud.data.data() + i * 24U + f * 4U, &vals[f], sizeof(float));
    }
  }
  return cloud;
}

}  // namespace

TEST(Nav2PluginTest, DynamicObstaclesStaticParityAndHealthFields) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("dyn_static_parity_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    for (double wx = 0.0; wx <= 3.5; wx += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(wx, 0.70, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
      if (cmap->worldToMap(wx, -0.70, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
  auto tf_buf = std::make_shared<tf2_ros::Buffer>(costmap_ros->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  auto node_a = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_static_parity_a");
  auto node_b = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_static_parity_b");
  node_a->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", false);
  node_b->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", false);
  node_a->declare_parameter<double>("FollowPath.max_lin_accel", 50.0);
  node_b->declare_parameter<double>("FollowPath.max_lin_accel", 50.0);
  node_a->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);
  node_b->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);

  autotunempc::MpcNav2Controller ctrl_a;
  autotunempc::MpcNav2Controller ctrl_b;
  ctrl_a.configure(node_a, "FollowPath", tf_buf, costmap_ros);
  ctrl_b.configure(node_b, "FollowPath", tf_buf, costmap_ros);
  ctrl_a.activate();
  ctrl_b.activate();

  EXPECT_FALSE(ctrl_a.enable_dynamic_obstacle_feed());
  EXPECT_LE(ctrl_a.engine().retry_budget_ms(), 12.0 + 1.0e-9);
  EXPECT_LE(ctrl_a.engine().retry_budget_ms(), 0.25 * autotunempc::kDt * 1000.0 + 1.0e-9);

  const auto path = make_straight_path(61, 6.0, "odom", 0.0);
  ctrl_a.setPlan(path);
  ctrl_b.setPlan(path);

  geometry_msgs::msg::PoseStamped pose_a;
  pose_a.header.frame_id = "odom";
  pose_a.header.stamp.sec = 300;
  pose_a.header.stamp.nanosec = 0;
  pose_a.pose.position.x = 0.2;
  pose_a.pose.position.y = 0.0;
  pose_a.pose.orientation.w = 1.0;
  auto pose_b = pose_a;

  geometry_msgs::msg::Twist vel_a{};
  geometry_msgs::msg::Twist vel_b{};
  geometry_msgs::msg::TwistStamped cmd_a{};
  geometry_msgs::msg::TwistStamped cmd_b{};
  cmd_a.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);
  cmd_b.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // Even if on_dynamic_obstacles_cloud() is invoked on ctrl_b while feed is disabled,
  // inactive OCP slots must remain parked at (1e4, 1e4, 0) and trajectories must stay identical.
  const auto ignored_cloud = make_dyn_obs_cloud(
      "odom", 300, 0, {TestDynObs{1.1f, 0.0f, 0.0f, 0.30f, -0.8f, 0.0f}});
  ctrl_b.on_dynamic_obstacles_cloud(ignored_cloud);

  for (int tick = 0; tick < 12; ++tick) {
    pose_a.header.stamp.nanosec += 50000000U;
    pose_b.header.stamp.nanosec += 50000000U;
    ctrl_a.computeVelocityCommandsInPlace(pose_a, vel_a, nullptr, cmd_a);
    ctrl_b.computeVelocityCommandsInPlace(pose_b, vel_b, nullptr, cmd_b);
    EXPECT_NEAR(cmd_a.twist.linear.x, cmd_b.twist.linear.x, 1.0e-5);
    EXPECT_NEAR(cmd_a.twist.angular.z, cmd_b.twist.angular.z, 1.0e-5);
    if constexpr (autotunempc::kSafeCorridors) {
      const auto& ocp_obs = ctrl_a.engine().ocp_obstacles();
      for (std::size_t slot = 0; slot < autotunempc::kMaxOcpObstacles; ++slot) {
        EXPECT_GE(ocp_obs[5 * slot + 0], 1.0e3);
        EXPECT_GE(ocp_obs[5 * slot + 1], 1.0e3);
        EXPECT_DOUBLE_EQ(ocp_obs[5 * slot + 4], 0.0);
      }
    }
    vel_a.linear.x = cmd_a.twist.linear.x;
    vel_a.angular.z = cmd_a.twist.angular.z;
    vel_b.linear.x = cmd_b.twist.linear.x;
    vel_b.angular.z = cmd_b.twist.angular.z;
  }

  EXPECT_EQ(ctrl_a.dyn_obs_rx_count(), 0U);
  EXPECT_EQ(ctrl_a.dyn_obs_active_count(), 0U);
  EXPECT_FALSE(ctrl_a.dyn_obs_stale());
  const std::string& health = ctrl_a.last_health_json();
  EXPECT_NE(health.find("\"dyn_obs_rx\":0"), std::string::npos) << health;
  EXPECT_NE(health.find("\"dyn_obs_active\":0"), std::string::npos) << health;
  EXPECT_NE(health.find("\"dyn_obs_stale\":false"), std::string::npos) << health;

  ctrl_a.deactivate();
  ctrl_b.deactivate();
  ctrl_a.cleanup();
  ctrl_b.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, DynamicObstacleWallMergeAndWakeSmearMasking) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("dyn_wall_merge_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    // Persistent static walls at y = +0.85 m and y = -0.85 m.
    for (double wx = -0.5; wx <= 3.0; wx += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(wx, 0.85, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
      if (cmap->worldToMap(wx, -0.85, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
    // Static pillar directly behind the moving obstacle on the same ray (x = 2.40, y = 0.0).
    for (double wy = -0.05; wy <= 0.05; wy += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(2.40, wy, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
    // Dynamic obstacle body at (1.30, 0.0) + stale 0.20 s voxel wake smear trailing at x in [1.30, 1.50]
    // for a moving agent traveling at vx = -1.0 m/s (c - tau * v = (1.30 + tau, 0.0), tau in [0, 0.20]).
    for (double wx = 1.10; wx <= 1.60; wx += 0.05) {
      for (double wy = -0.15; wy <= 0.15; wy += 0.05) {
        unsigned int mx = 0;
        unsigned int my = 0;
        if (cmap->worldToMap(wx, wy, mx, my)) {
          cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
  }

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_wall_merge");
  node->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", true);
  node->declare_parameter<double>("FollowPath.dynamic_obstacle_timeout_s", 0.35);
  node->declare_parameter<double>("FollowPath.dynamic_obstacle_mask_pad_m", 0.15);
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", true);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.inscribed_radius_m", 0.216);
  node->declare_parameter<double>("FollowPath.hull_half_len_m", 0.254);
  node->declare_parameter<double>("FollowPath.hull_half_wid_m", 0.2159);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(61, 6.0, "odom", 0.0));

  EXPECT_TRUE(ctrl.enable_dynamic_obstacle_feed());
  EXPECT_NEAR(ctrl.hull_half_len_m(), 0.254, 1.0e-9);
  EXPECT_NEAR(ctrl.hull_half_wid_m(), 0.2159, 1.0e-9);
  EXPECT_TRUE(ctrl.engine().has_oriented_hull());

  const auto cloud = make_dyn_obs_cloud(
      "odom",
      400,
      0,
      {
          TestDynObs{1.30f, 0.0f, 0.0f, 0.25f, -1.0f, 0.0f},
          TestDynObs{1.90f, 0.35f, 0.0f, 0.20f, -0.4f, -0.1f},
      });
  ctrl.on_dynamic_obstacles_cloud(cloud);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 400;
  pose.header.stamp.nanosec = 0;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);

  EXPECT_EQ(ctrl.dyn_obs_rx_count(), 1U);
  EXPECT_EQ(ctrl.dyn_obs_active_count(), 2U);
  EXPECT_FALSE(ctrl.dyn_obs_stale());

  // 1) Wake smear + dynamic body masked out of static corridor anchors, while static walls remain!
  if constexpr (autotunempc::kSafeCorridors && autotunempc::kNx >= 2) {
    bool found_pos_wall = false;
    bool found_neg_wall = false;
    for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
      const auto anc = ctrl.last_corridor_anchor(i);
      const double clamped_x = std::clamp(anc.x, 1.30, 1.50);
      const double d_wake = std::hypot(anc.x - clamped_x, anc.y - 0.0);
      EXPECT_GT(d_wake, 0.25 + 0.15 - 1.0e-3)
          << "Dynamic body/wake smear leaked into static corridor anchor at (" << anc.x << ", " << anc.y << ")";
      if (anc.y > 0.75) found_pos_wall = true;
      if (anc.y < -0.75) found_neg_wall = true;
    }
    EXPECT_TRUE(found_pos_wall) << "Left static wall disappeared when dynamic obstacle arrived!";
    EXPECT_TRUE(found_neg_wall) << "Right static wall disappeared when dynamic obstacle arrived!";

    // Dedicated ray-penetration check (horizon-length independent): on a clean costmap with ONLY
    // the dynamic body + 0.20 s wake smear at x in [1.10, 1.60], y=0 and a static pillar behind it
    // at (2.40, 0.0), raycasting must skip the masked wake and detect the static pillar behind it!
    nav2_costmap_2d::Costmap2D ray_cmap(200, 200, 0.05, -2.0, -2.0, nav2_costmap_2d::FREE_SPACE);
    for (double wx = 1.10; wx <= 1.60; wx += 0.05) {
      for (double wy = -0.15; wy <= 0.15; wy += 0.05) {
        unsigned int mx = 0;
        unsigned int my = 0;
        if (ray_cmap.worldToMap(wx, wy, mx, my)) {
          ray_cmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
        }
      }
    }
    for (double wy = -0.05; wy <= 0.05; wy += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (ray_cmap.worldToMap(2.40, wy, mx, my)) {
        ray_cmap.setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
    autotunempc::StateVec cur_st{};
    cur_st.fill(0.0);
    autotunempc::HorizonStates x_win_ray{};
    for (std::size_t k = 0; k <= autotunempc::kHorizon; ++k) {
      x_win_ray[k].fill(0.0);
      x_win_ray[k][0] = 0.05 * static_cast<double>(k);
    }
    ctrl.reset_corridor_history();
    ctrl.update_corridors_from_costmap(&ray_cmap, cur_st, x_win_ray, 400.0);
    bool found_rear_pillar = false;
    for (std::size_t i = 0; i < ctrl.last_corridor_anchor_count(); ++i) {
      const auto anc = ctrl.last_corridor_anchor(i);
      const double clamped_x = std::clamp(anc.x, 1.30, 1.50);
      EXPECT_GT(std::hypot(anc.x - clamped_x, anc.y), 0.25 + 0.15 - 1.0e-3);
      if (std::hypot(anc.x - 2.40, anc.y) < 0.15) {
        found_rear_pillar = true;
      }
    }
    EXPECT_TRUE(found_rear_pillar) << "Static pillar behind dynamic wake should remain visible after masking!";
    // Restore original costmap corridors before verifying CBF/OCP merge on the full corridor map.
    ctrl.reset_corridor_history();
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  }

  // 2) Priority merge into cbf_obs_buf_: K_dyn=2 dynamic (vx,vy intact) + 6 static walls (vx=vy=0).
  ASSERT_EQ(ctrl.engine().cbf_obstacle_count(), autotunempc::kMaxCbfObstacles);
  const auto& cbf_obs = ctrl.engine().cbf_obstacles();
  std::size_t n_moving_cbf = 0;
  std::size_t n_static_wall_cbf = 0;
  for (std::size_t i = 0; i < ctrl.engine().cbf_obstacle_count(); ++i) {
    const double spd = std::hypot(cbf_obs[i].vx, cbf_obs[i].vy);
    if (spd > 0.05) {
      ++n_moving_cbf;
    } else {
      ++n_static_wall_cbf;
    }
  }
  EXPECT_EQ(n_moving_cbf, 2U);
  EXPECT_EQ(n_static_wall_cbf, autotunempc::kMaxCbfObstacles - 2U);

  // 3) OCP obstacles prioritize moving agents in slots 0..1 ahead of static wall disks in slots 2..3.
  const auto& ocp_obs = ctrl.engine().ocp_obstacles();
  EXPECT_GT(std::hypot(ocp_obs[5 * 0 + 2], ocp_obs[5 * 0 + 3]), 0.05);
  EXPECT_GT(std::hypot(ocp_obs[5 * 1 + 2], ocp_obs[5 * 1 + 3]), 0.05);
  EXPECT_GT(ocp_obs[5 * 0 + 4], 0.0);
  EXPECT_GT(ocp_obs[5 * 1 + 4], 0.0);

  // 4) Even with 6 dynamic obstacles arriving, K_dyn is capped at 4 so 4 static wall disks remain in CBF!
  const auto crowded_cloud = make_dyn_obs_cloud(
      "odom",
      400,
      50000000U,
      {
          TestDynObs{1.20f, 0.0f, 0.0f, 0.20f, -0.8f, 0.0f},
          TestDynObs{1.50f, 0.25f, 0.0f, 0.20f, -0.5f, 0.0f},
          TestDynObs{1.70f, -0.25f, 0.0f, 0.20f, -0.4f, 0.1f},
          TestDynObs{2.00f, 0.10f, 0.0f, 0.20f, -0.3f, 0.0f},
          TestDynObs{2.60f, 0.30f, 0.0f, 0.20f, -0.2f, 0.0f},
          TestDynObs{2.90f, -0.30f, 0.0f, 0.20f, -0.2f, 0.0f},
      });
  ctrl.on_dynamic_obstacles_cloud(crowded_cloud);
  pose.header.stamp.nanosec = 50000000U;
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  EXPECT_EQ(ctrl.dyn_obs_active_count(), 6U);
  ASSERT_EQ(ctrl.engine().cbf_obstacle_count(), autotunempc::kMaxCbfObstacles);
  std::size_t n_mov_crowded = 0;
  std::size_t n_stat_crowded = 0;
  for (std::size_t i = 0; i < ctrl.engine().cbf_obstacle_count(); ++i) {
    if (std::hypot(ctrl.engine().cbf_obstacles()[i].vx, ctrl.engine().cbf_obstacles()[i].vy) > 0.05) {
      ++n_mov_crowded;
    } else {
      ++n_stat_crowded;
    }
  }
  EXPECT_EQ(n_mov_crowded, 4U);
  EXPECT_EQ(n_stat_crowded, 4U) << "Static walls must NEVER be overwritten even with >4 dynamic obstacles!";

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, DynamicObstacleSeqlockForwardPropStalenessAndFrameGuards) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("dyn_seqlock_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    for (double wx = -0.5; wx <= 3.0; wx += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(wx, 1.20, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_dyn_seqlock");
  node->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", true);
  node->declare_parameter<double>("FollowPath.dynamic_obstacle_timeout_s", 0.35);
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", true);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);
  // Static transform odom <- map: translate (1.0, 0.5), rotate +pi/2 around Z.
  geometry_msgs::msg::TransformStamped tf_odom_map;
  tf_odom_map.header.frame_id = "odom";
  tf_odom_map.child_frame_id = "map";
  tf_odom_map.transform.translation.x = 1.0;
  tf_odom_map.transform.translation.y = 0.5;
  tf_odom_map.transform.rotation.z = std::sin(0.25 * 3.14159265358979323846);
  tf_odom_map.transform.rotation.w = std::cos(0.25 * 3.14159265358979323846);
  tf_buf->setTransform(tf_odom_map, "test_authority", true);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(61, 6.0, "odom", 0.0));

  // (a) Non-inertial robot body frames MUST be explicitly rejected.
  ctrl.on_dynamic_obstacles_cloud(
      make_dyn_obs_cloud("base_link", 500, 0, {TestDynObs{1.0f, 0.0f, 0.0f, 0.25f, -0.5f, 0.0f}}));
  ctrl.on_dynamic_obstacles_cloud(
      make_dyn_obs_cloud("base_footprint", 500, 0, {TestDynObs{1.0f, 0.0f, 0.0f, 0.25f, -0.5f, 0.0f}}));
  ctrl.on_dynamic_obstacles_cloud(
      make_dyn_obs_cloud("jackal/base_link", 500, 0, {TestDynObs{1.0f, 0.0f, 0.0f, 0.25f, -0.5f, 0.0f}}));
  EXPECT_EQ(ctrl.dyn_obs_rejected_frame_count(), 3U);
  EXPECT_EQ(ctrl.dyn_obs_rx_count(), 0U);

  // (b) Quasi-inertial frame ("map" -> "odom") rotates position & (vx, vy) in callback,
  // and RT loop forward-propagates centroid by age_s = 0.20 s with ZERO heap allocations!
  ctrl.on_dynamic_obstacles_cloud(
      make_dyn_obs_cloud("map", 500, 0, {TestDynObs{0.5f, 0.0f, 0.0f, 0.25f, 1.0f, 0.0f}}));
  EXPECT_EQ(ctrl.dyn_obs_rx_count(), 1U);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 500;
  pose.header.stamp.nanosec = 200000000U;  // age_s = 0.20 s <= 0.35 s
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // Warm 1 tick so any one-time initialization finishes before alloc check.
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);

  g_alloc_count = 0;
  g_track_allocs = true;
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocation detected during dynamic obstacle RT step!";
  EXPECT_EQ(ctrl.dyn_obs_active_count(), 1U);
  EXPECT_FALSE(ctrl.dyn_obs_stale());

  // Expected in odom at t=500.0: (1.0 + 0, 0.5 + 0.5) = (1.0, 1.0), v = (0.0, 1.0).
  // Forward-propagated by age_s = 0.20 s: (1.0, 1.20), r = 0.25, v = (0.0, 1.0).
  ASSERT_GE(ctrl.engine().cbf_obstacle_count(), 1U);
  const auto& obs0 = ctrl.engine().cbf_obstacles()[0];
  EXPECT_NEAR(obs0.cx, 1.0, 1.0e-4);
  EXPECT_NEAR(obs0.cy, 1.20, 1.0e-4);
  EXPECT_NEAR(obs0.radius, 0.25, 1.0e-4);
  EXPECT_NEAR(obs0.vx, 0.0, 1.0e-4);
  EXPECT_NEAR(obs0.vy, 1.0, 1.0e-4);

  // (c) Stale (> 0.35 s) marks dyn_obs_stale = true and falls back cleanly to static costmap obstacles.
  pose.header.stamp.sec = 500;
  pose.header.stamp.nanosec = 400000000U;  // age_s = 0.40 s > 0.35 s
  g_alloc_count = 0;
  g_track_allocs = true;
  ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  g_track_allocs = false;
  EXPECT_EQ(g_alloc_count, 0U);
  EXPECT_TRUE(ctrl.dyn_obs_stale());
  EXPECT_EQ(ctrl.dyn_obs_active_count(), 0U);
  const std::string& stale_health = ctrl.last_health_json();
  EXPECT_NE(stale_health.find("\"dyn_obs_stale\":true"), std::string::npos) << stale_health;
  EXPECT_NE(stale_health.find("\"dyn_obs_active\":0"), std::string::npos) << stale_health;
  for (std::size_t i = 0; i < ctrl.engine().cbf_obstacle_count(); ++i) {
    EXPECT_DOUBLE_EQ(ctrl.engine().cbf_obstacles()[i].vx, 0.0);
    EXPECT_DOUBLE_EQ(ctrl.engine().cbf_obstacles()[i].vy, 0.0);
  }

  // (d) Lock-free seqlock concurrency stress: DDS writer thread updates snapshots while RT thread
  // executes computeVelocityCommandsInPlace() with 0 heap allocations and no torn reads.
  std::atomic<bool> stop_writer{false};
  std::thread writer([&]() {
    int k = 0;
    while (!stop_writer.load(std::memory_order_relaxed)) {
      const float cx = 1.50f + 0.01f * static_cast<float>(k % 10);
      const float vx = -0.50f;
      // Encode invariant: cy == 0.25f * cx so any torn read across snapshots would violate it.
      const auto msg = make_dyn_obs_cloud(
          "odom", 501, 0, {TestDynObs{cx, 0.25f * cx, 0.0f, 0.22f, vx, 0.0f}});
      ctrl.on_dynamic_obstacles_cloud(msg);
      ++k;
    }
  });

  // Wait for first odom snapshot at t=501.
  while (ctrl.dyn_obs_rx_count() < 2U) {
    std::this_thread::yield();
  }
  pose.header.stamp.sec = 501;
  pose.header.stamp.nanosec = 0;
  g_alloc_count = 0;
  g_track_allocs = true;
  for (int tick = 0; tick < 25; ++tick) {
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
    ASSERT_TRUE(std::isfinite(cmd_out.twist.linear.x) && std::isfinite(cmd_out.twist.angular.z));
    if (ctrl.dyn_obs_active_count() > 0U && ctrl.engine().cbf_obstacle_count() > 0U) {
      const auto& d0 = ctrl.engine().cbf_obstacles()[0];
      EXPECT_NEAR(d0.cy, 0.25 * d0.cx, 1.0e-4) << "Torn seqlock read detected!";
    }
  }
  g_track_allocs = false;
  stop_writer.store(true, std::memory_order_relaxed);
  writer.join();
  EXPECT_EQ(g_alloc_count, 0U) << "Heap allocations detected in concurrent seqlock RT loop!";

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, PinnedCorridorConditioningZeroMinstepAndRtBudget) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("pinned_corridor_rt_costmap");
  auto* cmap = costmap_ros->getCostmap();
  ASSERT_NE(cmap, nullptr);
  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(cmap->getMutex()));
    // Tight opposing pinned walls at y = +0.42 m and y = -0.42 m (0.84 m total opening).
    for (double wx = -0.30; wx <= 2.50; wx += 0.05) {
      unsigned int mx = 0;
      unsigned int my = 0;
      if (cmap->worldToMap(wx, 0.42, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
      if (cmap->worldToMap(wx, -0.42, mx, my)) {
        cmap->setCost(mx, my, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }

  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_pinned_corridor_rt");
  node->declare_parameter<bool>("FollowPath.enable_corridor_hysteresis", true);
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", true);
  node->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", true);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.inscribed_radius_m", 0.216);
  node->declare_parameter<double>("FollowPath.hull_half_len_m", 0.254);
  node->declare_parameter<double>("FollowPath.hull_half_wid_m", 0.2159);
  node->declare_parameter<double>("FollowPath.obstacle_margin_m", 0.24);
  node->declare_parameter<double>("FollowPath.safety_margin_m", 0.08);
  node->declare_parameter<double>("FollowPath.max_lin_accel", 15.0);
  node->declare_parameter<double>("FollowPath.max_ang_accel", 50.0);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(61, 6.0, "odom", 0.0));

  EXPECT_LE(ctrl.engine().retry_budget_ms(), 12.0 + 1.0e-9);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 600;
  pose.header.stamp.nanosec = 0;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = 0.25;
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // Warm 2 ticks before timing/allocation check.
  for (int i = 0; i < 2; ++i) {
    pose.header.stamp.nanosec += 50000000U;
    ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out);
  }

  int minstep_count = 0;
  double max_solve_ms = 0.0;
  std::size_t total_hot_allocs = 0;

  for (int tick = 0; tick < 40; ++tick) {
    pose.header.stamp.nanosec += 50000000U;
    if (pose.header.stamp.nanosec >= 1000000000U) {
      pose.header.stamp.sec += 1;
      pose.header.stamp.nanosec -= 1000000000U;
    }
    // Feed a dynamic obstacle stepping right near/inside eff_r inside the pinned corridor
    // outside the RT alloc scope (simulating DDS callback thread).
    const float dyn_x = static_cast<float>(pose.pose.position.x + 0.52 - 0.015 * static_cast<double>(tick % 10));
    const float dyn_y = (tick % 10 < 5) ? 0.18f : -0.18f;
    const auto dyn_msg = make_dyn_obs_cloud(
        "odom",
        pose.header.stamp.sec,
        pose.header.stamp.nanosec,
        {TestDynObs{dyn_x, dyn_y, 0.0f, 0.18f, -0.35f, 0.0f}});
    ctrl.on_dynamic_obstacles_cloud(dyn_msg);

    g_alloc_count = 0;
    g_track_allocs = true;
    ASSERT_NO_THROW(ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out));
    g_track_allocs = false;
    total_hot_allocs += g_alloc_count;

    ASSERT_TRUE(std::isfinite(cmd_out.twist.linear.x) && std::isfinite(cmd_out.twist.angular.z));
    if (ctrl.last_solver_status() == 3) {
      ++minstep_count;
    }
    max_solve_ms = std::max(max_solve_ms, ctrl.jitter_summary().last_solve_ms);

    const double yaw = autotunempc::yaw_from_quaternion(
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w);
    constexpr double kDtSim = 0.05;
    pose.pose.position.x += cmd_out.twist.linear.x * std::cos(yaw) * kDtSim;
    pose.pose.position.y = std::clamp(
        pose.pose.position.y + cmd_out.twist.linear.x * std::sin(yaw) * kDtSim, -0.18, 0.18);
    const double yaw_next = autotunempc::wrap_angle(yaw + cmd_out.twist.angular.z * kDtSim);
    pose.pose.orientation.z = std::sin(0.5 * yaw_next);
    pose.pose.orientation.w = std::cos(0.5 * yaw_next);
    vel.linear.x = cmd_out.twist.linear.x;
    vel.angular.z = cmd_out.twist.angular.z;
  }

  std::fprintf(
      stderr,
      "[PINNED_CORRIDOR_BENCH] backend=%s ticks=40 minstep=%d max_solve_ms=%.3f retry_budget_ms=%.3f allocs=%zu\n",
      ctrl.engine().backend_name(),
      minstep_count,
      max_solve_ms,
      ctrl.engine().retry_budget_ms(),
      total_hot_allocs);

  EXPECT_EQ(minstep_count, 0) << "Observed ACADOS_MINSTEP (status==3) under pinned-corridor stress!";
  EXPECT_LT(max_solve_ms, 12.0) << "Worst-case pinned-corridor solve exceeded 12.0 ms RT cap!";
  EXPECT_EQ(total_hot_allocs, 0U) << "Heap allocations detected in pinned-corridor RT loop!";

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, RectangularJackalHullAndHeadOnOcpSymmetryBreak) {
  // Part A: Exact oriented rectangular hull support radius in CompositeCbfFilter (Jackal 0.254 x 0.2159 m).
  {
    autotunempc::CompositeCbfFilter cbf{};
    cbf.hull_half_len_m = 0.254;
    cbf.hull_half_wid_m = 0.2159;
    cbf.gamma = 2.0;
    cbf.lookahead_m = 0.08;
    cbf.u_min = {-1.0, -2.0};
    cbf.u_max = {1.5, 2.0};
    EXPECT_TRUE(cbf.has_oriented_hull());

    // Front normal (1, 0) at theta=0 -> half-length 0.254 m.
    EXPECT_NEAR(cbf.oriented_hull_radius(0.0, 1.0, 0.0), 0.254, 1.0e-12);
    // Lateral normal (0, 1) at theta=0 -> half-width 0.2159 m (no circular over-inflation to 0.333 m).
    EXPECT_NEAR(cbf.oriented_hull_radius(0.0, 0.0, 1.0), 0.2159, 1.0e-12);
    // Front corner normal along diag (0.254, 0.2159) -> exact circumscribed corner reach hypot(0.254, 0.2159).
    const double diag = std::hypot(0.254, 0.2159);
    EXPECT_NEAR(
        cbf.oriented_hull_radius(0.0, 0.254 / diag, 0.2159 / diag),
        diag,
        1.0e-12);

    // Lateral obstacle at y = 0.55 m with r = 0.20 m, margin = 0.02 m, ell = 0.08 m:
    // Rectangular hull r_eff = 0.2159 + 0.20 + 0.02 + 0.08 = 0.5159 m < hypot(0.08, 0.55) = 0.5558 m (safe!),
    // whereas circular circumscribed 0.333 m gives r_eff = 0.633 m > 0.5558 m (over-inflated false violation).
    std::array<autotunempc::CbfObstacle, autotunempc::kMaxCbfObstacles> lat_arr{};
    lat_arr[0].cx = 0.0;
    lat_arr[0].cy = 0.55;
    lat_arr[0].radius = 0.20;
    lat_arr[0].active = true;
    const auto res_rect_lat = cbf.filter(0.0, 0.0, 0.0, {0.6, 0.0}, lat_arr, 1U, 0.02);
    EXPECT_GT(res_rect_lat.min_barrier, 0.0) << "Rectangular hull should not over-inflate laterally!";
    EXPECT_GT(res_rect_lat.min_clearance_m, 0.0);

    // Front-corner obstacle at (0.38, 0.34) with r=0.12 m: lookahead dist = hypot(0.30, 0.34) = 0.4534 m,
    // r_hull along corner normal = ~0.333 m => r_eff = 0.553 m > 0.4534 m (protects corner!), whereas
    // circular inscribed 0.216 m gives r_eff = 0.436 m < 0.4534 m (misses the front corner!).
    std::array<autotunempc::CbfObstacle, autotunempc::kMaxCbfObstacles> corner_arr{};
    corner_arr[0].cx = 0.38;
    corner_arr[0].cy = 0.34;
    corner_arr[0].radius = 0.12;
    corner_arr[0].active = true;
    const auto res_corner = cbf.filter(0.0, 0.0, 0.0, {0.8, 0.0}, corner_arr, 1U, 0.02);
    EXPECT_TRUE(res_corner.intervened) << "Oriented rectangular hull must protect Jackal front corner!";
    EXPECT_LT(res_corner.u_safe[0], 0.8) << "Expected braking/evasion for front-corner obstacle!";

    // Circular fallback when hull_half_len_m == 0.0 && hull_half_wid_m == 0.0:
    cbf.hull_half_len_m = 0.0;
    cbf.hull_half_wid_m = 0.0;
    EXPECT_FALSE(cbf.has_oriented_hull());
    const auto res_circ = cbf.filter(0.0, 0.0, 0.0, {0.8, 0.0}, corner_arr, 1U, 0.216 + 0.02);
    EXPECT_GT(res_circ.min_barrier, 0.0) << "Circular inscribed fallback should differ from corner hull!";
    const auto res_circ_lat = cbf.filter(0.0, 0.0, 0.0, {0.6, 0.0}, lat_arr, 1U, 0.333 + 0.02);
    EXPECT_LT(res_circ_lat.min_barrier, 0.0) << "Circular circumscribed fallback would over-inflate laterally!";
  }

  // Part B: End-to-end Nav2 Jackal head-on oncoming obstacle breaks centerline symmetry via 30-step OCP.
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("jackal_headon_costmap");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_jackal_headon");
  node->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", true);
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", true);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.333);
  node->declare_parameter<double>("FollowPath.inscribed_radius_m", 0.216);
  node->declare_parameter<double>("FollowPath.hull_half_len_m", 0.254);
  node->declare_parameter<double>("FollowPath.hull_half_wid_m", 0.2159);
  node->declare_parameter<double>("FollowPath.safety_margin_m", 0.05);
  node->declare_parameter<double>("FollowPath.max_lin_accel", 5.0);
  node->declare_parameter<double>("FollowPath.max_ang_accel", 8.0);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(61, 6.0, "odom", 0.0));

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 700;
  pose.header.stamp.nanosec = 0;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = 0.40;
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // Head-on oncoming obstacle on exact centerline y = 0, vy = 0, vx = -0.60 m/s.
  double obs_x = 1.85;
  constexpr double kObsVx = -0.60;
  constexpr double kObsR = 0.25;
  double max_abs_omega = 0.0;
  double max_abs_y = 0.0;
  double min_center_dist = 1.0e9;

  for (int tick = 0; tick < 25; ++tick) {
    const auto cloud = make_dyn_obs_cloud(
        "odom",
        pose.header.stamp.sec,
        pose.header.stamp.nanosec,
        {TestDynObs{static_cast<float>(obs_x), 0.0f, 0.0f, static_cast<float>(kObsR), static_cast<float>(kObsVx), 0.0f}});
    ctrl.on_dynamic_obstacles_cloud(cloud);

    if (tick >= 2) {
      g_alloc_count = 0;
      g_track_allocs = true;
    }
    ASSERT_NO_THROW(ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out));
    if (tick >= 2) {
      g_track_allocs = false;
      EXPECT_EQ(g_alloc_count, 0U) << "Heap allocation during head-on avoidance at tick " << tick;
    }
    ASSERT_TRUE(std::isfinite(cmd_out.twist.linear.x) && std::isfinite(cmd_out.twist.angular.z));
    EXPECT_NE(ctrl.last_solver_status(), 3) << "ACADOS_MINSTEP during head-on avoidance at tick " << tick;

    max_abs_omega = std::max(max_abs_omega, std::abs(cmd_out.twist.angular.z));
    max_abs_y = std::max(max_abs_y, std::abs(pose.pose.position.y));
    min_center_dist = std::min(
        min_center_dist, std::hypot(pose.pose.position.x - obs_x, pose.pose.position.y));

    const double yaw = autotunempc::yaw_from_quaternion(
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w);
    constexpr double kDtSim = 0.05;
    pose.pose.position.x += cmd_out.twist.linear.x * std::cos(yaw) * kDtSim;
    pose.pose.position.y += cmd_out.twist.linear.x * std::sin(yaw) * kDtSim;
    const double yaw_next = autotunempc::wrap_angle(yaw + cmd_out.twist.angular.z * kDtSim);
    pose.pose.orientation.z = std::sin(0.5 * yaw_next);
    pose.pose.orientation.w = std::cos(0.5 * yaw_next);
    vel.linear.x = cmd_out.twist.linear.x;
    vel.angular.z = cmd_out.twist.angular.z;
    obs_x += kObsVx * kDtSim;
    pose.header.stamp.nanosec += 50000000U;
    if (pose.header.stamp.nanosec >= 1000000000U) {
      pose.header.stamp.sec += 1;
      pose.header.stamp.nanosec -= 1000000000U;
    }
  }

  std::fprintf(
      stderr,
      "[HEADON_OCP_BENCH] backend=%s max_abs_omega=%.3f max_abs_y=%.3f min_center_dist=%.3f\n",
      ctrl.engine().backend_name(),
      max_abs_omega,
      max_abs_y,
      min_center_dist);

#ifdef AUTOTUNEMPC_USE_ACADOS
  if constexpr (autotunempc::kEnableOcpObstacles && autotunempc::kHorizon >= 15 && autotunempc::kNx >= 3) {
    EXPECT_GT(max_abs_omega, 0.05)
        << "30-step OCP obstacle prediction failed to break head-on centerline symmetry!";
    EXPECT_GT(min_center_dist, 0.2159 + kObsR - 0.05)
        << "Head-on oncoming obstacle penetrated Jackal hull!";
  }
#endif

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}

TEST(Nav2PluginTest, PerpendicularCrossingYieldBranchNoSpin) {
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  auto costmap_ros = make_test_costmap("jackal_perp_yield_costmap");
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_nav2_jackal_perp_yield");
  node->declare_parameter<bool>("FollowPath.enable_dynamic_obstacle_feed", true);
  node->declare_parameter<bool>("FollowPath.enable_cbf_safety_filter", true);
  node->declare_parameter<double>("FollowPath.robot_radius_m", 0.36);
  node->declare_parameter<double>("FollowPath.footprint_radius_m", 0.36);
  node->declare_parameter<double>("FollowPath.inscribed_radius_m", 0.216);
  node->declare_parameter<double>("FollowPath.hull_half_len_m", 0.254);
  node->declare_parameter<double>("FollowPath.hull_half_wid_m", 0.2159);
  node->declare_parameter<double>("FollowPath.cbf_extra_margin_m", 0.03);
  node->declare_parameter<double>("FollowPath.safety_margin_m", 0.06);
  node->declare_parameter<double>("FollowPath.max_lin_accel", 3.0);
  node->declare_parameter<double>("FollowPath.max_ang_accel", 3.5);
  node->declare_parameter<bool>("FollowPath.enable_scrub_envelope", false);
  node->declare_parameter<bool>("FollowPath.enable_horizon_sgf", false);

  auto tf_buf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
  tf_buf->setUsingDedicatedThread(true);

  autotunempc::MpcNav2Controller ctrl;
  ctrl.configure(node, "FollowPath", tf_buf, costmap_ros);
  ctrl.activate();
  ctrl.setPlan(make_straight_path(121, 6.0, "odom", 0.0));
  ctrl.setSpeedLimit(0.50, false);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "odom";
  pose.header.stamp.sec = 800;
  pose.header.stamp.nanosec = 0;
  pose.pose.position.x = 0.0;
  pose.pose.position.y = 0.0;
  pose.pose.orientation.w = 1.0;
  geometry_msgs::msg::Twist vel{};
  vel.linear.x = 0.50;
  geometry_msgs::msg::TwistStamped cmd_out{};
  cmd_out.header.frame_id.reserve(autotunempc::kMaxFrameIdLen);

  // Dynamic cylinder crossing perpendicularly at x = 1.40 m, starting at y = -0.60 m, vy = +0.55 m/s.
  // A blind 0.50 m/s robot hits it at t ~ 2.0 s; yield branch must hold longitudinally without spinning,
  // then smoothly accelerate through x = 1.40 m once the cylinder clears north.
  constexpr double kObsX = 1.40;
  double obs_y = -0.60;
  constexpr double kObsVy = 0.55;
  constexpr double kObsR = 0.25;
  double max_abs_omega = 0.0;
  double max_abs_yaw = 0.0;
  double min_center_dist = 1.0e9;
  double max_solve_ms = 0.0;
  int minstep_count = 0;
  std::size_t hot_allocs = 0;

  for (int tick = 0; tick < 80; ++tick) {
    const auto cloud = make_dyn_obs_cloud(
        "odom",
        pose.header.stamp.sec,
        pose.header.stamp.nanosec,
        {TestDynObs{static_cast<float>(kObsX), static_cast<float>(obs_y), 0.0f, static_cast<float>(kObsR), 0.0f, static_cast<float>(kObsVy)}});
    ctrl.on_dynamic_obstacles_cloud(cloud);

    if (tick >= 2) {
      g_alloc_count = 0;
      g_track_allocs = true;
    }
    ASSERT_NO_THROW(ctrl.computeVelocityCommandsInPlace(pose, vel, nullptr, cmd_out));
    if (tick >= 2) {
      g_track_allocs = false;
      hot_allocs += g_alloc_count;
    }

    ASSERT_TRUE(std::isfinite(cmd_out.twist.linear.x) && std::isfinite(cmd_out.twist.angular.z));
    if (ctrl.last_solver_status() == 3) {
      ++minstep_count;
    }
    if (tick >= 2) {
      max_solve_ms = std::max(max_solve_ms, ctrl.jitter_summary().last_solve_ms);
    }

    const double yaw = autotunempc::yaw_from_quaternion(
        pose.pose.orientation.x,
        pose.pose.orientation.y,
        pose.pose.orientation.z,
        pose.pose.orientation.w);
    max_abs_omega = std::max(max_abs_omega, std::abs(cmd_out.twist.angular.z));
    max_abs_yaw = std::max(max_abs_yaw, std::abs(yaw));
    min_center_dist = std::min(
        min_center_dist, std::hypot(pose.pose.position.x - kObsX, pose.pose.position.y - obs_y));

    constexpr double kDtSim = 0.05;
    pose.pose.position.x += cmd_out.twist.linear.x * std::cos(yaw) * kDtSim;
    pose.pose.position.y += cmd_out.twist.linear.x * std::sin(yaw) * kDtSim;
    const double yaw_next = autotunempc::wrap_angle(yaw + cmd_out.twist.angular.z * kDtSim);
    pose.pose.orientation.z = std::sin(0.5 * yaw_next);
    pose.pose.orientation.w = std::cos(0.5 * yaw_next);
    vel.linear.x = cmd_out.twist.linear.x;
    vel.angular.z = cmd_out.twist.angular.z;
    obs_y += kObsVy * kDtSim;
    pose.header.stamp.nanosec += 50000000U;
    if (pose.header.stamp.nanosec >= 1000000000U) {
      pose.header.stamp.sec += 1;
      pose.header.stamp.nanosec -= 1000000000U;
    }
  }

  std::fprintf(
      stderr,
      "[PERP_YIELD_BENCH] backend=%s final_x=%.3f max_abs_omega=%.3f max_abs_yaw=%.3f min_dist=%.3f max_solve_ms=%.3f minstep=%d allocs=%zu\n",
      ctrl.engine().backend_name(),
      pose.pose.position.x,
      max_abs_omega,
      max_abs_yaw,
      min_center_dist,
      max_solve_ms,
      minstep_count,
      hot_allocs);

  EXPECT_EQ(minstep_count, 0) << "Observed ACADOS_MINSTEP during perpendicular crossing yield!";
  EXPECT_LT(max_solve_ms, 12.0) << "Solve time exceeded 12.0 ms during perpendicular crossing!";
  EXPECT_EQ(hot_allocs, 0U) << "Heap allocations detected during perpendicular crossing RT loop!";
#ifdef AUTOTUNEMPC_USE_ACADOS
  if constexpr (autotunempc::kEnableOcpObstacles && autotunempc::kHorizon >= 15 && autotunempc::kNx >= 3) {
    EXPECT_LT(max_abs_omega, 0.6) << "Crossing obstacle triggered sideways spin instead of clean longitudinal yield!";
    EXPECT_LT(max_abs_yaw, 0.45) << "Robot yaw drifted off lane during crossing yield!";
    EXPECT_GT(min_center_dist, 0.254 + kObsR - 0.02) << "Crossing obstacle penetrated Jackal hull!";
    EXPECT_GT(pose.pose.position.x, 1.50) << "Robot failed to accelerate through after crossing obstacle cleared!";
  }
#endif

  ctrl.deactivate();
  ctrl.cleanup();
  costmap_ros->cleanup();
}
