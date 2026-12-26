// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
// Zero-Python C++20 ROS 2 LifecycleNode wrapper for autotunempc_core.
// Pre-allocates all ROS 2 message objects in on_configure() for zero-heap timer callbacks.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "autotunempc_core/controller_engine.hpp"
#include "autotunempc_core/field_guards.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace autotunempc {

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class MpcLifecycleNode : public rclcpp_lifecycle::LifecycleNode {
 public:
  explicit MpcLifecycleNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp_lifecycle::LifecycleNode("mpc_controller", options) {
    declare_parameter<double>("odom_timeout_s", kDefaultOdomTimeoutS);
    declare_parameter<int>("odom_recovery_samples", kDefaultOdomRecoverySamples);
    declare_parameter<int>("frozen_stamp_limit", kDefaultFrozenStampLimit);
    declare_parameter<int>("max_fallback_steps", kDefaultMaxFallbackSteps);
    declare_parameter<double>("solve_overrun_s", 0.0);
    declare_parameter<double>("control_rate_hz", 0.0);
    declare_parameter<int>("actuator_delay_steps", kDefaultActuatorDelaySteps);
    declare_parameter<bool>("enable_disturbance_observer", kDefaultObserverEnabled);
    declare_parameter<bool>("enable_body_velocity_eso", kDefaultBodyVelocityEso);
    declare_parameter<double>("observer_gain", kDefaultObserverGain);
    declare_parameter<double>("d_hat_lpf_cutoff_hz", kDefaultObserverLpfCutoffHz);
    declare_parameter<double>("d_hat_lpf_alpha", 0.0);
    declare_parameter<double>("d_hat_max", kDefaultHasDhatMax ? kDefaultDhatMax : 0.0);
    declare_parameter<std::vector<double>>(
        "observer_clip", std::vector<double>(kObserverClip.begin(), kObserverClip.end()));
    declare_parameter<double>("transport_delay_s", 0.0);
    declare_parameter<bool>("enable_stamp_latency_comp", false);
    declare_parameter<bool>("enable_cbf_safety_filter", kDefaultCbfSafetyFilter);
    declare_parameter<double>("robot_radius_m", kDefaultRobotRadiusM);
    declare_parameter<double>("cbf_gamma", 1.8);
    declare_parameter<double>("cbf_lookahead_m", kDefaultCbfLookaheadM);
    declare_parameter<std::vector<double>>(
        "cbf_weights", std::vector<double>(kDefaultCbfWeights.begin(), kDefaultCbfWeights.end()));
    declare_parameter<double>("cbf_extra_margin_m", kDefaultCbfExtraMarginM);
    declare_parameter<double>("cbf_slack_weight", 1.0e4);
    declare_parameter<double>("cbf_brake_priority_weight", 20.0);
    declare_parameter<bool>("enable_scrub_envelope", kDefaultScrubEnvelope);
    declare_parameter<double>("max_spot_turn_radps", kDefaultMaxSpotTurnRadps);
    declare_parameter<double>("scrub_speed_gain", kDefaultScrubSpeedGain);
    declare_parameter<bool>("enable_braking_margin", false);
    declare_parameter<double>("max_brake_decel_mps2", 2.5);
    declare_parameter<double>("braking_delay_s", 0.08);
    declare_parameter<bool>("enable_rollover_cap", false);
    declare_parameter<double>("max_lateral_accel_mps2", 3.0);
    declare_parameter<double>("deadband_noise_floor", 0.015);
    declare_parameter<bool>("enable_conformal_tube", false);
    declare_parameter<double>("aci_alpha", 0.10);
    declare_parameter<double>("aci_gamma", 0.05);
    declare_parameter<double>("aci_max_pad_m", kDefaultAciMaxPadM);
    declare_parameter<double>("aci_scale", 1.0);
    declare_parameter<double>("obstacle_q_soften", kDefaultObstacleQSoften);
    declare_parameter<double>("curvature_rd_boost", kDefaultCurvatureRdBoost);
    declare_parameter<bool>("enable_online_terrain_adaptation", false);
    declare_parameter<double>("terrain_omega_min", 0.15);
    declare_parameter<double>("terrain_bump_thresh_mps2", 2.5);
    declare_parameter<double>("terrain_forgetting_factor", 0.985);
    declare_parameter<bool>("enable_goal_latch", true);
    declare_parameter<double>("goal_pos_tol", kDefaultGoalPosTol);
    declare_parameter<double>("goal_yaw_tol", kDefaultGoalYawTol);
    declare_parameter<double>("goal_reengage_factor", kDefaultGoalReengageFactor);
    declare_parameter<bool>("ignore_goal_yaw", kDefaultIgnoreGoalYaw);
    declare_parameter<bool>("enable_stamped_cmd_vel", false);
    declare_parameter<bool>("enable_tilt_guard", false);
    declare_parameter<std::string>("tilt_imu_topic", "");
    declare_parameter<double>("tilt_imu_timeout_s", 0.5);
    declare_parameter<double>("max_tilt_rad", 0.45);
    declare_parameter<double>("tilt_sustain_s", 0.30);
    declare_parameter<int>("tilt_min_sustain_ticks", 6);
    declare_parameter<double>("tilt_accel_norm_tol_mps2", 2.5);
    declare_parameter<double>("tilt_lpf_tau_s", 0.05);
    declare_parameter<std::string>("ackermann_twist_mode", "yaw_rate");
    declare_parameter<std::string>("cmd_vel_frame_id", "base_link");
    declare_parameter<std::string>("odom_topic", "/odom");
    declare_parameter<std::string>("goal_topic", "/goal_pose");
    declare_parameter<std::string>("planned_path_topic", "/mpc/planned_path");
    declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    declare_parameter<std::string>("health_topic", "/mpc/health");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("global_frame", "map");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<double>("transform_tolerance", 0.2);
    declare_parameter<std::vector<double>>("u_min", std::vector<double>(kUMin.begin(), kUMin.end()));
    declare_parameter<std::vector<double>>("u_max", std::vector<double>(kUMax.begin(), kUMax.end()));
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State&) override {
    ControllerParams params{};
    params.odom_timeout_s = get_parameter("odom_timeout_s").as_double();
    params.odom_recovery_samples = static_cast<int>(get_parameter("odom_recovery_samples").as_int());
    params.frozen_stamp_limit = static_cast<int>(get_parameter("frozen_stamp_limit").as_int());
    params.max_fallback_steps = static_cast<int>(get_parameter("max_fallback_steps").as_int());
    params.solve_overrun_s = get_parameter("solve_overrun_s").as_double();
    params.control_rate_hz = get_parameter("control_rate_hz").as_double();
    params.actuator_delay_steps = static_cast<int>(get_parameter("actuator_delay_steps").as_int());
    params.enable_observer = get_parameter("enable_disturbance_observer").as_bool();
    params.enable_body_velocity_eso = get_parameter("enable_body_velocity_eso").as_bool();
    params.observer_gain = get_parameter("observer_gain").as_double();
    const double lpf_alpha_param = get_parameter("d_hat_lpf_alpha").as_double();
    const double lpf_cutoff_hz = get_parameter("d_hat_lpf_cutoff_hz").as_double();
    if (lpf_alpha_param > 0.0 && std::isfinite(lpf_alpha_param)) {
      params.observer_lpf_alpha = std::clamp(lpf_alpha_param, 1.0e-4, 1.0);
    } else if (lpf_cutoff_hz > 0.0 && std::isfinite(lpf_cutoff_hz)) {
      const double omega_dt = 2.0 * 3.14159265358979323846 * lpf_cutoff_hz * std::max(kDt, 1.0e-6);
      params.observer_lpf_alpha = std::clamp(1.0 - std::exp(-omega_dt), 1.0e-4, 1.0);
    } else {
      params.observer_lpf_alpha = 1.0;
    }
    const double d_hat_max_param = get_parameter("d_hat_max").as_double();
    if (std::isfinite(d_hat_max_param) && d_hat_max_param > 0.0) {
      params.has_d_hat_max = true;
      params.d_hat_max = d_hat_max_param;
    } else {
      params.has_d_hat_max = false;
      params.d_hat_max = 0.0;
    }
    const auto obs_clip_vec = get_parameter("observer_clip").as_double_array();
    if (obs_clip_vec.size() == kNx) {
      for (std::size_t i = 0; i < kNx; ++i) {
        if (std::isfinite(obs_clip_vec[i]) && obs_clip_vec[i] > 0.0) {
          params.observer_clip[i] = obs_clip_vec[i];
        }
      }
    }
    params.transport_delay_s = get_parameter("transport_delay_s").as_double();
    params.enable_stamp_latency_comp = get_parameter("enable_stamp_latency_comp").as_bool();
    params.enable_cbf_safety_filter = get_parameter("enable_cbf_safety_filter").as_bool();
    params.robot_radius_m = get_parameter("robot_radius_m").as_double();
    params.cbf_gamma = get_parameter("cbf_gamma").as_double();
    params.cbf_lookahead_m = get_parameter("cbf_lookahead_m").as_double();
    const auto cbf_w_vec = get_parameter("cbf_weights").as_double_array();
    if (cbf_w_vec.size() >= 2 && std::isfinite(cbf_w_vec[0]) && cbf_w_vec[0] > 0.0 &&
        std::isfinite(cbf_w_vec[1]) && cbf_w_vec[1] > 0.0) {
      params.cbf_weights = {cbf_w_vec[0], cbf_w_vec[1]};
    }
    params.cbf_extra_margin_m = get_parameter("cbf_extra_margin_m").as_double();
    params.cbf_slack_weight = get_parameter("cbf_slack_weight").as_double();
    params.cbf_brake_priority_weight = get_parameter("cbf_brake_priority_weight").as_double();
    params.enable_scrub_envelope = get_parameter("enable_scrub_envelope").as_bool();
    params.max_spot_turn_radps = get_parameter("max_spot_turn_radps").as_double();
    params.scrub_speed_gain = get_parameter("scrub_speed_gain").as_double();
    params.enable_braking_margin = get_parameter("enable_braking_margin").as_bool();
    params.max_brake_decel_mps2 = get_parameter("max_brake_decel_mps2").as_double();
    params.braking_delay_s = get_parameter("braking_delay_s").as_double();
    params.enable_rollover_cap = get_parameter("enable_rollover_cap").as_bool();
    params.max_lateral_accel_mps2 = get_parameter("max_lateral_accel_mps2").as_double();
    params.deadband_noise_floor = get_parameter("deadband_noise_floor").as_double();
    params.enable_conformal_tube = get_parameter("enable_conformal_tube").as_bool();
    params.aci_alpha = get_parameter("aci_alpha").as_double();
    params.aci_gamma = get_parameter("aci_gamma").as_double();
    params.aci_max_pad_m = get_parameter("aci_max_pad_m").as_double();
    params.aci_scale = get_parameter("aci_scale").as_double();
    params.obstacle_q_soften = std::clamp(get_parameter("obstacle_q_soften").as_double(), 0.1, 1.0);
    params.curvature_rd_boost = std::clamp(get_parameter("curvature_rd_boost").as_double(), 1.0, 5.0);
    params.enable_online_terrain_adaptation = get_parameter("enable_online_terrain_adaptation").as_bool();
    params.terrain_omega_min = get_parameter("terrain_omega_min").as_double();
    params.terrain_bump_thresh_mps2 = get_parameter("terrain_bump_thresh_mps2").as_double();
    params.terrain_forgetting_factor = get_parameter("terrain_forgetting_factor").as_double();
    params.enable_goal_latch = get_parameter("enable_goal_latch").as_bool();
    params.goal_pos_tol = get_parameter("goal_pos_tol").as_double();
    params.goal_yaw_tol = get_parameter("goal_yaw_tol").as_double();
    params.goal_reengage_factor = get_parameter("goal_reengage_factor").as_double();
    params.ignore_goal_yaw = get_parameter("ignore_goal_yaw").as_bool();

    const auto u_min_vec = get_parameter("u_min").as_double_array();
    const auto u_max_vec = get_parameter("u_max").as_double_array();
    if (u_min_vec.size() == kNu && u_max_vec.size() == kNu) {
      for (std::size_t i = 0; i < kNu; ++i) {
        params.u_min[i] = u_min_vec[i];
        params.u_max[i] = u_max_vec[i];
      }
    }

    stamped_cmd_vel_ = get_parameter("enable_stamped_cmd_vel").as_bool();
    const std::string twist_mode_str = get_parameter("ackermann_twist_mode").as_string();
    if (twist_mode_str == "steering_angle") {
      ackermann_twist_mode_ = AckermannTwistMode::kSteeringAngle;
    } else {
      ackermann_twist_mode_ = AckermannTwistMode::kYawRate;
    }
    params.ackermann_twist_mode = ackermann_twist_mode_;
    delta_act_est_ = 0.0;
    last_delta_cmd_ = 0.0;
    last_odom_lag_s_ = 0.0;
    has_odom_lag_s_ = false;
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    params.set_base_frame(base_frame_.c_str());
    const std::string cmd_frame = get_parameter("cmd_vel_frame_id").as_string();
    cmd_frame_id_ = cmd_frame.empty() ? base_frame_ : cmd_frame;
    tf_tolerance_s_ = std::max(0.0, get_parameter("transform_tolerance").as_double());
    period_s_ = (!std::isfinite(params.control_rate_hz) || params.control_rate_hz < 5.0)
                    ? kDt
                    : (1.0 / std::min(50.0, params.control_rate_hz));

    if (!engine_.configure(params)) {
      RCLCPP_ERROR(get_logger(), "Failed to configure autotunempc_core solver");
      return CallbackReturn::FAILURE;
    }

    enable_tilt_guard_ = get_parameter("enable_tilt_guard").as_bool();
    tilt_imu_topic_ = get_parameter("tilt_imu_topic").as_string();
    tilt_imu_timeout_s_ = get_parameter("tilt_imu_timeout_s").as_double();
    if (!std::isfinite(tilt_imu_timeout_s_) || tilt_imu_timeout_s_ <= 0.0) {
      tilt_imu_timeout_s_ = 0.5;
    }
    if (enable_tilt_guard_ && tilt_imu_topic_.empty()) {
      RCLCPP_ERROR(get_logger(), "enable_tilt_guard is true but tilt_imu_topic is empty; refusing configure");
      return CallbackReturn::FAILURE;
    }
    engine_.set_tilt_imu_guard(enable_tilt_guard_, tilt_imu_timeout_s_);
    engine_.set_tilt_guard_params(
        get_parameter("max_tilt_rad").as_double(),
        get_parameter("tilt_sustain_s").as_double(),
        static_cast<int>(std::max<int64_t>(1, get_parameter("tilt_min_sustain_ticks").as_int())),
        std::max(0.1, get_parameter("tilt_accel_norm_tol_mps2").as_double()),
        get_parameter("tilt_lpf_tau_s").as_double());
    tilt_imu_fault_code_.store(0, std::memory_order_relaxed);
    has_tilt_imu_sample_.store(false, std::memory_order_relaxed);
    tilt_stamp_s_.store(0.0, std::memory_order_relaxed);
    tilt_imu_cached_frame_.fill('\0');
    tilt_imu_rot_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    tilt_imu_rot_valid_ = false;
    tilt_seq_.store(0U, std::memory_order_relaxed);
    tilt_ax_.store(0.0, std::memory_order_relaxed);
    tilt_ay_.store(0.0, std::memory_order_relaxed);
    tilt_az_.store(9.81, std::memory_order_relaxed);
    tilt_gx_.store(0.0, std::memory_order_relaxed);
    tilt_gy_.store(0.0, std::memory_order_relaxed);
    tilt_prev_consume_s_ = 0.0;
    tilt_has_prev_consume_ = false;

    // Initialize TF2 listener once during configuration.
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Lifecycle publishers
    const std::string cmd_topic = get_parameter("cmd_vel_topic").as_string();
    const std::string health_topic = get_parameter("health_topic").as_string();
    if (stamped_cmd_vel_) {
      cmd_stamped_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(cmd_topic, 10);
    } else {
      cmd_twist_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);
    }
    horizon_pub_ = create_publisher<nav_msgs::msg::Path>("/mpc/horizon", 10);
    health_pub_ = create_publisher<std_msgs::msg::String>(health_topic, 10);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    // Pre-allocate all ROS 2 message containers so on_timer() does zero heap allocations.
    cmd_stamped_msg_.header.frame_id = cmd_frame_id_;
    horizon_msg_.header.frame_id = odom_frame_;
    horizon_msg_.poses.resize(kHorizon + 1);
    for (auto& ps : horizon_msg_.poses) {
      ps.header.frame_id = odom_frame_;
      ps.pose.orientation.w = 1.0;
    }
    health_msg_.data.reserve(640);

    diag_msg_.status.resize(1);
    diag_msg_.status[0].name = "autotunempc_cpp_controller";
    diag_msg_.status[0].hardware_id = kPlantId;
    diag_msg_.status[0].message.reserve(64);
    diag_msg_.status[0].values.resize(4);
    diag_msg_.status[0].values[0].key = "state";
    diag_msg_.status[0].values[0].value.reserve(32);
    diag_msg_.status[0].values[1].key = "solve_ms";
    diag_msg_.status[0].values[1].value.reserve(32);
    diag_msg_.status[0].values[2].key = "wcet_ms";
    diag_msg_.status[0].values[2].value.reserve(32);
    diag_msg_.status[0].values[3].key = "fallback_count";
    diag_msg_.status[0].values[3].value.reserve(32);

    // Subscriptions (BEST_EFFORT SensorDataQoS on /odom).
    const std::string odom_topic = get_parameter("odom_topic").as_string();
    const std::string goal_topic = get_parameter("goal_topic").as_string();
    const std::string planned_path_topic = get_parameter("planned_path_topic").as_string();
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic,
        rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic,
        10,
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_goal(*msg); });
    if (!planned_path_topic.empty()) {
      planned_path_sub_ = create_subscription<nav_msgs::msg::Path>(
          planned_path_topic,
          10,
          [this](const nav_msgs::msg::Path::SharedPtr msg) { on_planned_path(*msg); });
    }
    plan_ok_sub_ = create_subscription<std_msgs::msg::Bool>(
        "/mpc/plan_ok",
        10,
        [this](const std_msgs::msg::Bool::SharedPtr msg) { engine_.set_plan_ok(msg->data); });
    corridors_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
        "/mpc/corridors",
        10,
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) { on_corridors(*msg); });
    tilt_imu_sub_.reset();
    if (enable_tilt_guard_) {
      tilt_imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
          tilt_imu_topic_,
          rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
            if (msg) {
              on_tilt_imu(*msg);
            }
          });
    }

    RCLCPP_INFO(
        get_logger(),
        "Configured autotunempc_cpp_controller (plant=%s, backend=%s, period=%.3fs)",
        kPlantId,
        engine_.backend_name(),
        period_s_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    if (cmd_twist_pub_) cmd_twist_pub_->on_activate();
    if (cmd_stamped_pub_) cmd_stamped_pub_->on_activate();
    if (horizon_pub_) horizon_pub_->on_activate();
    if (health_pub_) health_pub_->on_activate();
    if (diag_pub_) diag_pub_->on_activate();
    active_ = true;
    const auto period_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(period_s_));
    timer_ = create_wall_timer(period_ns, [this]() { on_timer(); });
    RCLCPP_INFO(get_logger(), "Activated autotunempc_cpp_controller");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override {
    active_ = false;
    if (timer_) {
      timer_->cancel();
      timer_.reset();
    }
    // Publish immediate safe stop twist before deactivating publishers.
    publish_command(engine_.stop_command(), get_clock()->now());
    if (cmd_twist_pub_) cmd_twist_pub_->on_deactivate();
    if (cmd_stamped_pub_) cmd_stamped_pub_->on_deactivate();
    if (horizon_pub_) horizon_pub_->on_deactivate();
    if (health_pub_) health_pub_->on_deactivate();
    if (diag_pub_) diag_pub_->on_deactivate();
    RCLCPP_INFO(get_logger(), "Deactivated autotunempc_cpp_controller (stop command published)");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override {
    active_ = false;
    timer_.reset();
    odom_sub_.reset();
    goal_sub_.reset();
    planned_path_sub_.reset();
    plan_ok_sub_.reset();
    corridors_sub_.reset();
    tilt_imu_sub_.reset();
    cmd_twist_pub_.reset();
    cmd_stamped_pub_.reset();
    horizon_pub_.reset();
    health_pub_.reset();
    diag_pub_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    engine_.cleanup();
    RCLCPP_INFO(get_logger(), "Cleaned up autotunempc_cpp_controller");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override {
    if (active_) {
      publish_command(engine_.stop_command(), get_clock()->now());
    }
    active_ = false;
    timer_.reset();
    engine_.cleanup();
    RCLCPP_INFO(get_logger(), "Shut down autotunempc_cpp_controller");
    return CallbackReturn::SUCCESS;
  }

 private:
  void on_odom(const nav_msgs::msg::Odometry& msg) {
    const double now_s = get_clock()->now().seconds();
    const double stamp_s = static_cast<double>(msg.header.stamp.sec) +
                           1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
    const bool has_stamp = (msg.header.stamp.sec != 0 || msg.header.stamp.nanosec != 0);
    StateVec pose = engine_.state();
    if constexpr (kNx >= 1) pose[0] = msg.pose.pose.position.x;
    if constexpr (kNx >= 2) pose[1] = msg.pose.pose.position.y;
    if constexpr (kHoverSafe && kNx >= 6) {
      pose[2] = msg.pose.pose.position.z;
      pose[3] = msg.twist.twist.linear.x;
      pose[4] = msg.twist.twist.linear.y;
      pose[5] = msg.twist.twist.linear.z;
    } else if constexpr (kNx >= 3) {
      pose[2] = yaw_from_quaternion(
          msg.pose.pose.orientation.x,
          msg.pose.pose.orientation.y,
          msg.pose.pose.orientation.z,
          msg.pose.pose.orientation.w);
    }
    const double sample_s = (has_stamp && std::isfinite(stamp_s) && std::abs(now_s - stamp_s) < 3600.0)
                                ? stamp_s
                                : now_s;
    double next_delta_est = delta_act_est_;
    if constexpr (kIsAckermannLagged && kNx >= 5) {
      const double dt_odom =
          has_odom_lag_s_ ? std::clamp(sample_s - last_odom_lag_s_, 0.0, 0.5) : kDt;
      next_delta_est = evolve_first_order_lag(
          delta_act_est_, last_delta_cmd_, kAckermannTauDelta, dt_odom);
      pose[3] = msg.twist.twist.linear.x;
      pose[4] = next_delta_est;
    } else if constexpr ((kIsAccelInputDiffDrive || kIsIcrLagged) && kNx >= 5) {
      pose[3] = msg.twist.twist.linear.x;
      pose[4] = msg.twist.twist.angular.z;
    } else if constexpr (kIsOmniMecanum && kNx >= 6) {
      pose[3] = msg.twist.twist.linear.x;
      pose[4] = msg.twist.twist.linear.y;
      pose[5] = msg.twist.twist.angular.z;
    }
    const std::array<double, 3> twist{
        msg.twist.twist.linear.x,
        msg.twist.twist.linear.y,
        kHoverSafe ? msg.twist.twist.linear.z : msg.twist.twist.angular.z};
    if (!engine_.on_odom(now_s, stamp_s, has_stamp, pose, twist, true)) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 1000, "Rejected invalid, teleported, or frozen /odom sample");
      return;
    }
    if constexpr (kIsAckermannLagged && kNx >= 5) {
      delta_act_est_ = next_delta_est;
      last_odom_lag_s_ = sample_s;
      has_odom_lag_s_ = true;
    }
  }

  void on_goal(const geometry_msgs::msg::PoseStamped& msg) {
    double px = msg.pose.position.x;
    double py = msg.pose.position.y;
    double pz = msg.pose.position.z;
    double yaw = yaw_from_quaternion(
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w);
    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) || !std::isfinite(yaw)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Rejected non-finite /goal_pose");
      return;
    }
    const std::string& src_frame = msg.header.frame_id;
    if (!src_frame.empty() && src_frame != odom_frame_) {
      if (!tf_buffer_) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "TF buffer unavailable; rejecting /goal_pose in frame '%s'",
            src_frame.c_str());
        return;
      }
      try {
        const auto tf = tf_buffer_->lookupTransform(
            odom_frame_,
            src_frame,
            tf2::TimePointZero,
            tf2::durationFromSec(tf_tolerance_s_));
        const double tf_yaw = yaw_from_quaternion(
            tf.transform.rotation.x,
            tf.transform.rotation.y,
            tf.transform.rotation.z,
            tf.transform.rotation.w);
        if (!std::isfinite(tf_yaw)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Invalid TF quaternion; rejecting /goal_pose");
          return;
        }
        const double c = std::cos(tf_yaw);
        const double s = std::sin(tf_yaw);
        const double tx = c * px - s * py + tf.transform.translation.x;
        const double ty = s * px + c * py + tf.transform.translation.y;
        px = tx;
        py = ty;
        yaw = wrap_angle(yaw + tf_yaw);
      } catch (const std::exception& ex) {
        RCLCPP_WARN_THROTTLE(
            get_logger(),
            *get_clock(),
            1000,
            "TF %s -> %s unavailable (%s); rejecting /goal_pose",
            src_frame.c_str(),
            odom_frame_.c_str(),
            ex.what());
        return;
      }
    }

    StateVec goal = engine_.goal();
    if constexpr (kNx >= 1) goal[0] = px;
    if constexpr (kNx >= 2) goal[1] = py;
    if constexpr (kHoverSafe && kNx >= 3) {
      goal[2] = pz;
    } else if constexpr (kNx >= 3) {
      goal[2] = yaw;
    }
    if constexpr ((kIsAckermannLagged || kIsAccelInputDiffDrive || kIsIcrLagged) && kNx >= 5) {
      goal[3] = 0.0;
      goal[4] = 0.0;
    } else if constexpr (kIsOmniMecanum && kNx >= 6) {
      goal[3] = 0.0;
      goal[4] = 0.0;
      goal[5] = 0.0;
    }
    engine_.set_goal(goal);
  }

  void on_planned_path(const nav_msgs::msg::Path& msg) {
    const std::size_t raw_n = msg.poses.size();
    if (raw_n < 2) {
      engine_.clear_plan();
      return;
    }
    double tf_c = 1.0;
    double tf_s = 0.0;
    double tf_tx = 0.0;
    double tf_ty = 0.0;
    double tf_yaw = 0.0;
    const std::string& path_frame = msg.header.frame_id;
    if (!path_frame.empty() && path_frame != odom_frame_) {
      if (!tf_buffer_) {
        return;
      }
      try {
        const auto tf = tf_buffer_->lookupTransform(
            odom_frame_,
            path_frame,
            tf2::TimePointZero,
            tf2::durationFromSec(tf_tolerance_s_));
        tf_yaw = yaw_from_quaternion(
            tf.transform.rotation.x,
            tf.transform.rotation.y,
            tf.transform.rotation.z,
            tf.transform.rotation.w);
        if (!std::isfinite(tf_yaw)) {
          return;
        }
        tf_c = std::cos(tf_yaw);
        tf_s = std::sin(tf_yaw);
        tf_tx = tf.transform.translation.x;
        tf_ty = tf.transform.translation.y;
      } catch (const std::exception&) {
        return;
      }
    }

    const std::size_t out_n = std::min(raw_n, ControllerEngine::kMaxPlanPoses);
    for (std::size_t i = 0; i < out_n; ++i) {
      const std::size_t src_idx =
          (raw_n <= ControllerEngine::kMaxPlanPoses)
              ? i
              : ((i + 1 == out_n) ? (raw_n - 1) : ((i * (raw_n - 1)) / (out_n - 1)));
      const auto& ps = msg.poses[src_idx].pose;
      double px = ps.position.x;
      double py = ps.position.y;
      double pz = ps.position.z;
      double yaw = yaw_from_quaternion(
          ps.orientation.x, ps.orientation.y, ps.orientation.z, ps.orientation.w);
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz) || !std::isfinite(yaw)) {
        return;
      }
      const double tx = tf_c * px - tf_s * py + tf_tx;
      const double ty = tf_s * px + tf_c * py + tf_ty;
      StateVec st = engine_.goal();
      if constexpr (kNx >= 1) st[0] = tx;
      if constexpr (kNx >= 2) st[1] = ty;
      if constexpr (kHoverSafe && kNx >= 3) {
        st[2] = pz;
      } else if constexpr (kNx >= 3) {
        st[2] = wrap_angle(yaw + tf_yaw);
      }
      path_buf_[i] = st;
    }
    engine_.set_plan(path_buf_.data(), out_n);
  }

  void on_corridors(const std_msgs::msg::Float64MultiArray& msg) {
    if constexpr (!kSafeCorridors) {
      (void)msg;
      return;
    } else {
      constexpr std::size_t kACount = kNSafe * kSafeDim * (kHorizon + 1);
      constexpr std::size_t kBCount = kNSafe * (kHorizon + 1);
      if (msg.data.size() != kACount + kBCount) {
        return;
      }
      for (std::size_t i = 0; i < kACount; ++i) {
        corridor_a_buf_[i] = msg.data[i];
      }
      for (std::size_t i = 0; i < kBCount; ++i) {
        corridor_b_buf_[i] = msg.data[kACount + i];
      }
      engine_.set_corridors(corridor_a_buf_, corridor_b_buf_);
    }
  }

  void publish_command(const InputVec& cmd, const rclcpp::Time& stamp) noexcept {
    geometry_msgs::msg::Twist& tw = stamped_cmd_vel_ ? cmd_stamped_msg_.twist : cmd_twist_msg_;
    tw.linear.x = 0.0;
    tw.linear.y = 0.0;
    tw.linear.z = 0.0;
    tw.angular.x = 0.0;
    tw.angular.y = 0.0;
    tw.angular.z = 0.0;
    if constexpr (kHoverSafe && kNu >= 3) {
      tw.angular.x = cmd[0];
      tw.angular.y = cmd[1];
      tw.linear.z = cmd[2];
    } else if constexpr (kIsOmniMecanum && kNu >= 3) {
      tw.linear.x = cmd[0];
      tw.linear.y = cmd[1];
      tw.angular.z = cmd[2];
    } else {
      if constexpr (kNu >= 1) tw.linear.x = cmd[0];
      if constexpr (kNu >= 2) {
        last_delta_cmd_ = cmd[1];
        tw.angular.z = ackermann_angular_z(
            (kNu >= 1) ? cmd[0] : 0.0, cmd[1], ackermann_twist_mode_);
      }
    }
    if (stamped_cmd_vel_) {
      if (cmd_stamped_pub_ && cmd_stamped_pub_->is_activated()) {
        cmd_stamped_msg_.header.stamp = stamp;
        cmd_stamped_pub_->publish(cmd_stamped_msg_);
      }
    } else {
      if (cmd_twist_pub_ && cmd_twist_pub_->is_activated()) {
        cmd_twist_pub_->publish(cmd_twist_msg_);
      }
    }
  }

  void on_tilt_imu(const sensor_msgs::msg::Imu& msg) {
    const char* raw_frame = msg.header.frame_id.c_str();
    if (raw_frame[0] == '/') {
      ++raw_frame;
    }
    const char* target_cstr = cmd_frame_id_.c_str();
    if (target_cstr[0] == '/') {
      ++target_cstr;
    }
    if (raw_frame[0] == '\0') {
      tilt_imu_fault_code_.store(3, std::memory_order_relaxed);
      return;
    }
    const bool same_as_target = (std::strcmp(raw_frame, target_cstr) == 0);
    const bool cache_hit = tilt_imu_rot_valid_ && (std::strcmp(raw_frame, tilt_imu_cached_frame_.data()) == 0);
    if (!cache_hit) {
      if (same_as_target) {
        tilt_imu_rot_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
      } else {
        if (!tf_buffer_) {
          tilt_imu_fault_code_.store(3, std::memory_order_relaxed);
          return;
        }
        try {
          const auto tf_msg = tf_buffer_->lookupTransform(target_cstr, raw_frame, tf2::TimePointZero);
          const double qx_raw = tf_msg.transform.rotation.x;
          const double qy_raw = tf_msg.transform.rotation.y;
          const double qz_raw = tf_msg.transform.rotation.z;
          const double qw_raw = tf_msg.transform.rotation.w;
          const double qn = std::sqrt(qx_raw * qx_raw + qy_raw * qy_raw + qz_raw * qz_raw + qw_raw * qw_raw);
          if (!std::isfinite(qn) || qn < 1.0e-9) {
            tilt_imu_fault_code_.store(3, std::memory_order_relaxed);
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
        } catch (const tf2::TransformException&) {
          tilt_imu_fault_code_.store(3, std::memory_order_relaxed);
          return;
        }
      }
      const std::size_t flen = std::min(std::strlen(raw_frame), kMaxFrameIdLen - 1U);
      std::memcpy(tilt_imu_cached_frame_.data(), raw_frame, flen);
      tilt_imu_cached_frame_[flen] = '\0';
      tilt_imu_rot_valid_ = true;
    }

    const double ax_s = msg.linear_acceleration.x;
    const double ay_s = msg.linear_acceleration.y;
    const double az_s = msg.linear_acceleration.z;
    const double gx_s = msg.angular_velocity.x;
    const double gy_s = msg.angular_velocity.y;
    const double gz_s = msg.angular_velocity.z;
    if (!std::isfinite(ax_s) || !std::isfinite(ay_s) || !std::isfinite(az_s)) {
      tilt_imu_fault_code_.store(4, std::memory_order_relaxed);
      return;
    }
    if (!std::isfinite(gx_s) || !std::isfinite(gy_s) || !std::isfinite(gz_s)) {
      tilt_imu_fault_code_.store(6, std::memory_order_relaxed);
      return;
    }
    const auto& R = tilt_imu_rot_;
    const double ax_b = R[0] * ax_s + R[1] * ay_s + R[2] * az_s;
    const double ay_b = R[3] * ax_s + R[4] * ay_s + R[5] * az_s;
    const double az_b = R[6] * ax_s + R[7] * ay_s + R[8] * az_s;
    const double gx_b = R[0] * gx_s + R[1] * gy_s + R[2] * gz_s;
    const double gy_b = R[3] * gx_s + R[4] * gy_s + R[5] * gz_s;
    const double a_norm = std::sqrt(ax_b * ax_b + ay_b * ay_b + az_b * az_b);
    if (!std::isfinite(a_norm) || a_norm < 1.0e-3) {
      tilt_imu_fault_code_.store(5, std::memory_order_relaxed);
      return;
    }
    const double stamp_s = static_cast<double>(msg.header.stamp.sec) +
                           1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
    const double sample_s = (stamp_s > 0.0) ? stamp_s : get_clock()->now().seconds();
    tilt_seq_.fetch_add(1U, std::memory_order_acq_rel);
    tilt_ax_.store(ax_b, std::memory_order_relaxed);
    tilt_ay_.store(ay_b, std::memory_order_relaxed);
    tilt_az_.store(az_b, std::memory_order_relaxed);
    tilt_gx_.store(gx_b, std::memory_order_relaxed);
    tilt_gy_.store(gy_b, std::memory_order_relaxed);
    tilt_stamp_s_.store(sample_s, std::memory_order_relaxed);
    std::atomic_thread_fence(std::memory_order_release);
    tilt_seq_.fetch_add(1U, std::memory_order_release);
    has_tilt_imu_sample_.store(true, std::memory_order_relaxed);
    tilt_imu_fault_code_.store(0, std::memory_order_relaxed);
  }

  void apply_tilt_guard(double now_s) {
    if (!enable_tilt_guard_) {
      return;
    }
    const int fault_code = tilt_imu_fault_code_.load(std::memory_order_relaxed);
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
      return;
    }
    if (!has_tilt_imu_sample_.load(std::memory_order_relaxed)) {
      engine_.note_tilt_imu_fault("tilt_imu_missing");
      return;
    }
    double ax_b = 0.0;
    double ay_b = 0.0;
    double az_b = 9.81;
    double gx_b = 0.0;
    double gy_b = 0.0;
    double stamp_s = 0.0;
    bool seqlock_ok = false;
    for (int attempt = 0; attempt < 3; ++attempt) {
      const std::uint64_t s1 = tilt_seq_.load(std::memory_order_acquire);
      if ((s1 & 1U) != 0U) {
        continue;
      }
      ax_b = tilt_ax_.load(std::memory_order_relaxed);
      ay_b = tilt_ay_.load(std::memory_order_relaxed);
      az_b = tilt_az_.load(std::memory_order_relaxed);
      gx_b = tilt_gx_.load(std::memory_order_relaxed);
      gy_b = tilt_gy_.load(std::memory_order_relaxed);
      stamp_s = tilt_stamp_s_.load(std::memory_order_relaxed);
      std::atomic_thread_fence(std::memory_order_acquire);
      const std::uint64_t s2 = tilt_seq_.load(std::memory_order_relaxed);
      if (s1 == s2) {
        seqlock_ok = true;
        break;
      }
    }
    if (!seqlock_ok) {
      engine_.note_tilt_imu_fault("tilt_imu_seqlock");
      return;
    }
    if (!std::isfinite(stamp_s) || (now_s - stamp_s) > tilt_imu_timeout_s_) {
      engine_.note_tilt_imu_fault("tilt_imu_stale");
      return;
    }
    double dt = period_s_;
    if (tilt_has_prev_consume_ && std::isfinite(stamp_s)) {
      const double raw_dt = stamp_s - tilt_prev_consume_s_;
      if (std::isfinite(raw_dt) && raw_dt > 1.0e-6) {
        dt = std::clamp(raw_dt, 0.001, 0.10);
      }
    }
    tilt_prev_consume_s_ = stamp_s;
    tilt_has_prev_consume_ = true;
    engine_.on_imu_tilt_sample(ax_b, ay_b, az_b, gx_b, gy_b, dt);
    const double roll = std::atan2(ay_b, az_b);
    const double pitch = std::atan2(-ax_b, std::hypot(ay_b, az_b));
    engine_.note_tilt_imu_ok(stamp_s, pitch, roll);
  }

  void on_timer() {
    if (!active_) {
      return;
    }
    const rclcpp::Time now_time = get_clock()->now();
    apply_tilt_guard(now_time.seconds());
    const StepOutput out = engine_.step(now_time.seconds());
    if constexpr (kIsAccelInputDiffDrive && kNx >= 5 && kNu >= 2) {
      InputVec vel_cmd{};
      vel_cmd.fill(0.0);
      const bool stop_state =
          (out.health.state != HealthState::OK && out.health.state != HealthState::SHIFTED_FALLBACK) ||
          out.health.goal_latched;
      if (!stop_state) {
        if (out.has_prediction && std::isfinite(out.prediction[1][3]) && std::isfinite(out.prediction[1][4])) {
          vel_cmd[0] = std::clamp(out.prediction[1][3], kXMin[3], kXMax[3]);
          vel_cmd[1] = std::clamp(out.prediction[1][4], kXMin[4], kXMax[4]);
        } else {
          const StateVec& st_now = engine_.state();
          vel_cmd[0] = std::clamp(st_now[3] + out.command[0] * kDt, kXMin[3], kXMax[3]);
          vel_cmd[1] = std::clamp(st_now[4] + out.command[1] * kDt, kXMin[4], kXMax[4]);
        }
      }
      publish_command(vel_cmd, now_time);
    } else if constexpr (kIsOmniMecanum && kNx >= 6 && kNu >= 3) {
      InputVec vel_cmd{};
      vel_cmd.fill(0.0);
      const bool stop_state =
          (out.health.state != HealthState::OK && out.health.state != HealthState::SHIFTED_FALLBACK) ||
          out.health.goal_latched;
      if (!stop_state) {
        if (out.has_prediction && std::isfinite(out.prediction[1][3]) &&
            std::isfinite(out.prediction[1][4]) && std::isfinite(out.prediction[1][5])) {
          vel_cmd[0] = std::clamp(out.prediction[1][3], kXMin[3], kXMax[3]);
          vel_cmd[1] = std::clamp(out.prediction[1][4], kXMin[4], kXMax[4]);
          vel_cmd[2] = std::clamp(out.prediction[1][5], kXMin[5], kXMax[5]);
        } else {
          const StateVec& st_now = engine_.state();
          vel_cmd[0] = std::clamp(st_now[3] + out.command[0] * kDt, kXMin[3], kXMax[3]);
          vel_cmd[1] = std::clamp(st_now[4] + out.command[1] * kDt, kXMin[4], kXMax[4]);
          vel_cmd[2] = std::clamp(st_now[5] + out.command[2] * kDt, kXMin[5], kXMax[5]);
        }
      }
      publish_command(vel_cmd, now_time);
    } else {
      publish_command(out.command, now_time);
    }

    if (out.has_prediction && horizon_pub_ && horizon_pub_->is_activated()) {
      horizon_msg_.header.stamp = now_time;
      for (std::size_t k = 0; k <= kHorizon; ++k) {
        auto& ps = horizon_msg_.poses[k];
        ps.header.stamp = now_time;
        ps.pose.position.x = (kNx >= 1) ? out.prediction[k][0] : 0.0;
        ps.pose.position.y = (kNx >= 2) ? out.prediction[k][1] : 0.0;
        if constexpr (kHoverSafe && kNx >= 3) {
          ps.pose.position.z = out.prediction[k][2];
          ps.pose.orientation.z = 0.0;
          ps.pose.orientation.w = 1.0;
        } else if constexpr (kNx >= 3) {
          const double yaw = out.prediction[k][2];
          ps.pose.position.z = 0.0;
          ps.pose.orientation.z = std::sin(0.5 * yaw);
          ps.pose.orientation.w = std::cos(0.5 * yaw);
        }
      }
      horizon_pub_->publish(horizon_msg_);
    }

    if (health_pub_ && health_pub_->is_activated()) {
      char json_buf[640];
      const std::size_t n = format_health_json(out.health, json_buf, sizeof(json_buf));
      health_msg_.data.assign(json_buf, n);
      health_pub_->publish(health_msg_);
    }

    if (diag_pub_ && diag_pub_->is_activated()) {
      diag_msg_.header.stamp = now_time;
      auto& st = diag_msg_.status[0];
      if (out.health.state == HealthState::OK) {
        st.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
      } else if (out.health.state == HealthState::SHIFTED_FALLBACK || out.health.state == HealthState::BLOCKED) {
        st.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
      } else {
        st.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      }
      st.message.assign(
          (out.health.reason != nullptr && out.health.reason[0] != '\0')
              ? out.health.reason
              : health_state_name(out.health.state));
      char num_buf[32];
      st.values[0].value.assign(health_state_name(out.health.state));
      int len = std::snprintf(num_buf, sizeof(num_buf), "%.3f", out.health.solve_ms);
      st.values[1].value.assign(
          num_buf, len > 0 ? std::min<std::size_t>(static_cast<std::size_t>(len), sizeof(num_buf) - 1U) : 0U);
      len = std::snprintf(num_buf, sizeof(num_buf), "%.3f", out.health.wcet_ms);
      st.values[2].value.assign(
          num_buf, len > 0 ? std::min<std::size_t>(static_cast<std::size_t>(len), sizeof(num_buf) - 1U) : 0U);
      len = std::snprintf(num_buf, sizeof(num_buf), "%llu", static_cast<unsigned long long>(out.health.fallback_count));
      st.values[3].value.assign(
          num_buf, len > 0 ? std::min<std::size_t>(static_cast<std::size_t>(len), sizeof(num_buf) - 1U) : 0U);
      diag_pub_->publish(diag_msg_);
    }
  }

  ControllerEngine engine_{};
  bool active_{false};
  bool stamped_cmd_vel_{false};
  AckermannTwistMode ackermann_twist_mode_{AckermannTwistMode::kYawRate};
  double delta_act_est_{0.0};
  double last_delta_cmd_{0.0};
  double last_odom_lag_s_{0.0};
  bool has_odom_lag_s_{false};
  double period_s_{kDt};
  double tf_tolerance_s_{0.2};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  std::string cmd_frame_id_{"base_link"};

  std::array<StateVec, ControllerEngine::kMaxPlanPoses> path_buf_{};
  CorridorA corridor_a_buf_{};
  CorridorB corridor_b_buf_{};

  // Pre-allocated ROS 2 message buffers (zero heap allocations in on_timer).
  geometry_msgs::msg::Twist cmd_twist_msg_{};
  geometry_msgs::msg::TwistStamped cmd_stamped_msg_{};
  nav_msgs::msg::Path horizon_msg_{};
  std_msgs::msg::String health_msg_{};
  diagnostic_msgs::msg::DiagnosticArray diag_msg_{};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{};
  rclcpp::TimerBase::SharedPtr timer_{};
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_{};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_{};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr planned_path_sub_{};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr plan_ok_sub_{};
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr corridors_sub_{};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr tilt_imu_sub_{};
  bool enable_tilt_guard_{false};
  std::string tilt_imu_topic_{""};
  double tilt_imu_timeout_s_{0.5};
  std::atomic<int> tilt_imu_fault_code_{0};
  std::atomic<bool> has_tilt_imu_sample_{false};
  std::atomic<double> tilt_stamp_s_{0.0};
  std::array<char, kMaxFrameIdLen> tilt_imu_cached_frame_{};
  std::array<double, 9> tilt_imu_rot_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  bool tilt_imu_rot_valid_{false};
  std::atomic<std::uint64_t> tilt_seq_{0U};
  std::atomic<double> tilt_ax_{0.0};
  std::atomic<double> tilt_ay_{0.0};
  std::atomic<double> tilt_az_{9.81};
  std::atomic<double> tilt_gx_{0.0};
  std::atomic<double> tilt_gy_{0.0};
  double tilt_prev_consume_s_{0.0};
  bool tilt_has_prev_consume_{false};
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr cmd_twist_pub_{};
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_stamped_pub_{};
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr horizon_pub_{};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr health_pub_{};
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_{};
};

}  // namespace autotunempc

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<autotunempc::MpcLifecycleNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
