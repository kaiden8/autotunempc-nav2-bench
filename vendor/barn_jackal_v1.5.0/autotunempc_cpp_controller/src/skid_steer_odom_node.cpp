// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
// Zero-Python C++20 ROS 2 slip- & bump-resilient skid-steer odometry node.
// Pre-allocates Odometry output & caches wheel joint indices so runtime callbacks perform zero heap allocs.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "autotunempc_core/skid_steer_odom.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace autotunempc {

class SkidSteerOdomNode : public rclcpp::Node {
 public:
  explicit SkidSteerOdomNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
      : rclcpp::Node("skid_steer_odom_node", options) {
    declare_parameter<std::string>("imu_topic", "/imu/data");
    declare_parameter<std::string>("joint_states_topic", "/joint_states");
    declare_parameter<std::string>("odom_topic", "/odometry/skid_steer");
    declare_parameter<std::string>("odom_frame", "odom");
    declare_parameter<std::string>("base_frame", "base_link");
    declare_parameter<double>("wheel_radius_m", 0.11);
    declare_parameter<double>("track_width_m", 0.42);
    declare_parameter<double>("slip", kLateralSlip);
    declare_parameter<double>("track_width_factor", kTrackWidthFactor);
    declare_parameter<double>("roc_delta_chi", kRocDeltaChi);
    declare_parameter<double>("roc_transition_radius_m", kRocTransitionRadiusM);
    declare_parameter<double>("roc_delta_x_icr", kRocDeltaXIcr);
    declare_parameter<double>("longitudinal_scale", 1.0);
    declare_parameter<double>("turn_slip_kv", 0.0);
    declare_parameter<double>("max_slip_denom", 2.0);
    declare_parameter<double>("gravity_ref_mps2", 9.81);
    declare_parameter<bool>("auto_calibrate_g_ref", true);
    declare_parameter<double>("imu_timeout_s", 0.25);
    declare_parameter<double>("alpha_terrain", 1.0);
    declare_parameter<std::string>("front_left_joint", "front_left_wheel_joint");
    declare_parameter<std::string>("rear_left_joint", "rear_left_wheel_joint");
    declare_parameter<std::string>("front_right_joint", "front_right_wheel_joint");
    declare_parameter<std::string>("rear_right_joint", "rear_right_wheel_joint");

    wheel_radius_m_ = std::max(0.01, get_parameter("wheel_radius_m").as_double());
    estimator_track_width_m_ = std::max(0.05, get_parameter("track_width_m").as_double());
    alpha_terrain_ = clamp_alpha_terrain(get_parameter("alpha_terrain").as_double());
    joint_names_[0] = get_parameter("front_left_joint").as_string();
    joint_names_[1] = get_parameter("rear_left_joint").as_string();
    joint_names_[2] = get_parameter("front_right_joint").as_string();
    joint_names_[3] = get_parameter("rear_right_joint").as_string();

    SkidSteerOdomConfig cfg{};
    cfg.track_width_m = get_parameter("track_width_m").as_double();
    cfg.slip = get_parameter("slip").as_double();
    cfg.track_width_factor = get_parameter("track_width_factor").as_double();
    cfg.roc_delta_chi = get_parameter("roc_delta_chi").as_double();
    cfg.roc_transition_radius_m = get_parameter("roc_transition_radius_m").as_double();
    cfg.roc_delta_x_icr = get_parameter("roc_delta_x_icr").as_double();
    cfg.longitudinal_scale = get_parameter("longitudinal_scale").as_double();
    cfg.turn_slip_kv = get_parameter("turn_slip_kv").as_double();
    cfg.max_slip_denom = get_parameter("max_slip_denom").as_double();
    cfg.gravity_ref_mps2 = get_parameter("gravity_ref_mps2").as_double();
    cfg.auto_calibrate_g_ref = get_parameter("auto_calibrate_g_ref").as_bool();
    auto_calibrate_g_ref_ = cfg.auto_calibrate_g_ref;
    imu_g_ref_ = std::clamp(std::isfinite(cfg.gravity_ref_mps2) ? cfg.gravity_ref_mps2 : 9.81, 8.0, 12.5);
    imu_g_ref_locked_ = !auto_calibrate_g_ref_;
    imu_timeout_s_ = get_parameter("imu_timeout_s").as_double();
    if (!std::isfinite(imu_timeout_s_) || imu_timeout_s_ <= 0.0) {
      imu_timeout_s_ = 0.25;
    }
    estimator_.configure(cfg);

    base_frame_ = get_parameter("base_frame").as_string();
    imu_cached_frame_.fill('\0');
    odom_msg_.header.frame_id = get_parameter("odom_frame").as_string();
    odom_msg_.child_frame_id = base_frame_;
    odom_msg_.pose.covariance.fill(0.0);
    odom_msg_.twist.covariance.fill(0.0);
    odom_msg_.pose.covariance[0] = 0.05;
    odom_msg_.pose.covariance[7] = 0.05;
    odom_msg_.pose.covariance[35] = 0.02;

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    const auto qos = rclcpp::SensorDataQoS();
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        get_parameter("imu_topic").as_string(),
        qos,
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          if (msg) {
            on_imu(*msg);
          }
        });
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        get_parameter("joint_states_topic").as_string(),
        qos,
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
          if (msg) {
            on_joint_states(*msg);
          }
        });
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(get_parameter("odom_topic").as_string(), 10);
  }

 private:
  void on_imu(const sensor_msgs::msg::Imu& msg) {
    const char* raw_frame = msg.header.frame_id.c_str();
    if (raw_frame[0] == '/') {
      ++raw_frame;
    }
    const char* base_cstr = base_frame_.c_str();
    if (base_cstr[0] == '/') {
      ++base_cstr;
    }
    if (raw_frame[0] == '\0') {
      RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          5000,
          "SkidSteerOdom IMU message has empty frame_id; skipping sample rather than feeding unrotated IMU data");
      return;
    }

    const bool same_as_base = (std::strcmp(raw_frame, base_cstr) == 0);
    const bool cache_hit = imu_rot_valid_ && (std::strcmp(raw_frame, imu_cached_frame_.data()) == 0);
    if (!cache_hit) {
      if (same_as_base) {
        imu_rot_ = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
        imu_rot_q_ = {0.0, 0.0, 0.0, 1.0};
      } else {
        if (!tf_buffer_) {
          RCLCPP_WARN_THROTTLE(
              get_logger(),
              *get_clock(),
              5000,
              "SkidSteerOdom IMU TF buffer unavailable for '%s' -> '%s'; skipping sample",
              raw_frame,
              base_cstr);
          return;
        }
        try {
          const auto tf_msg = tf_buffer_->lookupTransform(base_cstr, raw_frame, tf2::TimePointZero);
          if (!quat_to_rotation_matrix(
                  tf_msg.transform.rotation.x,
                  tf_msg.transform.rotation.y,
                  tf_msg.transform.rotation.z,
                  tf_msg.transform.rotation.w,
                  imu_rot_,
                  imu_rot_q_)) {
            RCLCPP_WARN_THROTTLE(
                get_logger(),
                *get_clock(),
                5000,
                "SkidSteerOdom IMU TF '%s' -> '%s' has invalid quaternion; skipping sample",
                raw_frame,
                base_cstr);
            return;
          }
        } catch (const tf2::TransformException& ex) {
          RCLCPP_WARN_THROTTLE(
              get_logger(),
              *get_clock(),
              5000,
              "SkidSteerOdom IMU TF lookup '%s' -> '%s' failed (%s); skipping sample",
              raw_frame,
              base_cstr,
              ex.what());
          return;
        }
      }
      const std::size_t flen = std::min(std::strlen(raw_frame), kMaxFrameIdLen - 1U);
      std::memcpy(imu_cached_frame_.data(), raw_frame, flen);
      imu_cached_frame_[flen] = '\0';
      imu_rot_valid_ = true;
      imu_rot_logged_ = false;
    }

    const double ax_s = msg.linear_acceleration.x;
    const double ay_s = msg.linear_acceleration.y;
    const double az_s = msg.linear_acceleration.z;
    const double gx_s = msg.angular_velocity.x;
    const double gy_s = msg.angular_velocity.y;
    const double gz_s = msg.angular_velocity.z;
    if (!std::isfinite(ax_s) || !std::isfinite(ay_s) || !std::isfinite(az_s) ||
        !std::isfinite(gx_s) || !std::isfinite(gy_s) || !std::isfinite(gz_s)) {
      return;
    }

    double ax_b = 0.0, ay_b = 0.0, az_b = 9.81;
    double gx_b = 0.0, gy_b = 0.0, gz_b = 0.0;
    apply_rotation_matrix(imu_rot_, ax_s, ay_s, az_s, ax_b, ay_b, az_b);
    apply_rotation_matrix(imu_rot_, gx_s, gy_s, gz_s, gx_b, gy_b, gz_b);

    // Auto-calibrate stationary gravity reference g_ref at IMU rate (clamped [8.0, 12.5] m/s^2).
    const double a_norm = std::sqrt(ax_b * ax_b + ay_b * ay_b + az_b * az_b);
    const double w_norm = std::sqrt(gx_b * gx_b + gy_b * gy_b + gz_b * gz_b);
    if (auto_calibrate_g_ref_ && !imu_g_ref_locked_ &&
        std::isfinite(a_norm) && a_norm >= 6.0 && a_norm <= 15.0) {
      if (w_norm < 0.15) {
        imu_g_ref_sum_ += a_norm;
        ++imu_g_ref_count_;
        imu_g_ref_ = std::clamp(imu_g_ref_sum_ / static_cast<double>(imu_g_ref_count_), 8.0, 12.5);
        estimator_.set_gravity_ref(imu_g_ref_);
        if (imu_g_ref_count_ >= 50) {
          imu_g_ref_locked_ = true;
        }
      } else if (imu_g_ref_count_ >= 5) {
        imu_g_ref_locked_ = true;
      }
    }

    if (!imu_rot_logged_) {
      imu_rot_logged_ = true;
      RCLCPP_INFO(
          get_logger(),
          "SkidSteerOdom IMU TF resolved '%s' -> '%s': q=(%.4f, %.4f, %.4f, %.4f), g_ref=%.2f m/s^2, "
          "initial base accel=(%.2f, %.2f, %.2f) m/s^2",
          raw_frame,
          base_cstr,
          imu_rot_q_[0],
          imu_rot_q_[1],
          imu_rot_q_[2],
          imu_rot_q_[3],
          imu_g_ref_,
          ax_b,
          ay_b,
          az_b);
    }

    imu_wz_ = gz_b;
    imu_ax_ = ax_b;
    imu_ay_ = ay_b;
    imu_az_ = az_b;
    has_imu_ = true;
    const double stamp_s = static_cast<double>(msg.header.stamp.sec) +
                           1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
    last_imu_stamp_s_ = (stamp_s > 0.0) ? stamp_s : get_clock()->now().seconds();
  }

  void resolve_indices(const sensor_msgs::msg::JointState& msg) noexcept {
    joint_idx_.fill(-1);
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      for (std::size_t j = 0; j < 4U; ++j) {
        if (joint_idx_[j] < 0 && msg.name[i] == joint_names_[j]) {
          joint_idx_[j] = static_cast<int>(i);
        }
      }
    }
    indices_resolved_ = (joint_idx_[0] >= 0 && joint_idx_[2] >= 0);
  }

  void on_joint_states(const sensor_msgs::msg::JointState& msg) {
    if (msg.velocity.empty()) {
      return;
    }
    resolve_indices(msg);
    if (!indices_resolved_) {
      return;
    }
    const double stamp_s = static_cast<double>(msg.header.stamp.sec) +
                           1.0e-9 * static_cast<double>(msg.header.stamp.nanosec);
    const double now_s = (stamp_s > 0.0) ? stamp_s : get_clock()->now().seconds();
    if (!has_prev_time_) {
      prev_time_s_ = now_s;
      has_prev_time_ = true;
      return;
    }
    const double dt_s = now_s - prev_time_s_;
    if (!(dt_s > 1.0e-5)) {
      return;
    }
    if (dt_s > 0.5) {
      prev_time_s_ = now_s;
      odom_gap_ = true;
      odom_msg_.pose.covariance[0] = std::min(25.0, odom_msg_.pose.covariance[0] + 1.0);
      odom_msg_.pose.covariance[7] = std::min(25.0, odom_msg_.pose.covariance[7] + 1.0);
      odom_msg_.pose.covariance[35] = std::min(4.0, odom_msg_.pose.covariance[35] + 0.25);
      RCLCPP_WARN(
          get_logger(),
          "SkidSteerOdom joint-state gap dt=%.3f s exceeds 0.5 s; holding pose and flagging reset",
          dt_s);
      odom_pub_->publish(odom_msg_);
      return;
    }
    prev_time_s_ = now_s;
    odom_gap_ = false;

    const auto vel_at = [&](int idx, double fallback) noexcept -> double {
      if (idx < 0 || static_cast<std::size_t>(idx) >= msg.velocity.size()) {
        return fallback;
      }
      const double w_radps = msg.velocity[static_cast<std::size_t>(idx)];
      return std::isfinite(w_radps) ? (w_radps * wheel_radius_m_) : fallback;
    };

    const double v_fl = vel_at(joint_idx_[0], 0.0);
    const double v_rl = vel_at(joint_idx_[1], v_fl);
    const double v_fr = vel_at(joint_idx_[2], 0.0);
    const double v_rr = vel_at(joint_idx_[3], v_fr);

    double yaw_rate = imu_wz_;
    bool imu_stale = false;
    if (!has_imu_ || imu_sample_is_stale(now_s, last_imu_stamp_s_, imu_timeout_s_)) {
      imu_stale = true;
      const double v_left = 0.5 * (v_fl + v_rl);
      const double v_right = 0.5 * (v_fr + v_rr);
      const double b_eff = estimator_.last_output().b_eff;
      const double width = (std::isfinite(b_eff) && b_eff > 0.05) ? b_eff : estimator_track_width_m_;
      yaw_rate = wheel_differential_yaw_rate(v_left, v_right, width);
      RCLCPP_WARN_THROTTLE(
          get_logger(),
          *get_clock(),
          2000,
          "SkidSteerOdom IMU sample is stale or missing; falling back to wheel-differential yaw rate");
    }

    const bool imu_valid = !imu_stale;
    const double ax_use = imu_stale ? 0.0 : imu_ax_;
    const double ay_use = imu_stale ? 0.0 : imu_ay_;
    const double az_use = imu_stale ? imu_g_ref_ : imu_az_;
    const SkidSteerOdomOutput out = estimator_.update_4wheel(
        v_fl, v_rl, v_fr, v_rr, yaw_rate, ax_use, ay_use, az_use, dt_s, alpha_terrain_, imu_valid);

    if (stamp_s > 0.0) {
      odom_msg_.header.stamp = msg.header.stamp;
    } else {
      odom_msg_.header.stamp = get_clock()->now();
    }
    odom_msg_.pose.pose.position.x = out.x;
    odom_msg_.pose.pose.position.y = out.y;
    odom_msg_.pose.pose.position.z = 0.0;
    const double half_yaw = 0.5 * out.yaw;
    odom_msg_.pose.pose.orientation.x = 0.0;
    odom_msg_.pose.pose.orientation.y = 0.0;
    odom_msg_.pose.pose.orientation.z = std::sin(half_yaw);
    odom_msg_.pose.pose.orientation.w = std::cos(half_yaw);
    odom_msg_.twist.twist.linear.x = out.vx;
    odom_msg_.twist.twist.linear.y = out.vy;
    odom_msg_.twist.twist.linear.z = 0.0;
    odom_msg_.twist.twist.angular.x = 0.0;
    odom_msg_.twist.twist.angular.y = 0.0;
    odom_msg_.twist.twist.angular.z = out.omega_z;
    odom_msg_.pose.covariance[0] = out.cov_x;
    odom_msg_.pose.covariance[7] = out.cov_y;
    odom_msg_.pose.covariance[35] = out.cov_yaw;
    odom_msg_.twist.covariance[0] = out.cov_vx;
    odom_msg_.twist.covariance[7] = out.cov_vy;
    odom_msg_.twist.covariance[35] = imu_stale ? std::max(out.cov_wz, 1.0) : out.cov_wz;
    odom_pub_->publish(odom_msg_);
  }

  SkidSteerOdomEstimator estimator_{};
  double wheel_radius_m_{0.11};
  double alpha_terrain_{1.0};
  std::string base_frame_{"base_link"};
  std::array<std::string, 4> joint_names_{};
  std::array<int, 4> joint_idx_{-1, -1, -1, -1};
  bool indices_resolved_{false};
  bool has_imu_{false};
  double last_imu_stamp_s_{0.0};
  double imu_timeout_s_{0.25};
  double estimator_track_width_m_{0.42};
  std::array<char, kMaxFrameIdLen> imu_cached_frame_{};
  std::array<double, 9> imu_rot_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  std::array<double, 4> imu_rot_q_{0.0, 0.0, 0.0, 1.0};
  bool imu_rot_valid_{false};
  bool imu_rot_logged_{false};
  bool auto_calibrate_g_ref_{true};
  double imu_g_ref_{9.81};
  double imu_g_ref_sum_{0.0};
  int imu_g_ref_count_{0};
  bool imu_g_ref_locked_{false};
  double imu_wz_{0.0};
  double imu_ax_{0.0};
  double imu_ay_{0.0};
  double imu_az_{9.81};
  bool has_prev_time_{false};
  bool odom_gap_{false};
  double prev_time_s_{0.0};
  nav_msgs::msg::Odometry odom_msg_{};
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_{};
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_{};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_{};
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_{};
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_{};
};

}  // namespace autotunempc

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<autotunempc::SkidSteerOdomNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
