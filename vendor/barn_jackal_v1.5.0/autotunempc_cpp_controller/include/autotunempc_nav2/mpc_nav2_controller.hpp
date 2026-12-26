// SPDX-License-Identifier: LicenseRef-AutoTuneMPC-Commercial
// AutoTuneMPC Generated C++20 Controller — Commercial Export (Zero-DRM, Royalty-Free)
#ifndef AUTOTUNEMPC_NAV2_MPC_NAV2_CONTROLLER_HPP_
#define AUTOTUNEMPC_NAV2_MPC_NAV2_CONTROLLER_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#if defined(__linux__)
#include <pthread.h>
#endif

#include "autotunempc_core/controller_engine.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#if __has_include("nav2_core/controller_exceptions.hpp")
#include "nav2_core/controller_exceptions.hpp"
#else
#include "nav2_core/exceptions.hpp"
namespace nav2_core {
class ControllerException : public nav2_core::PlannerException {
 public:
  using nav2_core::PlannerException::PlannerException;
};
}  // namespace nav2_core
#endif
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"
#if __has_include("diagnostic_msgs/msg/diagnostic_array.hpp")
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#define AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS 1
#else
#define AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS 0
#endif
#if __has_include("costmap_converter_msgs/msg/obstacle_array_msg.hpp")
#include "costmap_converter_msgs/msg/obstacle_array_msg.hpp"
#define AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER 1
#else
#define AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER 0
#endif

namespace autotunempc {

class MpcNav2Controller : public nav2_core::Controller {
 public:
  static constexpr std::size_t kMaxPlanPoints = 512;
  static constexpr std::size_t kNumSectors = 64;
  static constexpr int kMaxRaySteps = 64;
  static constexpr double kMaxRefNudgeM = 0.35;
  static constexpr double kMaxPlanSmoothDevM = 0.04;
  static constexpr int kDefaultPlanSmoothPasses = 3;
  static constexpr std::size_t kDefaultJitterRingCapacity = 8192;
  static constexpr std::size_t kMinJitterRingCapacity = 64;
  static constexpr std::size_t kMaxJitterRingCapacity = 65536;
  static constexpr std::size_t kHealthJsonCapacity = 896;
  static constexpr std::size_t kMaxDynamicObstacles = 16;
  static constexpr double kDefaultDynamicObstacleTimeoutS = 0.35;
  static constexpr double kDefaultDynamicObstacleMaskPadM = 0.15;
  static constexpr double kDynamicObstacleWakeS = 0.20;
  static constexpr double kDefaultCorridorHysteresisM = 0.06;
  static constexpr double kDefaultCorridorImmediateSafetyM = 0.10;
  static constexpr double kDefaultCorridorPersistMatchM = 0.20;
  static constexpr double kDefaultCorridorTeleportResetM = 1.25;
  static constexpr double kDefaultHealthPublishHz = 1.0;

  struct JitterSample {
    std::uint64_t tick_seq{0};
    std::int64_t t_steady_ns{0};
    double dt_ms{0.0};
    double solve_ms{0.0};
    double total_tick_ms{0.0};
    std::int32_t solver_status{0};
    std::uint8_t fallback_used{0};
  };

  struct JitterSummary {
    std::uint64_t ticks{0};
    std::uint64_t dt_samples{0};
    double target_dt_ms{50.0};
    double last_dt_ms{0.0};
    double min_dt_ms{0.0};
    double max_dt_ms{0.0};
    double mean_dt_ms{0.0};
    double last_abs_jitter_ms{0.0};
    double max_abs_jitter_ms{0.0};
    double last_solve_ms{0.0};
    double max_solve_ms{0.0};
    double last_total_tick_ms{0.0};
    double max_total_tick_ms{0.0};
    std::uint64_t deadline_miss_count{0};
    std::uint64_t fallback_ticks{0};
    std::uint64_t ring_overwrites{0};
  };

  struct SectorObstacle {
    double x{0.0};
    double y{0.0};
    double dist_sq{0.0};
    bool active{false};
  };

  struct CorridorAnchor {
    double x{0.0};
    double y{0.0};
    double nx{0.0};
    double ny{0.0};
    bool active{false};
  };

  struct DynamicObstacleSnapshot {
    std::array<CbfObstacle, kMaxDynamicObstacles> obstacles{};
    std::size_t count{0};
    double stamp_s{0.0};
    bool valid{false};
  };

  MpcNav2Controller() noexcept = default;
  ~MpcNav2Controller() override = default;

  void configure(
      const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
      std::string name,
      std::shared_ptr<tf2_ros::Buffer> tf,
      std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker) override;

  // Zero-alloc in-place variant: caller pre-reserves cmd_out.header.frame_id once so even
  // >15-char TF frames (bypassing std::string SSO) perform strictly 0 heap allocations.
  void computeVelocityCommandsInPlace(
      const geometry_msgs::msg::PoseStamped& pose,
      const geometry_msgs::msg::Twist& velocity,
      nav2_core::GoalChecker* goal_checker,
      geometry_msgs::msg::TwistStamped& cmd_out);

  void setPlan(const nav_msgs::msg::Path& path) override;
  void setSpeedLimit(const double& speed_limit, const bool& percentage) override;

  // Exposed for deterministic offline/costmap testing without duplicating logic.
  std::size_t extract_sector_obstacles(
      nav2_costmap_2d::Costmap2D* costmap,
      double rx,
      double ry,
      std::array<SectorObstacle, kNumSectors>& out_sectors) const noexcept;

  void update_corridors_from_costmap(
      nav2_costmap_2d::Costmap2D* costmap,
      const StateVec& current,
      HorizonStates& x_win) noexcept;
  void update_corridors_from_costmap(
      nav2_costmap_2d::Costmap2D* costmap,
      const StateVec& current,
      HorizonStates& x_win,
      double eval_time_s) noexcept;
  void on_dynamic_obstacles_cloud(const sensor_msgs::msg::PointCloud2& msg);
#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
  void on_dynamic_obstacles_array(const costmap_converter_msgs::msg::ObstacleArrayMsg& msg);
#endif
  double hull_half_len_m() const noexcept { return hull_half_len_m_; }
  double hull_half_wid_m() const noexcept { return hull_half_wid_m_; }
  bool enable_dynamic_obstacle_feed() const noexcept { return enable_dynamic_obstacle_feed_; }
  double dynamic_obstacle_timeout_s() const noexcept { return dynamic_obstacle_timeout_s_; }
  double dynamic_obstacle_mask_pad_m() const noexcept { return dynamic_obstacle_mask_pad_m_; }
  std::uint64_t dyn_obs_rx_count() const noexcept { return dyn_obs_rx_count_.load(std::memory_order_relaxed); }
  std::size_t dyn_obs_active_count() const noexcept { return last_dyn_obs_active_; }
  bool dyn_obs_stale() const noexcept { return dyn_obs_stale_; }
  std::uint64_t dyn_obs_rejected_frame_count() const noexcept {
    return dyn_obs_rejected_frame_count_.load(std::memory_order_relaxed);
  }
  void reset_corridor_history() noexcept;
  const CorridorA& last_corridor_A() const noexcept { return safe_A_buf_; }
  const CorridorB& last_corridor_b() const noexcept { return safe_b_buf_; }
  std::size_t last_corridor_anchor_count() const noexcept { return corridor_hist_count_; }
  CorridorAnchor last_corridor_anchor(std::size_t idx) const noexcept;
  std::size_t last_corridor_normal_cross_count() const noexcept { return corridor_normal_cross_count_; }
  bool enable_corridor_hysteresis() const noexcept { return enable_corridor_hysteresis_; }
  HealthState last_health_state() const noexcept { return last_health_state_; }
  int last_solver_status() const noexcept { return last_solver_status_; }

  std::size_t plan_size() const noexcept { return plan_size_; }
  const StateVec& plan_point(std::size_t idx) const noexcept { return plan_buf_[idx]; }
  double plan_arc(std::size_t idx) const noexcept { return plan_s_[idx]; }
  double plan_curvature(std::size_t idx) const noexcept { return plan_kappa_[idx]; }
  double plan_speed(std::size_t idx) const noexcept { return plan_v_[idx]; }
  double plan_omega(std::size_t idx) const noexcept { return plan_w_[idx]; }
  const HorizonStates& last_x_ref_window() const noexcept { return x_win_buf_; }
  const HorizonInputs& last_u_ref_window() const noexcept { return u_win_buf_; }
  bool in_goal_yaw_align() const noexcept { return in_goal_yaw_align_; }
  const InputVec& last_applied_command() const noexcept { return prev_cmd_; }
  const std::array<double, 2>& last_velocity_command() const noexcept { return prev_vel_cmd_; }
  bool enable_horizon_sgf() const noexcept { return enable_horizon_sgf_; }
  std::size_t sgf_nominal_ticks() const noexcept { return sgf_nominal_ticks_; }
  const char* base_frame_c_str() const noexcept { return base_frame_buf_.data(); }
  ControllerEngine& engine() noexcept { return engine_; }
  const ControllerEngine& engine() const noexcept { return engine_; }
  double alpha_terrain() const noexcept { return engine_.alpha_terrain(); }
  void on_terrain_imu_sample(double omega_z, double a_z_mps2) noexcept {
    if (std::isfinite(omega_z)) {
      imu_wz_.store(omega_z, std::memory_order_relaxed);
    }
    if (std::isfinite(a_z_mps2)) {
      imu_az_.store(a_z_mps2, std::memory_order_relaxed);
    }
    has_imu_sample_.store(true, std::memory_order_relaxed);
  }
  void on_tilt_imu_sample(
      double ax_mps2,
      double ay_mps2,
      double az_mps2,
      double gx_radps = 0.0,
      double gy_radps = 0.0) noexcept {
    if (!std::isfinite(ax_mps2) || !std::isfinite(ay_mps2) || !std::isfinite(az_mps2)) {
      note_tilt_imu_fault("tilt_imu_nan_accel");
      return;
    }
    const double a_norm = std::sqrt(ax_mps2 * ax_mps2 + ay_mps2 * ay_mps2 + az_mps2 * az_mps2);
    if (!std::isfinite(a_norm) || a_norm < 1.0e-3) {
      note_tilt_imu_fault("tilt_imu_zero_accel");
      return;
    }
    tilt_ax_.store(ax_mps2, std::memory_order_relaxed);
    tilt_ay_.store(ay_mps2, std::memory_order_relaxed);
    tilt_az_.store(az_mps2, std::memory_order_relaxed);
    if (std::isfinite(gx_radps)) {
      tilt_gx_.store(gx_radps, std::memory_order_relaxed);
    }
    if (std::isfinite(gy_radps)) {
      tilt_gy_.store(gy_radps, std::memory_order_relaxed);
    }
    has_tilt_imu_sample_.store(true, std::memory_order_relaxed);
    const double stamp_s = clock_ ? clock_->now().seconds() : 0.0;
    tilt_pub_stamp_s_.store(stamp_s, std::memory_order_relaxed);
    tilt_imu_fault_code_.store(0, std::memory_order_relaxed);
  }
  void note_tilt_imu_fault(const char* reason) noexcept;
  void on_tilt_imu_msg(const sensor_msgs::msg::Imu& msg);
  double tilt_g_ref() const noexcept { return tilt_g_ref_pub_.load(std::memory_order_relaxed); }
  std::uint64_t tilt_filter_seq() const noexcept { return tilt_pub_seq_.load(std::memory_order_acquire) >> 1U; }
  const JitterSummary& jitter_summary() const noexcept { return jitter_summary_; }
  std::size_t jitter_ring_capacity() const noexcept { return jitter_ring_.size(); }
  std::size_t jitter_ring_size() const noexcept { return jitter_count_; }
  JitterSample jitter_ring_sample(std::size_t chrono_idx) const noexcept;
  bool flush_jitter_log_csv(const std::string& path_override = "");
  bool mlockall_active() const noexcept { return mlockall_active_; }
  bool rt_sched_active() const noexcept { return rt_sched_active_; }
  int rt_priority_applied() const noexcept { return rt_priority_applied_; }
  double inscribed_radius_m() const noexcept { return inscribed_radius_m_; }
  double health_publish_hz() const noexcept { return health_publish_hz_; }
  std::uint64_t health_publish_count() const noexcept { return health_publish_count_; }
  const std::string& last_health_json() const noexcept;

  static InputVec apply_horizon_sgf_5pt(
      const InputVec& u_m2,
      const InputVec& u_m1,
      const InputVec& u_0,
      const InputVec& u_p1,
      const InputVec& u_p2) noexcept;

  static InputVec interp_predicted_control(
      const ControllerEngine& engine,
      double t_offset_s) noexcept;

 private:
  void smooth_plan_interior() noexcept;
  double compute_tick_dt(
      double now_s,
      std::chrono::steady_clock::time_point steady_now) noexcept;
  void reset_sgf_history(const InputVec& seed) noexcept;
  void reset_cmd_slew_state() noexcept;

  double build_horizon_reference(
      const StateVec& current,
      double current_speed,
      HorizonStates& x_win,
      HorizonInputs& u_win) const noexcept;

  void reset_progress_tracker() noexcept;
  void reset_jitter_stats() noexcept;
  void record_jitter_sample(
      std::chrono::steady_clock::time_point tick_start,
      bool has_dt,
      double dt_ms,
      double solve_ms,
      double total_tick_ms,
      std::int32_t solver_status,
      bool fallback_used) noexcept;
  void apply_mlockall();
  void apply_rt_priority_startup();
  void maybe_apply_rt_priority_worker_noalloc() noexcept;
  void format_current_health_json_noalloc() const noexcept;
  void publish_health_noalloc(
      const HealthSnapshot& health,
      bool has_dt,
      double dt_ms,
      double total_tick_ms) noexcept;
  bool resolve_dynamic_frame_transform(
      const std::string& raw_frame_id,
      double& tf_dx,
      double& tf_dy,
      double& tf_cos,
      double& tf_sin);
  void publish_dynamic_snapshot_noalloc(const DynamicObstacleSnapshot& snap) noexcept;
  bool read_dynamic_snapshot_noalloc(DynamicObstacleSnapshot& out) const noexcept;
  void refresh_active_dynamic_obstacles_noalloc(double eval_time_s) noexcept;
  std::size_t extract_sector_obstacles_masked(
      nav2_costmap_2d::Costmap2D* costmap,
      double rx,
      double ry,
      const CbfObstacle* dyn_obs,
      std::size_t n_dyn,
      std::array<SectorObstacle, kNumSectors>& out_sectors) const noexcept;
  void merge_and_push_obstacles_noalloc(
      const StateVec& current,
      double static_disk_r,
      bool has_static_sectors) noexcept;
  bool shape_crossing_yield_reference_noalloc(
      const StateVec& current,
      double current_speed,
      HorizonStates& x_win,
      HorizonInputs& u_win,
      bool has_static_sectors) const noexcept;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_{};
  rclcpp::Logger logger_{rclcpp::get_logger("autotunempc_nav2")};
  rclcpp::Clock::SharedPtr clock_{};
  std::string plugin_name_{"FollowPath"};
  std::shared_ptr<tf2_ros::Buffer> tf_{};
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_{};

  std::string global_frame_{"odom"};
  std::string base_frame_{"base_link"};
  std::array<char, kMaxFrameIdLen> base_frame_buf_{'b', 'a', 's', 'e', '_', 'l', 'i', 'n', 'k', '\0'};
  std::size_t base_frame_len_{9};
  geometry_msgs::msg::TwistStamped cmd_buf_{};
  bool enable_cbf_safety_filter_{false};
  bool enable_context_obs_soften_{false};
  std::array<CbfObstacle, kMaxCbfObstacles> cbf_obs_buf_{};
  double tf_tolerance_s_{0.2};
  double local_obs_radius_m_{3.0};
  double footprint_radius_m_{0.18};
  double inscribed_radius_m_{0.18};
  bool explicit_inscribed_radius_{false};
  double hull_half_len_m_{0.0};
  double hull_half_wid_m_{0.0};
  bool enable_dynamic_obstacle_feed_{false};
  std::string dynamic_obstacle_topic_{"/mpc/dynamic_obstacles"};
  double dynamic_obstacle_timeout_s_{kDefaultDynamicObstacleTimeoutS};
  double dynamic_obstacle_mask_pad_m_{kDefaultDynamicObstacleMaskPadM};
  double safety_margin_m_{0.08};
  double obstacle_margin_m_{0.24};
  bool enable_corridor_hysteresis_{true};
  double corridor_hysteresis_m_{kDefaultCorridorHysteresisM};
  double corridor_immediate_safety_m_{kDefaultCorridorImmediateSafetyM};
  double corridor_persist_match_m_{kDefaultCorridorPersistMatchM};
  double corridor_teleport_reset_m_{kDefaultCorridorTeleportResetM};
  double health_publish_hz_{kDefaultHealthPublishHz};
  double a_lat_max_{0.8};
  double a_dec_{0.8};
  double stall_timeout_s_{4.0};
  double stall_min_progress_m_{0.05};
  double fallback_goal_tol_m_{0.035};
  double control_rate_hz_{20.0};
  double odom_timeout_s_{kDefaultOdomTimeoutS};
  double max_lin_accel_{0.90};
  double max_ang_accel_{3.20};
  double cmd_slew_scale_{1.0};
  int path_smooth_passes_{kDefaultPlanSmoothPasses};
  bool enable_horizon_sgf_{!kIsAccelInputDiffDrive};
  double rotate_to_goal_xy_tol_{0.10};
  double rotate_to_goal_gain_{2.2};
  double rotate_to_goal_min_w_{0.25};
  AckermannTwistMode ackermann_twist_mode_{AckermannTwistMode::kYawRate};

  ControllerEngine engine_{};
  mutable std::mutex ctrl_mutex_{};
  InputVec nominal_u_min_{kUMin};
  InputVec nominal_u_max_{kUMax};
  InputVec live_u_min_{kUMin};
  InputVec live_u_max_{kUMax};
  StateVec nominal_x_min_{kXMin};
  StateVec nominal_x_max_{kXMax};
  StateVec live_x_min_{kXMin};
  StateVec live_x_max_{kXMax};
  InputVec prev_cmd_{};
  std::array<double, 2> prev_vel_cmd_{0.0, 0.0};
  std::array<double, 3> prev_omni_vel_cmd_{0.0, 0.0, 0.0};
  std::array<double, 2> last_odom_vel_{0.0, 0.0};
  bool has_last_odom_vel_{false};
  InputVec u_hist_m2_{};
  InputVec u_hist_m1_{};
  std::size_t sgf_nominal_ticks_{0};
  bool has_prev_tick_time_{false};
  double prev_tick_time_s_{0.0};
  bool has_prev_tick_steady_{false};
  std::chrono::steady_clock::time_point prev_tick_steady_{};
  bool in_goal_yaw_align_{false};
  bool in_goal_bearing_align_{false};

  // Lagged 5-state Ackermann internal steering state estimator (zero heap alloc).
  double delta_act_est_{0.0};
  double last_delta_cmd_{0.0};
  double last_lag_time_s_{0.0};
  bool has_lag_time_s_{false};

  // Progress-based local stall tracker for Nav2 BT recovery handoff.
  bool has_progress_baseline_{false};
  bool reanchor_rem_s_{false};
  double best_rem_s_{std::numeric_limits<double>::infinity()};
  double best_yaw_err_{std::numeric_limits<double>::infinity()};
  double last_progress_time_s_{0.0};
  bool has_tracked_goal_{false};
  double tracked_goal_x_{0.0};
  double tracked_goal_y_{0.0};
  double tracked_goal_yaw_{0.0};

  // Fixed pre-allocated buffers (zero heap allocation in computeVelocityCommands).
  std::array<StateVec, kMaxPlanPoints> plan_buf_{};
  std::array<double, kMaxPlanPoints> plan_tan_yaw_{};
  std::array<double, kMaxPlanPoints> plan_s_{};
  std::array<double, kMaxPlanPoints> plan_kappa_{};
  std::array<double, kMaxPlanPoints> plan_v_{};
  std::array<double, kMaxPlanPoints> plan_w_{};
  std::array<double, kMaxPlanPoints> smooth_x_raw_{};
  std::array<double, kMaxPlanPoints> smooth_y_raw_{};
  std::array<double, kMaxPlanPoints> smooth_x_tmp_{};
  std::array<double, kMaxPlanPoints> smooth_y_tmp_{};
  geometry_msgs::msg::Pose goal_pose_msg_{};
  std::size_t plan_size_{0};
  mutable bool has_last_plan_s_{false};
  mutable double last_plan_s_{0.0};
  bool has_last_pose_stamp_{false};
  std::int32_t last_pose_sec_{0};
  std::uint32_t last_pose_nsec_{0};
  HorizonStates x_win_buf_{};
  HorizonInputs u_win_buf_{};
  std::array<SectorObstacle, kNumSectors> sectors_buf_{};
  CorridorA safe_A_buf_{};
  CorridorB safe_b_buf_{};
  std::array<CorridorAnchor, kNumSectors> corridor_hist_{};
  std::size_t corridor_hist_count_{0};
  struct StageCorridorNormal {
    double x{0.0};
    double y{0.0};
    double nx{0.0};
    double ny{0.0};
    double ref_x{0.0};
    double ref_y{0.0};
    bool held{false};
    bool active{false};
  };
  std::array<std::array<StageCorridorNormal, kNSafe>, kHorizon + 1> corridor_stage_normals_{};
  std::size_t corridor_normal_cross_count_{0};
  bool has_corridor_pose_{false};
  double last_corridor_pose_x_{0.0};
  double last_corridor_pose_y_{0.0};
  HealthState last_health_state_{HealthState::ODOM_TIMEOUT};
  int last_solver_status_{0};

  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr health_pub_{};
  mutable std_msgs::msg::String health_msg_{};
  HealthSnapshot last_health_snapshot_{};
  bool last_health_has_dt_{false};
  double last_health_dt_ms_{0.0};
  double last_health_total_ms_{0.0};
  std::uint64_t last_health_dyn_obs_rx_{0};
  std::size_t last_health_dyn_obs_active_{0};
  bool last_health_dyn_obs_stale_{false};
  mutable bool health_json_dirty_{false};
  bool has_published_health_{false};
  HealthState last_published_health_state_{HealthState::ODOM_TIMEOUT};
  std::array<char, 48> last_published_health_reason_{};
  std::size_t ticks_since_health_pub_{0};
  std::uint64_t health_publish_count_{0};
#if AUTOTUNEMPC_NAV2_HAS_DIAGNOSTICS
  rclcpp_lifecycle::LifecyclePublisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_{};
  diagnostic_msgs::msg::DiagnosticArray diag_msg_{};
#endif
  bool enable_online_terrain_adaptation_{false};
  std::string terrain_imu_topic_{"/imu/data"};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr terrain_imu_sub_{};
  std::atomic<double> imu_wz_{0.0};
  std::atomic<double> imu_az_{9.81};
  std::atomic<bool> has_imu_sample_{false};
  bool enable_tilt_guard_{false};
  std::string tilt_imu_topic_{""};
  double tilt_imu_timeout_s_{0.5};
  std::atomic<int> tilt_imu_fault_code_{0};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr tilt_imu_sub_{};
  std::atomic<double> tilt_ax_{0.0};
  std::atomic<double> tilt_ay_{0.0};
  std::atomic<double> tilt_az_{9.81};
  std::atomic<double> tilt_gx_{0.0};
  std::atomic<double> tilt_gy_{0.0};
  std::atomic<bool> has_tilt_imu_sample_{false};
  // 100 Hz callback-owned tilt filter state (single-producer on IMU callback; published lock-free via seqlock).
  double tilt_accel_lpf_tau_s_{0.25};
  double tilt_comp_tau_s_{0.50};
  double tilt_accel_norm_tol_mps2_{2.5};
  bool tilt_auto_clear_on_level_{false};
  std::array<char, kMaxFrameIdLen> tilt_imu_cached_frame_{};
  std::array<double, 9> tilt_imu_rot_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  std::array<double, 4> tilt_imu_rot_q_{0.0, 0.0, 0.0, 1.0};
  bool tilt_imu_rot_valid_{false};
  bool tilt_imu_rot_logged_{false};
  bool tilt_filt_init_{false};
  bool tilt_has_prev_t_{false};
  double tilt_prev_t_s_{0.0};
  std::array<double, 3> tilt_a_lpf_{0.0, 0.0, 9.81};
  double tilt_filt_roll_{0.0};
  double tilt_filt_pitch_{0.0};
  double tilt_g_ref_{9.81};
  double tilt_g_ref_sum_{0.0};
  int tilt_g_ref_count_{0};
  bool tilt_g_ref_locked_{false};
  // Lock-free seqlock + atomics consumed by 20 Hz computeVelocityCommandsInPlace().
  std::atomic<std::uint64_t> tilt_pub_seq_{0U};
  std::atomic<double> tilt_pub_roll_{0.0};
  std::atomic<double> tilt_pub_pitch_{0.0};
  std::atomic<double> tilt_pub_stamp_s_{0.0};
  std::atomic<double> tilt_g_ref_pub_{9.81};
  std::atomic<bool> has_filtered_tilt_{false};

  // Non-RT dynamic obstacle subscription + lock-free double-buffered seqlock handoff to 20 Hz RT loop.
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr dyn_obs_cloud_sub_{};
#if AUTOTUNEMPC_NAV2_HAS_COSTMAP_CONVERTER
  std::string dynamic_obstacle_array_topic_{""};
  rclcpp::Subscription<costmap_converter_msgs::msg::ObstacleArrayMsg>::SharedPtr dyn_obs_array_sub_{};
#endif
  std::array<DynamicObstacleSnapshot, 2> dyn_obs_buf_{};
  std::atomic<std::uint64_t> dyn_obs_seq_{0U};
  std::atomic<bool> dyn_obs_writing_{false};
  std::atomic<std::uint64_t> dyn_obs_rx_count_{0U};
  std::atomic<std::uint64_t> dyn_obs_rejected_frame_count_{0U};
  DynamicObstacleSnapshot dyn_obs_local_{};
  std::array<CbfObstacle, kMaxDynamicObstacles> active_dyn_obs_{};
  std::size_t active_dyn_obs_count_{0};
  std::uint64_t last_dyn_obs_rx_{0};
  std::size_t last_dyn_obs_active_{0};
  bool dyn_obs_stale_{false};

  // Zero-alloc real-time jitter telemetry (ring pre-allocated once in configure(), released in cleanup()).
  std::size_t jitter_ring_capacity_{kDefaultJitterRingCapacity};
  std::string jitter_log_csv_path_{};
  std::vector<JitterSample> jitter_ring_{};
  std::size_t jitter_head_{0};
  std::size_t jitter_count_{0};
  bool jitter_dirty_{false};
  bool has_jitter_prev_steady_{false};
  std::chrono::steady_clock::time_point jitter_prev_steady_{};
  double jitter_dt_sum_ms_{0.0};
  JitterSummary jitter_summary_{};

  // Optional PREEMPT_RT hardening (non-fatal degradation when unprivileged).
  bool enable_mlockall_{false};
  bool mlockall_active_{false};
  int rt_priority_{0};
  int rt_priority_applied_{0};
  bool rt_sched_active_{false};
  int rt_prio_last_err_{0};
  bool rt_worker_attempted_{false};
#if defined(__linux__)
  bool has_rt_prio_tid_{false};
  pthread_t rt_prio_tid_{};
#endif
};

}  // namespace autotunempc

#endif  // AUTOTUNEMPC_NAV2_MPC_NAV2_CONTROLLER_HPP_
