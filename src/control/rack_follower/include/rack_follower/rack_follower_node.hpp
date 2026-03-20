// Copyright 2024 Drone New Method Project
// SPDX-License-Identifier: Apache-2.0

#ifndef RACK_FOLLOWER__RACK_FOLLOWER_NODE_HPP_
#define RACK_FOLLOWER__RACK_FOLLOWER_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>

#include <limits>
#include <optional>
#include <string>

namespace rack_follower
{

class RackFollower : public rclcpp::Node
{
public:
  explicit RackFollower(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct WallMeasurement
  {
    double distance{0.0};
    bool follow_left{true};
    bool used_fallback{false};
  };

  // Callbacks — dispatch only, no business logic (project rule)
  void on_lidar(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void on_distance_adjust(std_msgs::msg::Float32::ConstSharedPtr msg);
  void on_reset_distance(std_msgs::msg::Bool::ConstSharedPtr msg);
  void on_watchdog();
  void on_status_timer();

  // Parameter callback for on-the-fly tuning
  rcl_interfaces::msg::SetParametersResult on_param_change(
    const std::vector<rclcpp::Parameter> & params);

  // Core logic
  void compute_control(const sensor_msgs::msg::PointCloud2 & cloud);
  std::optional<WallMeasurement> extract_wall_measurement(
    const sensor_msgs::msg::PointCloud2 & cloud);
  /** Minimum range in the forward (+X) sector; infinity if no points (base_link). */
  double min_forward_obstacle_range(const sensor_msgs::msg::PointCloud2 & cloud) const;
  double compute_forward_speed(double abs_error) const;
  double compute_lateral_velocity(double error, double derror_dt, bool follow_left) const;

  // Helpers
  void publish_cmd_vel(double vx, double vy);
  void publish_zero_velocity();
  const char * status_string() const;
  static bool cloud_has_field(
    const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name);

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr wall_dist_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr lateral_error_pub_;

  // Subscriber
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr dist_adjust_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_dist_sub_;

  // Timers
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  // --- Parameters (all from YAML, no magic numbers) ---
  double target_distance_;
  double base_target_distance_;
  double kp_;
  double kd_;
  double base_speed_;
  double max_error_;
  int    watchdog_timeout_ms_;
  bool   follow_left_;
  double filter_z_min_;
  double filter_z_max_;
  double filter_x_range_;
  double min_lateral_dist_;
  double wall_loss_hold_sec_;
  double forward_on_wall_loss_sec_;
  bool allow_side_fallback_;
  double fallback_speed_scale_;
  double max_lateral_vel_;
  double wall_jump_threshold_;
  std::string output_frame_id_;
  bool exit_detector_enabled_{true};  // defaults; YAML overrides
  double exit_front_stop_distance_{1.5};
  double exit_front_sector_half_width_{0.65};
  double exit_front_x_min_{0.12};
  double exit_front_x_max_{25.0};

  // Parameter callback handle
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // --- Runtime state ---
  double prev_error_{0.0};
  double prev_wall_distance_{std::numeric_limits<double>::quiet_NaN()};
  rclcpp::Time prev_compute_time_;
  rclcpp::Time last_valid_wall_time_;
  rclcpp::Time both_walls_lost_time_;
  bool   has_prev_error_{false};
  bool   has_valid_wall_{false};
  bool   both_walls_lost_{false};
  bool   lidar_alive_{false};

  enum class Status : uint8_t { OK, DEGRADED, FAILED };
  Status current_status_{Status::FAILED};
};

}  // namespace rack_follower

#endif  // RACK_FOLLOWER__RACK_FOLLOWER_NODE_HPP_
