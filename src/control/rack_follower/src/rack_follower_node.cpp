// Copyright 2024 Drone New Method Project
// SPDX-License-Identifier: Apache-2.0

#include "rack_follower/rack_follower_node.hpp"

#include <sensor_msgs/point_cloud2_iterator.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace rack_follower
{

RackFollower::RackFollower(const rclcpp::NodeOptions & options)
: Node("rack_follower_node", options)
{
  // --- Declare parameters (all from YAML) ---
  target_distance_     = declare_parameter("target_distance", 0.8);
  base_target_distance_ = target_distance_;
  kp_                  = declare_parameter("kp", 0.5);
  kd_                  = declare_parameter("kd", 0.1);
  base_speed_          = declare_parameter("base_speed", 0.3);
  max_error_           = declare_parameter("max_error", 0.4);
  watchdog_timeout_ms_ = declare_parameter("watchdog_timeout_ms", 200);
  follow_left_         = declare_parameter("follow_left", true);
  filter_z_min_        = declare_parameter("filter_z_min", 0.3);
  filter_z_max_        = declare_parameter("filter_z_max", 3.5);
  filter_x_range_      = declare_parameter("filter_x_range", 2.0);
  min_lateral_dist_    = declare_parameter("min_lateral_dist", 0.40);
  wall_loss_hold_sec_        = declare_parameter("wall_loss_hold_sec", 1.0);
  forward_on_wall_loss_sec_  = declare_parameter("forward_on_wall_loss_sec", 0.0);
  allow_side_fallback_       = declare_parameter("allow_side_fallback", false);
  fallback_speed_scale_ = declare_parameter("fallback_speed_scale", 0.7);
  max_lateral_vel_     = declare_parameter("max_lateral_vel", 0.30);
  wall_jump_threshold_ = declare_parameter("wall_jump_threshold", 0.5);
  output_frame_id_     = declare_parameter("output_frame_id", std::string("base_link"));
  exit_detector_enabled_ = declare_parameter("exit_detector_enabled", true);
  exit_front_stop_distance_ = declare_parameter("exit_front_stop_distance", 1.5);
  exit_front_sector_half_width_ =
    declare_parameter("exit_front_sector_half_width", 0.65);
  exit_front_x_min_ = declare_parameter("exit_front_x_min", 0.12);
  exit_front_x_max_ = declare_parameter("exit_front_x_max", 25.0);

  // --- QoS profiles (from ros2_conventions.mdc) ---
  auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5))
    .best_effort()
    .durability_volatile();

  auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(10))
    .reliable()
    .durability_volatile();

  auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1))
    .reliable()
    .transient_local();

  // --- Publishers ---
  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(
    "/drone/control/rack_follower/cmd_vel", cmd_qos);

  status_pub_ = create_publisher<std_msgs::msg::String>(
    "/drone/control/rack_follower/status", status_qos);

  wall_dist_pub_ = create_publisher<std_msgs::msg::Float32>(
    "/drone/control/rack_follower/wall_distance", cmd_qos);

  lateral_error_pub_ = create_publisher<std_msgs::msg::Float32>(
    "/drone/control/rack_follower/lateral_error", cmd_qos);

  // --- Subscriber ---
  lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "/drone/perception/lidar/filtered", sensor_qos,
    [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      on_lidar(std::move(msg));
    });

  dist_adjust_sub_ = create_subscription<std_msgs::msg::Float32>(
    "/drone/perception/barcode/target_distance_adjust", cmd_qos,
    [this](std_msgs::msg::Float32::ConstSharedPtr msg) {
      on_distance_adjust(std::move(msg));
    });

  reset_dist_sub_ = create_subscription<std_msgs::msg::Bool>(
    "/drone/control/rack_follower/reset_distance", cmd_qos,
    [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
      on_reset_distance(std::move(msg));
    });

  // --- Watchdog timer: polls at 50 ms, triggers at watchdog_timeout_ms ---
  watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(50),
    std::bind(&RackFollower::on_watchdog, this));

  // --- Status publisher at 2 Hz ---
  status_timer_ = create_wall_timer(
    std::chrono::milliseconds(500),
    std::bind(&RackFollower::on_status_timer, this));

  // --- Parameter callback for on-the-fly tuning via ros2 param set ---
  param_cb_handle_ = add_on_set_parameters_callback(
    std::bind(&RackFollower::on_param_change, this, std::placeholders::_1));

  // Start in FAILED until first LiDAR message arrives
  prev_compute_time_ = now();
  last_valid_wall_time_ = prev_compute_time_;
  both_walls_lost_time_ = prev_compute_time_;

  RCLCPP_INFO(
    get_logger(),
    "RackFollower started — target=%.2fm  Kp=%.2f  Kd=%.2f  "
    "base_speed=%.2fm/s  follow_left=%s  watchdog=%dms  wall_loss_hold=%.2fs  "
    "forward_on_wall_loss=%.2fs  side_fallback=%s  fallback_speed_scale=%.2f  "
    "max_lat_vel=%.2f  wall_jump=%.2f  exit_det=%s stop@%.2fm sector|y|<%.2f",
    target_distance_, kp_, kd_, base_speed_,
    follow_left_ ? "true" : "false", watchdog_timeout_ms_, wall_loss_hold_sec_,
    forward_on_wall_loss_sec_,
    allow_side_fallback_ ? "true" : "false", fallback_speed_scale_,
    max_lateral_vel_, wall_jump_threshold_,
    exit_detector_enabled_ ? "on" : "off", exit_front_stop_distance_,
    exit_front_sector_half_width_);
}

// ============================================================
//  Parameter callback — update member variables on-the-fly
// ============================================================

rcl_interfaces::msg::SetParametersResult RackFollower::on_param_change(
  const std::vector<rclcpp::Parameter> & params)
{
  auto result = rcl_interfaces::msg::SetParametersResult();
  result.successful = true;

  for (const auto & p : params) {
    const auto & name = p.get_name();
    if (name == "kp") {
      kp_ = p.as_double();
    } else if (name == "kd") {
      kd_ = p.as_double();
    } else if (name == "base_speed") {
      base_speed_ = p.as_double();
    } else if (name == "target_distance") {
      target_distance_ = p.as_double();
      base_target_distance_ = target_distance_;
    } else if (name == "max_error") {
      max_error_ = p.as_double();
    } else if (name == "filter_z_min") {
      filter_z_min_ = p.as_double();
    } else if (name == "filter_z_max") {
      filter_z_max_ = p.as_double();
    } else if (name == "filter_x_range") {
      filter_x_range_ = p.as_double();
    } else if (name == "min_lateral_dist") {
      min_lateral_dist_ = p.as_double();
    } else if (name == "wall_loss_hold_sec") {
      wall_loss_hold_sec_ = std::max(0.0, p.as_double());
    } else if (name == "forward_on_wall_loss_sec") {
      forward_on_wall_loss_sec_ = std::max(0.0, p.as_double());
    } else if (name == "allow_side_fallback") {
      allow_side_fallback_ = p.as_bool();
    } else if (name == "fallback_speed_scale") {
      fallback_speed_scale_ = std::clamp(p.as_double(), 0.0, 1.0);
    } else if (name == "max_lateral_vel") {
      max_lateral_vel_ = std::max(0.01, p.as_double());
    } else if (name == "wall_jump_threshold") {
      wall_jump_threshold_ = std::max(0.05, p.as_double());
    } else if (name == "exit_detector_enabled") {
      exit_detector_enabled_ = p.as_bool();
    } else if (name == "exit_front_stop_distance") {
      exit_front_stop_distance_ = std::max(0.1, p.as_double());
    } else if (name == "exit_front_sector_half_width") {
      exit_front_sector_half_width_ = std::max(0.05, p.as_double());
    } else if (name == "exit_front_x_min") {
      exit_front_x_min_ = std::max(0.0, p.as_double());
    } else if (name == "exit_front_x_max") {
      exit_front_x_max_ = std::max(0.1, p.as_double());
    }
  }

  RCLCPP_INFO(
    get_logger(),
    "Params updated — Kp=%.2f  Kd=%.2f  base_speed=%.2f  target=%.2f  "
    "min_lateral=%.2f  wall_loss_hold=%.2f  side_fallback=%s  "
    "fallback_speed_scale=%.2f  max_lat_vel=%.2f  wall_jump=%.2f",
    kp_, kd_, base_speed_, target_distance_, min_lateral_dist_, wall_loss_hold_sec_,
    allow_side_fallback_ ? "true" : "false", fallback_speed_scale_,
    max_lateral_vel_, wall_jump_threshold_);

  return result;
}

// ============================================================
//  Callbacks — dispatch only (project rule: no business logic)
// ============================================================

void RackFollower::on_lidar(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  lidar_alive_ = true;
  compute_control(*msg);
}

void RackFollower::on_distance_adjust(std_msgs::msg::Float32::ConstSharedPtr msg)
{
  target_distance_ += msg->data;
  target_distance_ = std::clamp(target_distance_, 0.4, 1.4);
  RCLCPP_INFO(this->get_logger(), "target_distance adjusted to %.2f m", target_distance_);
}

void RackFollower::on_reset_distance(std_msgs::msg::Bool::ConstSharedPtr msg)
{
  if (msg->data) {
    target_distance_ = base_target_distance_;
    RCLCPP_INFO(this->get_logger(), "target_distance reset to %.2f m", target_distance_);
  }
}

void RackFollower::on_watchdog()
{
  if (!lidar_alive_) {
    publish_zero_velocity();
    return;
  }

  const auto elapsed = now() - prev_compute_time_;
  const auto elapsed_ms =
    std::chrono::duration_cast<std::chrono::milliseconds>(
      elapsed.to_chrono<std::chrono::nanoseconds>()).count();

  if (elapsed_ms > watchdog_timeout_ms_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Watchdog: no LiDAR data for %ldms — zero velocity", elapsed_ms);
    lidar_alive_ = false;
    current_status_ = Status::FAILED;
    has_prev_error_ = false;
    publish_zero_velocity();
  }
}

void RackFollower::on_status_timer()
{
  auto msg = std_msgs::msg::String();
  msg.data = status_string();
  status_pub_->publish(msg);
}

// ============================================================
//  Core PD controller  (Section 5.1 algorithm)
// ============================================================

void RackFollower::compute_control(
  const sensor_msgs::msg::PointCloud2 & cloud)
{
  const auto current_time = now();

  // End-of-corridor / exit: stop before end wall when forward-only dead-reckoning
  // would otherwise drive into the frontal obstacle (LiDAR +X sector, base_link).
  if (exit_detector_enabled_) {
    const double fwd_clear = min_forward_obstacle_range(cloud);
    if (std::isfinite(fwd_clear) && fwd_clear < exit_front_stop_distance_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Exit detector: forward obstacle at %.2f m (< %.2f m) — holding position",
        fwd_clear, exit_front_stop_distance_);
      auto dist_msg = std_msgs::msg::Float32();
      dist_msg.data = std::numeric_limits<float>::infinity();
      wall_dist_pub_->publish(dist_msg);
      auto error_msg = std_msgs::msg::Float32();
      error_msg.data = std::numeric_limits<float>::quiet_NaN();
      lateral_error_pub_->publish(error_msg);
      prev_compute_time_ = current_time;
      current_status_ = Status::DEGRADED;
      publish_zero_velocity();
      return;
    }
  }

  const auto measurement = extract_wall_measurement(cloud);
  double measured = measurement ? measurement->distance :
    std::numeric_limits<double>::infinity();
  const bool is_primary = measurement && !measurement->used_fallback;

  // Spike detection: reject jumps larger than wall_jump_threshold_ on primary wall.
  // Treat them as wall loss so the hold/fallback logic handles it gracefully.
  if (std::isfinite(measured) && is_primary &&
      std::isfinite(prev_wall_distance_) &&
      std::abs(measured - prev_wall_distance_) > wall_jump_threshold_)
  {
    RCLCPP_WARN(
      get_logger(),
      "Wall-distance spike rejected: %.3f -> %.3f (delta %.3f > threshold %.3f)",
      prev_wall_distance_, measured,
      std::abs(measured - prev_wall_distance_), wall_jump_threshold_);
    measured = std::numeric_limits<double>::infinity();
  }

  if (std::isfinite(measured) && is_primary) {
    prev_wall_distance_ = measured;
  }

  // Publish measured distance for downstream (scan_policy_fsm)
  auto dist_msg = std_msgs::msg::Float32();
  dist_msg.data = static_cast<float>(measured);
  wall_dist_pub_->publish(dist_msg);

  if (!std::isfinite(measured)) {
    auto error_msg = std_msgs::msg::Float32();
    const double wall_loss_dt = has_valid_wall_ ?
      (current_time - last_valid_wall_time_).seconds() :
      std::numeric_limits<double>::infinity();

    // Phase 1: hold — taper speed while preserving last lateral correction.
    if (has_valid_wall_ && wall_loss_hold_sec_ > 0.0 &&
        wall_loss_dt < wall_loss_hold_sec_)
    {
      const double hold_ratio = std::clamp(
        1.0 - wall_loss_dt / wall_loss_hold_sec_, 0.0, 1.0);
      const double held_error = prev_error_;
      const double abs_error = std::abs(held_error);
      const double vx = compute_forward_speed(abs_error) * hold_ratio;
      const double vy = compute_lateral_velocity(held_error, 0.0, follow_left_);

      error_msg.data = static_cast<float>(held_error);
      lateral_error_pub_->publish(error_msg);

      prev_compute_time_ = current_time;
      has_prev_error_ = true;
      current_status_ = Status::DEGRADED;

      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "Wall lost for %.2fs (hold phase) — tapering vx=%.2f m/s",
        wall_loss_dt, vx);
      publish_cmd_vel(vx, vy);
      return;
    }

    // Phase 2: forward-only dead-reckoning — drive straight until wall reappears
    // or forward_on_wall_loss_sec expires. Timer starts ONLY when all walls are
    // fully gone (not during fallback mode). vy=0 to avoid drifting into rack.
    if (has_valid_wall_ && forward_on_wall_loss_sec_ > 0.0) {
      if (!both_walls_lost_) {
        both_walls_lost_ = true;
        both_walls_lost_time_ = current_time;
      }
      const double dead_reckoning_dt = (current_time - both_walls_lost_time_).seconds();
      if (dead_reckoning_dt < forward_on_wall_loss_sec_) {
        const double vx = base_speed_ * fallback_speed_scale_;
        error_msg.data = std::numeric_limits<float>::quiet_NaN();
        lateral_error_pub_->publish(error_msg);

        prev_compute_time_ = current_time;
        current_status_ = Status::DEGRADED;

        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "All walls lost for %.2fs (forward-only phase) — vx=%.2f m/s, vy=0",
          dead_reckoning_dt, vx);
        publish_cmd_vel(vx, 0.0);
        return;
      }
    }

    error_msg.data = std::numeric_limits<float>::quiet_NaN();
    lateral_error_pub_->publish(error_msg);

    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "No valid wall points — publishing zero velocity");
    current_status_ = Status::FAILED;
    has_prev_error_ = false;
    publish_zero_velocity();
    return;
  }

  double control_error = target_distance_ - measured;
  double derror_dt = 0.0;
  bool active_follow_left = measurement->follow_left;
  double vx = 0.0;
  double vy = 0.0;

  if (measurement->used_fallback && has_prev_error_) {
    control_error = prev_error_;
    active_follow_left = follow_left_;
    const double abs_error = std::abs(control_error);
    vx = std::min(base_speed_ * fallback_speed_scale_, compute_forward_speed(abs_error));
    vy = compute_lateral_velocity(control_error, 0.0, active_follow_left);
    prev_compute_time_ = current_time;
  } else {
    if (has_prev_error_) {
      const double dt = (current_time - prev_compute_time_).seconds();
      if (dt > 1e-6) {
        derror_dt = (control_error - prev_error_) / dt;
      }
    }
    const double abs_error = std::abs(control_error);
    vy = compute_lateral_velocity(control_error, derror_dt, active_follow_left);
    vx = compute_forward_speed(abs_error);
    prev_error_ = control_error;
    prev_compute_time_ = current_time;
    has_prev_error_ = true;
  }

  auto error_msg = std_msgs::msg::Float32();
  error_msg.data = static_cast<float>(control_error);
  lateral_error_pub_->publish(error_msg);
  if (!measurement->used_fallback) {
    last_valid_wall_time_ = current_time;
  }
  has_valid_wall_ = true;
  both_walls_lost_ = false;

  publish_cmd_vel(vx, vy);

  // Update status
  if (measurement->used_fallback) {
    current_status_ = Status::DEGRADED;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "Primary wall lost — using %s-side fallback",
      measurement->follow_left ? "left" : "right");
  } else if (std::abs(control_error) < max_error_ * 0.5) {
    current_status_ = Status::OK;
  } else {
    current_status_ = Status::DEGRADED;
  }
}

// ============================================================
//  Forward sector — minimum range ahead (+X), for exit / end-wall stop
// ============================================================

double RackFollower::min_forward_obstacle_range(
  const sensor_msgs::msg::PointCloud2 & cloud) const
{
  const size_t num_points = cloud.width * cloud.height;
  if (num_points == 0) {
    return std::numeric_limits<double>::infinity();
  }

  if (!cloud_has_field(cloud, "x") ||
      !cloud_has_field(cloud, "y") ||
      !cloud_has_field(cloud, "z"))
  {
    return std::numeric_limits<double>::infinity();
  }

  int x_off = -1, y_off = -1, z_off = -1;
  for (const auto & f : cloud.fields) {
    if (f.name == "x") { x_off = static_cast<int>(f.offset); }
    if (f.name == "y") { y_off = static_cast<int>(f.offset); }
    if (f.name == "z") { z_off = static_cast<int>(f.offset); }
  }

  double min_r2 = std::numeric_limits<double>::infinity();
  const uint32_t step = cloud.point_step;

  for (size_t i = 0; i < num_points; ++i) {
    const uint8_t * ptr = &cloud.data[i * step];
    float x, y, z;
    std::memcpy(&x, ptr + x_off, sizeof(float));
    std::memcpy(&y, ptr + y_off, sizeof(float));
    std::memcpy(&z, ptr + z_off, sizeof(float));

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }

    if (z < filter_z_min_ || z > filter_z_max_) { continue; }
    if (x < static_cast<float>(exit_front_x_min_) ||
        x > static_cast<float>(exit_front_x_max_))
    {
      continue;
    }
    if (std::abs(static_cast<double>(y)) > exit_front_sector_half_width_) {
      continue;
    }

    const double r2 = static_cast<double>(x) * static_cast<double>(x) +
      static_cast<double>(y) * static_cast<double>(y);
    if (r2 < min_r2) {
      min_r2 = r2;
    }
  }

  if (!std::isfinite(min_r2)) {
    return std::numeric_limits<double>::infinity();
  }
  return std::sqrt(min_r2);
}

// ============================================================
//  PointCloud processing — extract minimum lateral distance
// ============================================================

std::optional<RackFollower::WallMeasurement> RackFollower::extract_wall_measurement(
  const sensor_msgs::msg::PointCloud2 & cloud)
{
  const size_t num_points = cloud.width * cloud.height;
  if (num_points == 0) {
    return std::nullopt;
  }

  if (!cloud_has_field(cloud, "x") ||
      !cloud_has_field(cloud, "y") ||
      !cloud_has_field(cloud, "z"))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "PointCloud2 missing x/y/z fields");
    return std::nullopt;
  }

  int x_off = -1, y_off = -1, z_off = -1;
  for (const auto & f : cloud.fields) {
    if (f.name == "x") { x_off = static_cast<int>(f.offset); }
    if (f.name == "y") { y_off = static_cast<int>(f.offset); }
    if (f.name == "z") { z_off = static_cast<int>(f.offset); }
  }

  std::vector<double> preferred_laterals;
  std::vector<double> fallback_laterals;
  preferred_laterals.reserve(num_points / 4);
  fallback_laterals.reserve(num_points / 4);
  const uint32_t step = cloud.point_step;

  for (size_t i = 0; i < num_points; ++i) {
    const uint8_t * ptr = &cloud.data[i * step];
    float x, y, z;
    std::memcpy(&x, ptr + x_off, sizeof(float));
    std::memcpy(&y, ptr + y_off, sizeof(float));
    std::memcpy(&z, ptr + z_off, sizeof(float));

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }

    if (z < filter_z_min_ || z > filter_z_max_) { continue; }
    if (std::abs(x) > filter_x_range_) { continue; }

    if (y > 0.0f) {
      const double lateral = static_cast<double>(y);
      if (lateral >= min_lateral_dist_) {
        if (follow_left_) {
          preferred_laterals.push_back(lateral);
        } else {
          fallback_laterals.push_back(lateral);
        }
      }
    } else if (y < 0.0f) {
      const double lateral = static_cast<double>(-y);
      if (lateral >= min_lateral_dist_) {
        if (follow_left_) {
          fallback_laterals.push_back(lateral);
        } else {
          preferred_laterals.push_back(lateral);
        }
      }
    }
  }

  auto percentile_distance = [](std::vector<double> laterals) -> std::optional<double> {
    if (laterals.empty()) {
      return std::nullopt;
    }

    std::sort(laterals.begin(), laterals.end());
    const size_t idx = laterals.size() / 10;
    return laterals[idx];
  };

  if (const auto preferred = percentile_distance(std::move(preferred_laterals))) {
    return WallMeasurement{*preferred, follow_left_, false};
  }

  if (allow_side_fallback_) {
    if (const auto fallback = percentile_distance(std::move(fallback_laterals))) {
      return WallMeasurement{*fallback, !follow_left_, true};
    }
  }

  return std::nullopt;
}

// ============================================================
//  Helpers
// ============================================================

double RackFollower::compute_forward_speed(double abs_error) const
{
  if (max_error_ <= 1e-6) {
    return 0.0;
  }

  return std::clamp(
    base_speed_ * (1.0 - abs_error / max_error_), 0.0, base_speed_);
}

double RackFollower::compute_lateral_velocity(double error, double derror_dt, bool follow_left) const
{
  const double lateral_correction = kp_ * error + kd_ * derror_dt;

  // Sign convention: positive error = too close to wall
  //   Left  wall (Y>0): push away = negative Y → negate
  //   Right wall (Y<0): push away = positive Y → keep
  return follow_left ? -lateral_correction : lateral_correction;
}

void RackFollower::publish_cmd_vel(double vx, double vy)
{
  geometry_msgs::msg::Twist msg;
  msg.linear.x  = vx;
  msg.linear.y  = std::clamp(vy, -max_lateral_vel_, max_lateral_vel_);
  msg.linear.z  = 0.0;
  msg.angular.x = 0.0;
  msg.angular.y = 0.0;
  msg.angular.z = 0.0;
  cmd_vel_pub_->publish(msg);
}

void RackFollower::publish_zero_velocity()
{
  publish_cmd_vel(0.0, 0.0);
}

const char * RackFollower::status_string() const
{
  switch (current_status_) {
    case Status::OK:       return "OK";
    case Status::DEGRADED: return "DEGRADED";
    case Status::FAILED:   return "FAILED";
    default:               return "FAILED";
  }
}

bool RackFollower::cloud_has_field(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & name)
{
  for (const auto & f : cloud.fields) {
    if (f.name == name) { return true; }
  }
  return false;
}

}  // namespace rack_follower

// ============================================================
//  main
// ============================================================

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rack_follower::RackFollower>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
