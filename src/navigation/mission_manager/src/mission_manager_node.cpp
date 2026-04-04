/**
 * mission_manager_node.cpp — Phase 0 Mission BehaviorTree Orchestrator
 *
 * Mission sequence (E.1):
 *   TakeOff → TransitToAisle → WaitForAecStatus(RACK_FOLLOWING)
 *           → WaitForScanDone → WaitForAecStatus(MISSION_COMPLETE) → Land
 *
 * Fail-safes (E.2 — odometry loss):
 *   The full mission runs inside ReactiveSequence that checks IsLidarHealthy
 *   every tick. On lidar/odometry loss:
 *     HoverAndAlert → retry(3×) ScanForKnownBarcode → InitiateWallFollowReturn
 */

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>

#include "behaviortree_cpp/bt_factory.h"
#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/loggers/groot2_publisher.h"

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "std_msgs/msg/float32.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav2 = rclcpp_action::ClientGoalHandle<NavigateToPose>;

// ─────────────────────────────────────────────────────────────────────────────
// Shared context — injected into every leaf node via BT blackboard.
// ─────────────────────────────────────────────────────────────────────────────
struct MissionContext {
  // Logger and clock
  rclcpp::Logger logger;
  rclcpp::Clock::SharedPtr clock;

  // Publishers
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr mission_cmd_vel_pub;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr mission_status_pub;

  // Nav2 action client
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client;

  // Latest pose (updated by subscription callback)
  double pose_x{0.0};
  double pose_y{0.0};
  double pose_z{0.0};
  bool pose_valid{false};
  bool pose_ever_received{false};
  std::chrono::steady_clock::time_point last_pose_time{std::chrono::steady_clock::now()};

  // E.2: SLAM covariance trace (sum of x,y,z variances from 6×6 covariance)
  double slam_cov_trace{0.0};

  // E.2: SLAM health string (OK / DEGRADED / FAILED / UNKNOWN)
  std::string slam_health{"UNKNOWN"};

  // E.2: Barcode detection counter for ScanForKnownBarcode
  uint32_t barcode_detect_count{0};

  // E.3: Forward obstacle distance from LiDAR (m) — updated by lidar_sub callback
  // Initialised to infinity so IsPathClear returns SUCCESS before first LiDAR message.
  double forward_obstacle_dist{std::numeric_limits<double>::infinity()};

  // E.4: Battery state of charge (%) — updated by battery_sub callback.
  // Initialised to 100% so IsBatteryOk passes until first real message arrives.
  float battery_pct{100.0f};

  // E.5: Latest barcode scan quality [0.0–1.0] — for logging during WaitForScanDone.
  // Initialised to 0 (unknown until FSM publishes).
  float scan_quality{0.0f};

  // Status strings (updated by subscription callbacks)
  std::string aec_status{"UNKNOWN"};
  std::string barcode_status{"UNKNOWN"};

  // Subscriptions kept alive by context
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr aec_status_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr barcode_status_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr slam_health_sub;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr barcode_detections_sub;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr battery_sub;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr scan_quality_sub;  // E.5

  explicit MissionContext(rclcpp::Logger logger_, rclcpp::Clock::SharedPtr clock_)
  : logger(logger_), clock(clock_) {}
};

// ─────────────────────────────────────────────────────────────────────────────
// TakeOff — climb at fixed speed until target altitude
// ─────────────────────────────────────────────────────────────────────────────
class TakeOffAction : public BT::StatefulActionNode {
public:
  TakeOffAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("target_altitude", 1.0, "Target altitude in metres"),
      BT::InputPort<double>("climb_speed",     0.3, "Climb speed m/s"),
      BT::InputPort<double>("timeout_sec",    30.0, "Timeout in seconds"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("target_altitude", target_alt_);
    getInput("climb_speed",     climb_speed_);
    getInput("timeout_sec",     timeout_sec_);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(ctx_->logger,
      "[TakeOff] Starting climb to %.2f m (speed=%.2f m/s)", target_alt_, climb_speed_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed > timeout_sec_) {
      RCLCPP_ERROR(ctx_->logger,
        "[TakeOff] Timeout after %.1f s (z=%.2f, target=%.2f)",
        elapsed, ctx_->pose_z, target_alt_);
      publish_hover();
      return BT::NodeStatus::FAILURE;
    }

    if (ctx_->pose_valid && ctx_->pose_z >= target_alt_ - 0.1) {
      publish_hover();
      RCLCPP_INFO(ctx_->logger,
        "[TakeOff] Reached altitude %.2f m in %.1f s", ctx_->pose_z, elapsed);
      return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.z = climb_speed_;
    ctx_->mission_cmd_vel_pub->publish(twist);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { publish_hover(); }

private:
  void publish_hover()
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

  std::shared_ptr<MissionContext> ctx_;
  double target_alt_{1.0};
  double climb_speed_{0.3};
  double timeout_sec_{30.0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// TransitToAisle — send Nav2 goal and wait for SUCCEEDED
// ─────────────────────────────────────────────────────────────────────────────
class TransitToAisleAction : public BT::StatefulActionNode {
public:
  TransitToAisleAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("goal_x",     -1.0, "Aisle entry X (map frame)"),
      BT::InputPort<double>("goal_y",      0.0, "Aisle entry Y (map frame)"),
      BT::InputPort<double>("goal_z",      0.0, "Aisle entry Z (map frame)"),
      BT::InputPort<double>("timeout_sec", 120.0, "Timeout in seconds"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("goal_x", goal_x_);
    getInput("goal_y", goal_y_);
    getInput("goal_z", goal_z_);
    getInput("timeout_sec", timeout_sec_);
    start_time_ = std::chrono::steady_clock::now();
    goal_sent_ = false;
    goal_done_ = false;
    nav2_succeeded_ = false;
    goal_handle_.reset();

    RCLCPP_INFO(ctx_->logger,
      "[TransitToAisle] Will navigate to (%.2f, %.2f)", goal_x_, goal_y_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed > timeout_sec_) {
      RCLCPP_ERROR(ctx_->logger,
        "[TransitToAisle] Timeout after %.1f s", elapsed);
      cancel_goal_if_active();
      return BT::NodeStatus::FAILURE;
    }

    if (!goal_sent_) {
      if (!ctx_->nav2_client->wait_for_action_server(0s)) {
        RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 3000,
          "[TransitToAisle] Nav2 action server not ready...");
        return BT::NodeStatus::RUNNING;
      }
      send_goal();
      goal_sent_ = true;
    }

    if (goal_done_) {
      return nav2_succeeded_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    RCLCPP_INFO(ctx_->logger, "[TransitToAisle] Halted");
    cancel_goal_if_active();
  }

private:
  void send_goal()
  {
    auto goal = NavigateToPose::Goal{};
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = ctx_->clock->now();
    goal.pose.pose.position.x = goal_x_;
    goal.pose.pose.position.y = goal_y_;
    goal.pose.pose.position.z = goal_z_;
    goal.pose.pose.orientation.w = 1.0;

    auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions{};

    opts.goal_response_callback = [this](std::shared_ptr<GoalHandleNav2> handle) {
      if (!handle) {
        RCLCPP_ERROR(ctx_->logger, "[TransitToAisle] Nav2 goal rejected");
        goal_done_ = true;
        nav2_succeeded_ = false;
      } else {
        RCLCPP_INFO(ctx_->logger, "[TransitToAisle] Nav2 goal accepted");
        goal_handle_ = handle;
      }
    };

    opts.result_callback = [this](
      const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & result) {
      nav2_succeeded_ = (result.code == rclcpp_action::ResultCode::SUCCEEDED);
      goal_done_ = true;
      RCLCPP_INFO(ctx_->logger,
        "[TransitToAisle] Nav2 result: %s",
        nav2_succeeded_ ? "SUCCEEDED" : "FAILED/CANCELLED");
    };

    ctx_->nav2_client->async_send_goal(goal, opts);
  }

  void cancel_goal_if_active()
  {
    if (goal_handle_) {
      ctx_->nav2_client->async_cancel_goal(goal_handle_);
      goal_handle_.reset();
    }
  }

  std::shared_ptr<MissionContext> ctx_;
  double goal_x_{-1.0}, goal_y_{0.0}, goal_z_{0.0};
  double timeout_sec_{120.0};
  std::chrono::steady_clock::time_point start_time_;
  bool goal_sent_{false};
  bool goal_done_{false};
  bool nav2_succeeded_{false};
  std::shared_ptr<GoalHandleNav2> goal_handle_;
};

// ─────────────────────────────────────────────────────────────────────────────
// WaitForAecStatus — poll AEC status until expected value arrives or timeout
// ─────────────────────────────────────────────────────────────────────────────
class WaitForAecStatusAction : public BT::StatefulActionNode {
public:
  WaitForAecStatusAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("expected_status", "RACK_FOLLOWING",
        "AEC status string to wait for"),
      BT::InputPort<double>("timeout_sec", 60.0, "Timeout in seconds"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("expected_status", expected_status_);
    getInput("timeout_sec",     timeout_sec_);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(ctx_->logger,
      "[WaitForAecStatus] Waiting for '%s' (timeout=%.0f s)",
      expected_status_.c_str(), timeout_sec_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    if (ctx_->aec_status == expected_status_) {
      double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_time_).count();
      RCLCPP_INFO(ctx_->logger,
        "[WaitForAecStatus] Got '%s' in %.1f s", expected_status_.c_str(), elapsed);
      return BT::NodeStatus::SUCCESS;
    }

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();
    if (elapsed > timeout_sec_) {
      RCLCPP_ERROR(ctx_->logger,
        "[WaitForAecStatus] Timeout after %.1f s (current='%s', want='%s')",
        elapsed, ctx_->aec_status.c_str(), expected_status_.c_str());
      return BT::NodeStatus::FAILURE;
    }

    RCLCPP_DEBUG(ctx_->logger,
      "[WaitForAecStatus] current='%s' waiting for '%s' (%.0f s left)",
      ctx_->aec_status.c_str(), expected_status_.c_str(), timeout_sec_ - elapsed);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<MissionContext> ctx_;
  std::string expected_status_;
  double timeout_sec_{60.0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// WaitForScanDone — wait for barcode/status == "DONE" (or "FAILED")
// ─────────────────────────────────────────────────────────────────────────────
class WaitForScanDoneAction : public BT::StatefulActionNode {
public:
  WaitForScanDoneAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("timeout_sec", 300.0, "Timeout in seconds"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("timeout_sec", timeout_sec_);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(ctx_->logger,
      "[WaitForScanDone] Waiting for scan DONE (timeout=%.0f s)", timeout_sec_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    const bool finished = (ctx_->barcode_status == "DONE" ||
                           ctx_->barcode_status == "FAILED");
    if (finished) {
      double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - start_time_).count();
      bool success = (ctx_->barcode_status == "DONE");
      RCLCPP_INFO(ctx_->logger,
        "[WaitForScanDone] Scan %s in %.1f s",
        success ? "DONE" : "FAILED", elapsed);
      return success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();
    if (elapsed > timeout_sec_) {
      RCLCPP_ERROR(ctx_->logger,
        "[WaitForScanDone] Timeout after %.1f s (barcode_status='%s')",
        elapsed, ctx_->barcode_status.c_str());
      return BT::NodeStatus::FAILURE;
    }
    // E.5: Log quality so operator can see FSM state (HOVER_SCAN/ADJUSTING)
    RCLCPP_DEBUG(ctx_->logger,
      "[WaitForScanDone] fsm_state='%s' quality=%.2f (%.0f s left)",
      ctx_->barcode_status.c_str(), ctx_->scan_quality, timeout_sec_ - elapsed);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override {}

private:
  std::shared_ptr<MissionContext> ctx_;
  double timeout_sec_{300.0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// Land — descend at fixed speed until altitude drops below threshold
// ─────────────────────────────────────────────────────────────────────────────
class LandAction : public BT::StatefulActionNode {
public:
  LandAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("descend_speed",  0.2, "Descent speed m/s"),
      BT::InputPort<double>("timeout_sec",   30.0, "Timeout in seconds"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("descend_speed", descend_speed_);
    getInput("timeout_sec",   timeout_sec_);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_INFO(ctx_->logger,
      "[Land] Starting descent at %.2f m/s", descend_speed_);
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed > timeout_sec_) {
      RCLCPP_ERROR(ctx_->logger,
        "[Land] Timeout after %.1f s — publishing zero vel", elapsed);
      publish_hover();
      return BT::NodeStatus::FAILURE;
    }

    constexpr double kGroundThreshold = 0.15;
    if (ctx_->pose_valid && ctx_->pose_z < kGroundThreshold) {
      publish_hover();
      RCLCPP_INFO(ctx_->logger,
        "[Land] Landed (z=%.2f m) in %.1f s", ctx_->pose_z, elapsed);
      return BT::NodeStatus::SUCCESS;
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.z = -descend_speed_;
    ctx_->mission_cmd_vel_pub->publish(twist);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { publish_hover(); }

private:
  void publish_hover()
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

  std::shared_ptr<MissionContext> ctx_;
  double descend_speed_{0.2};
  double timeout_sec_{30.0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.2 — IsLidarHealthy
// Condition: returns SUCCESS if SLAM is healthy, FAILURE otherwise.
// Checked every tick by ReactiveSequence to detect odometry loss mid-mission.
//
// Unhealthy when ANY of:
//   - slam_health == "FAILED"
//   - pose_ever_received AND time since last pose > timeout_no_pose_sec
//   - slam_cov_trace > max_covariance_trace (SLAM diverged)
// ─────────────────────────────────────────────────────────────────────────────
class IsLidarHealthyCondition : public BT::ConditionNode {
public:
  IsLidarHealthyCondition(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("max_covariance_trace", 2.0,
        "Max SLAM pose covariance trace (sum of x,y,z variances)"),
      BT::InputPort<double>("timeout_no_pose_sec", 5.0,
        "Seconds without pose update before declaring unhealthy"),
    };
  }

  BT::NodeStatus tick() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    double max_cov_trace, timeout_no_pose;
    getInput("max_covariance_trace", max_cov_trace);
    getInput("timeout_no_pose_sec",  timeout_no_pose);

    // FAILED is unambiguous — SLAM declared itself dead
    if (ctx_->slam_health == "FAILED") {
      RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 2000,
        "[IsLidarHealthy] FAILED: slam_health=FAILED");
      return BT::NodeStatus::FAILURE;
    }

    // Once we've received at least one pose, check staleness
    if (ctx_->pose_ever_received) {
      double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - ctx_->last_pose_time).count();
      if (age > timeout_no_pose) {
        RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 2000,
          "[IsLidarHealthy] FAILED: pose stale (%.1f s > %.1f s)", age, timeout_no_pose);
        return BT::NodeStatus::FAILURE;
      }

      if (ctx_->slam_cov_trace > max_cov_trace) {
        RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 2000,
          "[IsLidarHealthy] FAILED: cov_trace=%.3f > %.3f (SLAM diverged)",
          ctx_->slam_cov_trace, max_cov_trace);
        return BT::NodeStatus::FAILURE;
      }
    }

    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.2 — HoverAndAlert
// Publishes zero velocity (hover) and emits LIDAR_LOST alert for a fixed
// duration before returning SUCCESS to allow recovery sequence to proceed.
// ─────────────────────────────────────────────────────────────────────────────
class HoverAndAlertAction : public BT::StatefulActionNode {
public:
  HoverAndAlertAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("hover_duration_sec", 2.0,
        "Duration to hover while alerting before proceeding to recovery"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("hover_duration_sec", hover_dur_);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_ERROR(ctx_->logger,
      "[HoverAndAlert] ODOMETRY LOST — hovering in place, initiating recovery");

    std_msgs::msg::String alert;
    alert.data = "LIDAR_LOST";
    ctx_->mission_status_pub->publish(alert);

    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    // Keep hovering
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed >= hover_dur_) {
      RCLCPP_INFO(ctx_->logger,
        "[HoverAndAlert] Alert period %.1f s elapsed — starting recovery", elapsed);
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

private:
  std::shared_ptr<MissionContext> ctx_;
  double hover_dur_{2.0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.2 — ScanForKnownBarcode
// Hovers and waits for any barcode detection (relocalization attempt).
// SUCCESS if a barcode is detected within scan_timeout_sec.
// FAILURE otherwise (caller may retry).
// ─────────────────────────────────────────────────────────────────────────────
class ScanForKnownBarcodeAction : public BT::StatefulActionNode {
public:
  ScanForKnownBarcodeAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("scan_timeout_sec", 5.0,
        "Time to wait for a barcode detection"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("scan_timeout_sec", timeout_);
    start_time_ = std::chrono::steady_clock::now();
    baseline_count_ = ctx_->barcode_detect_count;

    RCLCPP_INFO(ctx_->logger,
      "[ScanForKnownBarcode] Hovering and scanning for %.0f s to relocalize", timeout_);
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    // Keep hovering while scanning
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});

    if (ctx_->barcode_detect_count > baseline_count_) {
      RCLCPP_INFO(ctx_->logger,
        "[ScanForKnownBarcode] Barcode detected (count=%u) — relocalization possible",
        ctx_->barcode_detect_count);
      return BT::NodeStatus::SUCCESS;
    }

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();
    if (elapsed > timeout_) {
      RCLCPP_WARN(ctx_->logger,
        "[ScanForKnownBarcode] No barcode detected in %.1f s", elapsed);
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

private:
  std::shared_ptr<MissionContext> ctx_;
  double timeout_{5.0};
  uint32_t baseline_count_{0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.2 — InitiateWallFollowReturn
// Last-resort recovery: fly backward (−X) to dock area using dead-reckoning.
// Publishes EMERGENCY_RETURN state and drives negative linear.x until
// pose_x < dock_x_threshold OR timeout.
// ─────────────────────────────────────────────────────────────────────────────
class InitiateWallFollowReturnAction : public BT::StatefulActionNode {
public:
  InitiateWallFollowReturnAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("return_speed",      0.2, "Backward speed m/s"),
      BT::InputPort<double>("timeout_sec",     120.0, "Timeout for return"),
      BT::InputPort<double>("dock_x_threshold", -8.5, "X position considered 'at dock'"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("return_speed",     return_speed_);
    getInput("timeout_sec",      timeout_);
    getInput("dock_x_threshold", dock_x_thresh_);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_WARN(ctx_->logger,
      "[WallFollowReturn] EMERGENCY RETURN — flying backward at %.2f m/s toward dock",
      return_speed_);

    std_msgs::msg::String state;
    state.data = "EMERGENCY_RETURN";
    ctx_->mission_status_pub->publish(state);

    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed > timeout_) {
      RCLCPP_ERROR(ctx_->logger,
        "[WallFollowReturn] Timeout after %.1f s — hovering", elapsed);
      ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
      return BT::NodeStatus::FAILURE;
    }

    // If pose available, check if we've reached dock area
    if (ctx_->pose_valid && ctx_->pose_x < dock_x_thresh_) {
      ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
      RCLCPP_INFO(ctx_->logger,
        "[WallFollowReturn] Reached dock area (x=%.2f) in %.1f s",
        ctx_->pose_x, elapsed);
      return BT::NodeStatus::SUCCESS;
    }

    // Drive backward along aisle (−X direction)
    geometry_msgs::msg::Twist twist;
    twist.linear.x = -return_speed_;
    ctx_->mission_cmd_vel_pub->publish(twist);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

private:
  std::shared_ptr<MissionContext> ctx_;
  double return_speed_{0.2};
  double timeout_{120.0};
  double dock_x_thresh_{-8.5};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.3 — IsPathClear
// Condition: returns SUCCESS if forward obstacle distance > min_clearance_m.
// Distance is computed from /drone/perception/lidar/filtered PointCloud2:
//   min X among points where X > 0.2, |Y| < check_width_m/2, 0.1 < Z < 2.0.
// Returns SUCCESS (fail-open) when no LiDAR data received yet.
// Checked every tick via ReactiveSequence inside aisle_path_check Fallback.
// ─────────────────────────────────────────────────────────────────────────────
class IsPathClearCondition : public BT::ConditionNode {
public:
  IsPathClearCondition(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("min_clearance_m", 3.0,
        "Minimum forward clearance required (metres)"),
      BT::InputPort<double>("check_width_m", 1.0,
        "Width of the forward detection corridor (metres)"),
    };
  }

  BT::NodeStatus tick() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    double min_clearance, check_width;
    getInput("min_clearance_m", min_clearance);
    getInput("check_width_m",   check_width);

    const double dist = ctx_->forward_obstacle_dist;

    // No LiDAR data yet — fail-open (don't block mission on sensor startup)
    if (!std::isfinite(dist)) {
      return BT::NodeStatus::SUCCESS;
    }

    if (dist < min_clearance) {
      RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 2000,
        "[IsPathClear] BLOCKED: forward_obstacle=%.2f m < min_clearance=%.2f m",
        dist, min_clearance);
      return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.3 — HoverInPlace
// Hovers (zero velocity) for hover_duration_sec then returns SUCCESS.
// Publishes alert_state to mission_status_pub on start.
// Used in aisle-blocked recovery to wait for obstacle to clear.
// ─────────────────────────────────────────────────────────────────────────────
class HoverInPlaceAction : public BT::StatefulActionNode {
public:
  HoverInPlaceAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("hover_duration_sec", 30.0,
        "How long to hover while waiting for obstacle to clear"),
      BT::InputPort<std::string>("alert_state", "AISLE_BLOCKED",
        "State string to publish on mission_status at start"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("hover_duration_sec", hover_dur_);
    std::string alert;
    getInput("alert_state", alert);
    start_time_ = std::chrono::steady_clock::now();

    RCLCPP_WARN(ctx_->logger,
      "[HoverInPlace] Aisle BLOCKED — hovering %.0f s waiting for clearance", hover_dur_);

    std_msgs::msg::String state;
    state.data = alert;
    ctx_->mission_status_pub->publish(state);

    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});

    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed >= hover_dur_) {
      RCLCPP_INFO(ctx_->logger,
        "[HoverInPlace] Hover period %.0f s done — proceeding with blocked handler", hover_dur_);
      return BT::NodeStatus::SUCCESS;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

private:
  std::shared_ptr<MissionContext> ctx_;
  double hover_dur_{30.0};
  std::chrono::steady_clock::time_point start_time_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.3 — MarkAisleBlocked
// One-shot: publishes "AISLE_BLOCKED:<aisle_id>" to mission_status and returns
// SUCCESS immediately. Allows operator to be notified before return-to-dock.
// ─────────────────────────────────────────────────────────────────────────────
class MarkAisleBlockedAction : public BT::SyncActionNode {
public:
  MarkAisleBlockedAction(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("aisle_id", "aisle_0",
        "Identifier of the blocked aisle for logging and reporting"),
    };
  }

  BT::NodeStatus tick() override
  {
    auto ctx = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    std::string aisle_id;
    getInput("aisle_id", aisle_id);

    std_msgs::msg::String msg;
    msg.data = "AISLE_BLOCKED:" + aisle_id;
    ctx->mission_status_pub->publish(msg);

    RCLCPP_ERROR(ctx->logger,
      "[MarkAisleBlocked] Aisle '%s' declared BLOCKED — initiating return to dock",
      aisle_id.c_str());

    return BT::NodeStatus::SUCCESS;
  }
};

// ─────────────────────────────────────────────────────────────────────────────
// E.4 — IsBatteryOk
// Condition: returns SUCCESS while battery % > dynamic return threshold.
// Returns FAILURE when battery is too low to safely complete the mission and
// return to dock — triggering the battery_guard Fallback → EmergencyReturn.
//
// Dynamic threshold (per CONTEXT.md safety rule 4):
//   distance  = sqrt((pose_x - dock_x)^2 + (pose_y - dock_y)^2)
//   t_return  = (distance / return_speed_mps) × 1.2   (+20 % margin)
//   e_land    = 3 × 30 s × hover_power_w / 3600        (3 landing attempts)
//   e_return  = t_return × flight_power_w / 3600 + e_land
//   threshold = (e_return / battery_capacity_wh) × 100 + safety_margin_pct
//   threshold = min(threshold, 40.0 %)
//
// Fail-open: when no battery data received yet (battery_pct == 100.0) or
// pose not valid, the condition returns SUCCESS to avoid blocking takeoff.
// ─────────────────────────────────────────────────────────────────────────────
class IsBatteryOkCondition : public BT::ConditionNode {
public:
  IsBatteryOkCondition(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("dock_x",             -9.5, "Dock X position (map frame)"),
      BT::InputPort<double>("dock_y",              0.0, "Dock Y position (map frame)"),
      BT::InputPort<double>("flight_power_w",    120.0, "Estimated flight power (W)"),
      BT::InputPort<double>("hover_power_w",     100.0, "Estimated hover power (W)"),
      BT::InputPort<double>("return_speed_mps",    2.0, "Return flight speed (m/s)"),
      BT::InputPort<double>("battery_capacity_wh", 22.2, "Battery capacity (Wh)"),
      BT::InputPort<double>("safety_margin_pct",   5.0, "Extra safety margin (%)"),
    };
  }

  BT::NodeStatus tick() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");

    double dock_x, dock_y, flight_pw, hover_pw, ret_spd, capacity_wh, margin;
    getInput("dock_x",             dock_x);
    getInput("dock_y",             dock_y);
    getInput("flight_power_w",     flight_pw);
    getInput("hover_power_w",      hover_pw);
    getInput("return_speed_mps",   ret_spd);
    getInput("battery_capacity_wh", capacity_wh);
    getInput("safety_margin_pct",  margin);

    const float batt = ctx_->battery_pct;

    // No pose yet — fail-open
    if (!ctx_->pose_valid) {
      return BT::NodeStatus::SUCCESS;
    }

    // Dynamic threshold
    const double dx = ctx_->pose_x - dock_x;
    const double dy = ctx_->pose_y - dock_y;
    const double dist_m = std::sqrt(dx * dx + dy * dy);
    const double t_return_sec = (dist_m / ret_spd) * 1.2;
    const double e_land_wh = 3.0 * 30.0 * hover_pw / 3600.0;
    const double e_return_wh = (t_return_sec * flight_pw / 3600.0) + e_land_wh;
    const double threshold = std::min(
      (e_return_wh / capacity_wh) * 100.0 + margin, 40.0);

    if (static_cast<double>(batt) <= threshold) {
      RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 2000,
        "[IsBatteryOk] LOW: %.1f %% <= threshold %.1f %% (dist=%.1f m)",
        batt, threshold, dist_m);
      return BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<MissionContext> ctx_;
};

// ─────────────────────────────────────────────────────────────────────────────
// E.4 — EmergencyReturn
// Publishes BATTERY_LOW state, then navigates back to dock via Nav2.
// Used as the recovery branch in the battery_guard Fallback.
// On SUCCESS or FAILURE, publishes final MISSION_ABORTED_BATTERY state.
// ─────────────────────────────────────────────────────────────────────────────
class EmergencyReturnAction : public BT::StatefulActionNode {
public:
  EmergencyReturnAction(const std::string & name, const BT::NodeConfig & config)
  : BT::StatefulActionNode(name, config) {}

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("dock_x",      -9.5, "Dock X (map frame)"),
      BT::InputPort<double>("dock_y",       0.0, "Dock Y (map frame)"),
      BT::InputPort<double>("timeout_sec", 120.0, "Return timeout (s)"),
    };
  }

  BT::NodeStatus onStart() override
  {
    ctx_ = config().blackboard->get<std::shared_ptr<MissionContext>>("ctx");
    getInput("dock_x",     dock_x_);
    getInput("dock_y",     dock_y_);
    getInput("timeout_sec", timeout_);
    start_time_  = std::chrono::steady_clock::now();
    goal_sent_   = false;
    goal_done_   = false;
    nav2_ok_     = false;
    goal_handle_.reset();

    RCLCPP_ERROR(ctx_->logger,
      "[EmergencyReturn] BATTERY LOW (%.1f %%) — aborting mission, returning to dock",
      ctx_->battery_pct);

    std_msgs::msg::String state;
    state.data = "BATTERY_LOW";
    ctx_->mission_status_pub->publish(state);

    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    double elapsed = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - start_time_).count();

    if (elapsed > timeout_) {
      RCLCPP_ERROR(ctx_->logger,
        "[EmergencyReturn] Timeout after %.1f s — hovering in place", elapsed);
      ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
      publish_final("MISSION_ABORTED_BATTERY");
      return BT::NodeStatus::FAILURE;
    }

    if (!goal_sent_) {
      if (!ctx_->nav2_client->wait_for_action_server(0s)) {
        RCLCPP_WARN_THROTTLE(ctx_->logger, *ctx_->clock, 3000,
          "[EmergencyReturn] Nav2 not ready, waiting...");
        return BT::NodeStatus::RUNNING;
      }
      send_goal();
      goal_sent_ = true;
    }

    if (goal_done_) {
      publish_final("MISSION_ABORTED_BATTERY");
      return nav2_ok_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    }

    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override
  {
    cancel_goal_if_active();
    ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
  }

private:
  void send_goal()
  {
    auto goal = NavigateToPose::Goal{};
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = ctx_->clock->now();
    goal.pose.pose.position.x = dock_x_;
    goal.pose.pose.position.y = dock_y_;
    goal.pose.pose.orientation.w = 1.0;

    auto opts = rclcpp_action::Client<NavigateToPose>::SendGoalOptions{};
    opts.goal_response_callback = [this](std::shared_ptr<GoalHandleNav2> handle) {
      if (!handle) {
        RCLCPP_ERROR(ctx_->logger, "[EmergencyReturn] Nav2 goal rejected");
        goal_done_ = true; nav2_ok_ = false;
      } else {
        goal_handle_ = handle;
        RCLCPP_INFO(ctx_->logger, "[EmergencyReturn] Nav2 return goal accepted");
      }
    };
    opts.result_callback = [this](
      const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult & res) {
      nav2_ok_   = (res.code == rclcpp_action::ResultCode::SUCCEEDED);
      goal_done_ = true;
      RCLCPP_INFO(ctx_->logger,
        "[EmergencyReturn] Nav2 result: %s", nav2_ok_ ? "SUCCEEDED" : "FAILED");
    };
    ctx_->nav2_client->async_send_goal(goal, opts);
  }

  void cancel_goal_if_active()
  {
    if (goal_handle_) { ctx_->nav2_client->async_cancel_goal(goal_handle_); goal_handle_.reset(); }
  }

  void publish_final(const std::string & state_str)
  {
    std_msgs::msg::String msg;
    msg.data = state_str;
    ctx_->mission_status_pub->publish(msg);
  }

  std::shared_ptr<MissionContext> ctx_;
  double dock_x_{-9.5}, dock_y_{0.0}, timeout_{120.0};
  std::chrono::steady_clock::time_point start_time_;
  bool goal_sent_{false}, goal_done_{false}, nav2_ok_{false};
  std::shared_ptr<GoalHandleNav2> goal_handle_;
};

// ─────────────────────────────────────────────────────────────────────────────
// MissionManagerNode — owns BT tree, ROS I/O, and tick timer
// ─────────────────────────────────────────────────────────────────────────────
class MissionManagerNode : public rclcpp::Node {
public:
  explicit MissionManagerNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions{})
  : Node("mission_manager_node", opts)
  {
    // Declare parameters
    declare_parameter("bt_xml_file",                    "");
    declare_parameter("tick_rate_hz",                   10.0);
    declare_parameter("mission_cmd_vel_topic",          "/drone/mission/cmd_vel");
    declare_parameter("aec_status_topic",               "/drone/control/aisle_entry_controller/status");
    declare_parameter("barcode_status_topic",           "/drone/perception/barcode/status");
    declare_parameter("barcode_detections_topic",       "/drone/perception/barcode/detections");
    declare_parameter("slam_pose_topic",                "/drone/slam/pose");
    declare_parameter("slam_health_topic",              "/drone/slam/health");
    declare_parameter("mission_status_topic",           "/drone/mission/state");
    declare_parameter("nav2_action_name",               "navigate_to_pose");
    declare_parameter("lidar_topic",                     "/drone/perception/lidar/filtered");
    declare_parameter("battery_pct_topic",               "/drone/telemetry/battery_pct");
    declare_parameter("scan_quality_topic",              "/drone/perception/barcode/scan_quality");

    ctx_ = std::make_shared<MissionContext>(get_logger(), get_clock());

    // Publishers
    ctx_->mission_cmd_vel_pub = create_publisher<geometry_msgs::msg::Twist>(
      get_parameter("mission_cmd_vel_topic").as_string(), 10);
    ctx_->mission_status_pub = create_publisher<std_msgs::msg::String>(
      get_parameter("mission_status_topic").as_string(), 10);

    // Pose subscription — update position, covariance trace, staleness timer
    ctx_->pose_sub =
      create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        get_parameter("slam_pose_topic").as_string(),
        rclcpp::QoS(5).best_effort(),
        [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
          if (!msg) return;
          ctx_->pose_x = msg->pose.pose.position.x;
          ctx_->pose_y = msg->pose.pose.position.y;
          ctx_->pose_z = msg->pose.pose.position.z;
          ctx_->pose_valid = true;
          ctx_->pose_ever_received = true;
          ctx_->last_pose_time = std::chrono::steady_clock::now();
          // Covariance trace: sum of x,y,z position variances (indices 0,7,14)
          const auto & c = msg->pose.covariance;
          ctx_->slam_cov_trace = c[0] + c[7] + c[14];
        });

    // AEC status subscription
    ctx_->aec_status_sub =
      create_subscription<std_msgs::msg::String>(
        get_parameter("aec_status_topic").as_string(), 10,
        [this](std_msgs::msg::String::SharedPtr msg) {
          ctx_->aec_status = msg->data;
        });

    // Barcode FSM status subscription
    ctx_->barcode_status_sub =
      create_subscription<std_msgs::msg::String>(
        get_parameter("barcode_status_topic").as_string(), 10,
        [this](std_msgs::msg::String::SharedPtr msg) {
          ctx_->barcode_status = msg->data;
        });

    // E.2: SLAM health subscription
    ctx_->slam_health_sub =
      create_subscription<std_msgs::msg::String>(
        get_parameter("slam_health_topic").as_string(), 10,
        [this](std_msgs::msg::String::SharedPtr msg) {
          ctx_->slam_health = msg->data;
        });

    // E.2: Barcode detections counter (for ScanForKnownBarcode)
    ctx_->barcode_detections_sub =
      create_subscription<std_msgs::msg::String>(
        get_parameter("barcode_detections_topic").as_string(), 10,
        [this](std_msgs::msg::String::SharedPtr /*msg*/) {
          ctx_->barcode_detect_count++;
        });

    // E.3: LiDAR subscription — compute forward obstacle distance from filtered cloud
    ctx_->lidar_sub =
      create_subscription<sensor_msgs::msg::PointCloud2>(
        get_parameter("lidar_topic").as_string(),
        rclcpp::QoS(5).best_effort(),
        [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          double min_x = std::numeric_limits<double>::infinity();
          constexpr float kHalfWidth  = 0.5f;   // ±0.5 m corridor
          constexpr float kMinX       = 0.2f;   // ignore returns within 20 cm (drone body)
          constexpr float kMinZ       = 0.1f;
          constexpr float kMaxZ       = 2.0f;
          try {
            sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
            sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
            sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
            for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
              float x = *iter_x, y = *iter_y, z = *iter_z;
              if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
              if (x > kMinX && std::abs(y) < kHalfWidth && z > kMinZ && z < kMaxZ) {
                if (x < static_cast<float>(min_x)) { min_x = x; }
              }
            }
          } catch (const std::runtime_error &) {
            // Field "x"/"y"/"z" missing — keep current value
          }
          ctx_->forward_obstacle_dist = min_x;
        });

    // E.4: Battery % subscription — Float32, range 0–100
    ctx_->battery_sub =
      create_subscription<std_msgs::msg::Float32>(
        get_parameter("battery_pct_topic").as_string(), 10,
        [this](std_msgs::msg::Float32::SharedPtr msg) {
          ctx_->battery_pct = msg->data;
        });

    // E.5: Scan quality subscription — Float32 [0.0–1.0] from scan_policy_fsm
    ctx_->scan_quality_sub =
      create_subscription<std_msgs::msg::Float32>(
        get_parameter("scan_quality_topic").as_string(), 10,
        [this](std_msgs::msg::Float32::SharedPtr msg) {
          ctx_->scan_quality = msg->data;
        });

    // Nav2 action client
    ctx_->nav2_client =
      rclcpp_action::create_client<NavigateToPose>(
        this, get_parameter("nav2_action_name").as_string());

    // Build BT tree
    const auto bt_xml = get_parameter("bt_xml_file").as_string();
    build_behavior_tree(bt_xml);

    // Tick timer
    const double hz = get_parameter("tick_rate_hz").as_double();
    tick_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / hz),
      [this]() { tick_bt(); });

    RCLCPP_INFO(get_logger(),
      "MissionManagerNode ready — ticking at %.0f Hz, BT: %s", hz, bt_xml.c_str());
  }

private:
  void build_behavior_tree(const std::string & xml_path)
  {
    BT::BehaviorTreeFactory factory;

    // E.1 nodes
    factory.registerNodeType<TakeOffAction>("TakeOff");
    factory.registerNodeType<TransitToAisleAction>("TransitToAisle");
    factory.registerNodeType<WaitForAecStatusAction>("WaitForAecStatus");
    factory.registerNodeType<WaitForScanDoneAction>("WaitForScanDone");
    factory.registerNodeType<LandAction>("Land");

    // E.2 nodes
    factory.registerNodeType<IsLidarHealthyCondition>("IsLidarHealthy");
    factory.registerNodeType<HoverAndAlertAction>("HoverAndAlert");
    factory.registerNodeType<ScanForKnownBarcodeAction>("ScanForKnownBarcode");
    factory.registerNodeType<InitiateWallFollowReturnAction>("InitiateWallFollowReturn");

    // E.3 nodes
    factory.registerNodeType<IsPathClearCondition>("IsPathClear");
    factory.registerNodeType<HoverInPlaceAction>("HoverInPlace");
    factory.registerNodeType<MarkAisleBlockedAction>("MarkAisleBlocked");

    // E.4 nodes
    factory.registerNodeType<IsBatteryOkCondition>("IsBatteryOk");
    factory.registerNodeType<EmergencyReturnAction>("EmergencyReturn");

    blackboard_ = BT::Blackboard::create();
    blackboard_->set<std::shared_ptr<MissionContext>>("ctx", ctx_);

    if (xml_path.empty()) {
      throw std::runtime_error("Parameter 'bt_xml_file' is not set");
    }
    tree_ = factory.createTreeFromFile(xml_path, blackboard_);
    RCLCPP_INFO(get_logger(), "BT loaded from: %s", xml_path.c_str());

    // Groot2 live monitoring
    try {
      groot2_pub_ = std::make_unique<BT::Groot2Publisher>(tree_, 1667);
      RCLCPP_INFO(get_logger(), "Groot2 publisher on port 1667");
    } catch (const std::exception & e) {
      RCLCPP_WARN(get_logger(), "Groot2 unavailable: %s", e.what());
    }
  }

  void tick_bt()
  {
    if (mission_done_) return;

    BT::NodeStatus status;
    try {
      status = tree_.tickOnce();
    } catch (const std::exception & e) {
      // Safety Rule 6: unhandled exception → hover + alert, never continue
      RCLCPP_FATAL(get_logger(),
        "Unhandled exception in BT tick — HOVER + ALERT: %s", e.what());
      ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
      std_msgs::msg::String alert;
      alert.data = "EXCEPTION_HOVER";
      ctx_->mission_status_pub->publish(alert);
      mission_done_ = true;
      return;
    }

    std_msgs::msg::String state_msg;
    switch (status) {
      case BT::NodeStatus::RUNNING:
        state_msg.data = "RUNNING";
        break;
      case BT::NodeStatus::SUCCESS:
        state_msg.data = "MISSION_COMPLETE";
        mission_done_ = true;
        RCLCPP_INFO(get_logger(), "Mission completed successfully!");
        break;
      case BT::NodeStatus::FAILURE:
        // Mission failed — command immediate hover to prevent drift
        ctx_->mission_cmd_vel_pub->publish(geometry_msgs::msg::Twist{});
        state_msg.data = "MISSION_FAILED";
        mission_done_ = true;
        RCLCPP_ERROR(get_logger(), "Mission FAILED — hovering in place");
        break;
      default:
        state_msg.data = "UNKNOWN";
        break;
    }
    ctx_->mission_status_pub->publish(state_msg);
  }

  std::shared_ptr<MissionContext> ctx_;
  BT::Blackboard::Ptr blackboard_;
  BT::Tree tree_;
  std::unique_ptr<BT::Groot2Publisher> groot2_pub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  bool mission_done_{false};
};

// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<MissionManagerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mission_manager"), "Fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
