#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

namespace
{
double normalizeAngle(double angle)
{
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle < -M_PI) angle += 2.0 * M_PI;
  return angle;
}

double yawFromPose(const geometry_msgs::msg::Pose & pose)
{
  const double qx = pose.orientation.x;
  const double qy = pose.orientation.y;
  const double qz = pose.orientation.z;
  const double qw = pose.orientation.w;
  return std::atan2(
    2.0 * (qw * qz + qx * qy),
    1.0 - 2.0 * (qy * qy + qz * qz));
}
}  // namespace

class AckermannControllerNode : public rclcpp::Node
{
public:
  AckermannControllerNode()
  : Node("ackermann_controller")
  {
    declare_parameter("wheelbase", 0.26);
    declare_parameter("lookahead_gain", 0.8);
    declare_parameter("min_lookahead", 0.35);
    declare_parameter("max_lookahead", 1.6);
    declare_parameter("steering_limit_rad", 0.85);
    declare_parameter("curvature_feedforward_gain", 1.0);
    declare_parameter("speed_kp", 1.0);
    declare_parameter("speed_ki", 0.05);
    declare_parameter("speed_kd", 0.02);
    declare_parameter("max_speed", 0.65);
    declare_parameter("min_speed", 0.0);
    declare_parameter("stop_distance", 0.25);
    declare_parameter("stop_at_goal", false);
    declare_parameter("goal_yaw_tolerance", 0.20);
    declare_parameter("final_heading_control_distance", 0.80);
    declare_parameter("final_heading_lookahead", 0.45);
    declare_parameter("heading_prealign_distance", 1.20);
    declare_parameter("heading_prealign_anchor_distance", 0.65);
    declare_parameter("heading_prealign_yaw_gain", 0.75);
    declare_parameter("final_approach_speed", 0.32);
    declare_parameter("final_approach_min_speed", 0.12);
    declare_parameter("allow_reverse", true);
    declare_parameter("max_reverse_speed", 0.18);
    declare_parameter("use_parking_maneuver", true);
    declare_parameter("parking_activation_distance", 0.42);
    declare_parameter("parking_anchor_distance", 0.26);
    declare_parameter("parking_entry_margin", 0.04);
    declare_parameter("final_yaw_gain", 1.60);
    declare_parameter("small_yaw_adjustment_threshold", 0.25);
    declare_parameter("large_yaw_adjustment_threshold", 0.70);
    declare_parameter("large_yaw_anchor_distance", 0.60);
    declare_parameter("large_yaw_gain", 1.8);
    declare_parameter("uturn_yaw_threshold", 2.60);
    declare_parameter("uturn_forward_distance", 0.55);
    declare_parameter("uturn_lateral_distance", 0.45);
    declare_parameter("adjustment_hysteresis", 0.18);
    declare_parameter("control_rate", 50.0);
    declare_parameter("path_topic", "/racing_line");
    declare_parameter("speed_profile_topic", "/racing_speed_profile");
    declare_parameter("odom_topic", "/odom");
    declare_parameter("drive_topic", "/ackermann_cmd");
    declare_parameter("tf_lookup_timeout_sec", 0.05);
    declare_parameter("enable_lidar_safety", false);
    declare_parameter("scan_topic", "/scan_filtered");
    declare_parameter("obstacle_front_angle_deg", 35.0);
    declare_parameter("obstacle_stop_distance", 0.35);
    declare_parameter("obstacle_slow_distance", 0.85);
    declare_parameter("scan_timeout_sec", 0.35);
    declare_parameter("safety_corridor_width", 0.32);
    declare_parameter("dynamic_stop_time", 0.45);
    declare_parameter("dynamic_stop_margin", 0.08);

    wheelbase_ = get_parameter("wheelbase").as_double();
    lookahead_gain_ = get_parameter("lookahead_gain").as_double();
    min_lookahead_ = get_parameter("min_lookahead").as_double();
    max_lookahead_ = get_parameter("max_lookahead").as_double();
    steering_limit_rad_ = get_parameter("steering_limit_rad").as_double();
    curvature_feedforward_gain_ = get_parameter("curvature_feedforward_gain").as_double();
    speed_kp_ = get_parameter("speed_kp").as_double();
    speed_ki_ = get_parameter("speed_ki").as_double();
    speed_kd_ = get_parameter("speed_kd").as_double();
    max_speed_ = get_parameter("max_speed").as_double();
    min_speed_ = get_parameter("min_speed").as_double();
    stop_distance_ = get_parameter("stop_distance").as_double();
    stop_at_goal_ = get_parameter("stop_at_goal").as_bool();
    goal_yaw_tolerance_ = get_parameter("goal_yaw_tolerance").as_double();
    final_heading_control_distance_ = get_parameter("final_heading_control_distance").as_double();
    final_heading_lookahead_ = get_parameter("final_heading_lookahead").as_double();
    heading_prealign_distance_ = get_parameter("heading_prealign_distance").as_double();
    heading_prealign_anchor_distance_ = get_parameter("heading_prealign_anchor_distance").as_double();
    heading_prealign_yaw_gain_ = get_parameter("heading_prealign_yaw_gain").as_double();
    final_approach_speed_ = get_parameter("final_approach_speed").as_double();
    final_approach_min_speed_ = get_parameter("final_approach_min_speed").as_double();
    allow_reverse_ = get_parameter("allow_reverse").as_bool();
    max_reverse_speed_ = get_parameter("max_reverse_speed").as_double();
    use_parking_maneuver_ = get_parameter("use_parking_maneuver").as_bool();
    parking_activation_distance_ = get_parameter("parking_activation_distance").as_double();
    parking_anchor_distance_ = get_parameter("parking_anchor_distance").as_double();
    parking_entry_margin_ = get_parameter("parking_entry_margin").as_double();
    final_yaw_gain_ = get_parameter("final_yaw_gain").as_double();
    small_yaw_adjustment_threshold_ =
      get_parameter("small_yaw_adjustment_threshold").as_double();
    large_yaw_adjustment_threshold_ =
      get_parameter("large_yaw_adjustment_threshold").as_double();
    large_yaw_anchor_distance_ = get_parameter("large_yaw_anchor_distance").as_double();
    large_yaw_gain_ = get_parameter("large_yaw_gain").as_double();
    uturn_yaw_threshold_ = get_parameter("uturn_yaw_threshold").as_double();
    uturn_forward_distance_ = get_parameter("uturn_forward_distance").as_double();
    uturn_lateral_distance_ = get_parameter("uturn_lateral_distance").as_double();
    adjustment_hysteresis_ = get_parameter("adjustment_hysteresis").as_double();
    control_rate_ = get_parameter("control_rate").as_double();
    path_topic_ = get_parameter("path_topic").as_string();
    speed_profile_topic_ = get_parameter("speed_profile_topic").as_string();
    odom_topic_ = get_parameter("odom_topic").as_string();
    drive_topic_ = get_parameter("drive_topic").as_string();
    tf_lookup_timeout_sec_ = get_parameter("tf_lookup_timeout_sec").as_double();
    enable_lidar_safety_ = get_parameter("enable_lidar_safety").as_bool();
    scan_topic_ = get_parameter("scan_topic").as_string();
    obstacle_front_angle_rad_ =
      get_parameter("obstacle_front_angle_deg").as_double() * M_PI / 180.0;
    obstacle_stop_distance_ = get_parameter("obstacle_stop_distance").as_double();
    obstacle_slow_distance_ = get_parameter("obstacle_slow_distance").as_double();
    scan_timeout_sec_ = get_parameter("scan_timeout_sec").as_double();
    safety_corridor_width_ = get_parameter("safety_corridor_width").as_double();
    dynamic_stop_time_ = get_parameter("dynamic_stop_time").as_double();
    dynamic_stop_margin_ = get_parameter("dynamic_stop_margin").as_double();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
      path_topic_, rclcpp::QoS(1).transient_local(),
      std::bind(&AckermannControllerNode::pathCallback, this, std::placeholders::_1));
    speed_sub_ = create_subscription<std_msgs::msg::Float32MultiArray>(
      speed_profile_topic_, rclcpp::QoS(1).transient_local(),
      std::bind(&AckermannControllerNode::speedProfileCallback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&AckermannControllerNode::odomCallback, this, std::placeholders::_1));
    if (enable_lidar_safety_) {
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&AckermannControllerNode::scanCallback, this, std::placeholders::_1));
    }

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic_, 10);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("controller_target_marker", 10);

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, control_rate_));
    control_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&AckermannControllerNode::controlLoop, this));
  }

private:
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
  {
    path_ = *msg;
    has_path_ = !path_.poses.empty();
  }

  void speedProfileCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
  {
    speed_profile_ = msg->data;
  }

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    odom_ = *msg;
    has_odom_ = true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    double min_front_range = std::numeric_limits<double>::infinity();
    double angle = msg->angle_min;

    for (const auto range : msg->ranges) {
      if (std::abs(angle) <= obstacle_front_angle_rad_ &&
        std::isfinite(range) &&
        range >= msg->range_min &&
        range <= msg->range_max)
      {
        min_front_range = std::min(min_front_range, static_cast<double>(range));
      }
      angle += msg->angle_increment;
    }

    front_obstacle_distance_ = min_front_range;
    latest_scan_ = *msg;
    last_scan_time_ = now();
    has_scan_ = true;
  }

  void controlLoop()
  {
    if (!has_path_ || !has_odom_) {
      return;
    }

    geometry_msgs::msg::PoseStamped odom_pose;
    odom_pose.header = odom_.header;
    odom_pose.pose = odom_.pose.pose;

    geometry_msgs::msg::PoseStamped control_pose = odom_pose;
    if (odom_pose.header.frame_id != path_.header.frame_id) {
      try {
        control_pose = tf_buffer_->transform(
          odom_pose, path_.header.frame_id,
          tf2::durationFromSec(tf_lookup_timeout_sec_));
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Pose transform from %s to %s failed: %s",
          odom_pose.header.frame_id.c_str(), path_.header.frame_id.c_str(), ex.what());
        return;
      }
    }

    const auto & pose = control_pose.pose;
    const double yaw = yawFromPose(pose);
    const double x = pose.position.x;
    const double y = pose.position.y;
    const double current_speed = odom_.twist.twist.linear.x;
    const auto & goal_pose = path_.poses.back().pose;
    const double goal_distance = computeDistanceToGoal(x, y);
    const double goal_yaw = yawFromPose(goal_pose);
    const double goal_yaw_error = normalizeAngle(goal_yaw - yaw);

    if (stop_at_goal_ &&
      goal_distance < stop_distance_ &&
      std::abs(goal_yaw_error) < goal_yaw_tolerance_)
    {
      publishDriveCommand(0.0, 0.0, now(), path_.header.frame_id);
      speed_integral_ = 0.0;
      commanded_speed_ = 0.0;
      last_speed_error_ = 0.0;
      publishTargetMarker(goal_pose.position, path_.header.frame_id);
      return;
    }

    const size_t nearest_index = findNearestIndex(x, y);
    if (nearest_index >= path_.poses.size()) {
      return;
    }

    const double lookahead = std::clamp(
      min_lookahead_ + lookahead_gain_ * std::abs(current_speed),
      min_lookahead_, max_lookahead_);

    const size_t target_index = findLookaheadIndex(nearest_index, lookahead);
    geometry_msgs::msg::Point target_point = path_.poses[target_index].pose.position;
    double steering = 0.0;
    double direction_sign = 1.0;
    if (stop_at_goal_ &&
      use_parking_maneuver_ &&
      allow_reverse_ &&
      goal_distance < parking_activation_distance_)
    {
      const auto terminal_cmd = computeParkingAdjustment(x, y, yaw, goal_pose, goal_yaw_error);
      target_point = terminal_cmd.target;
      steering = terminal_cmd.steering;
      direction_sign = terminal_cmd.reverse ? -1.0 : 1.0;
    } else {
      const bool prealign_heading =
        stop_at_goal_ &&
        goal_distance < heading_prealign_distance_ &&
        goal_distance >= parking_activation_distance_;
      if (prealign_heading) {
        target_point = pointAlongGoalHeading(goal_pose, -heading_prealign_anchor_distance_);
      } else if (stop_at_goal_ && goal_distance < final_heading_control_distance_) {
        target_point = makeTerminalHeadingTarget(goal_pose, goal_yaw);
      }

      const double dx = target_point.x - x;
      const double dy = target_point.y - y;
      const double target_distance = std::max(std::hypot(dx, dy), min_lookahead_);
      const double heading_to_target = std::atan2(dy, dx);
      const double alpha = normalizeAngle(heading_to_target - yaw);

      const double pure_pursuit_delta =
        std::atan2(2.0 * wheelbase_ * std::sin(alpha), target_distance);
      const double curvature_ff = estimateCurvatureFeedforward(target_index);
      steering = pure_pursuit_delta + curvature_feedforward_gain_ * std::atan(wheelbase_ * curvature_ff);
      if (prealign_heading) {
        steering += std::atan(wheelbase_ * heading_prealign_yaw_gain_ * goal_yaw_error);
      }
      steering = std::clamp(steering, -steering_limit_rad_, steering_limit_rad_);
    }

    double target_speed = max_speed_;
    if (target_index < speed_profile_.size()) {
      target_speed = std::clamp(static_cast<double>(speed_profile_[target_index]), min_speed_, max_speed_);
    }

    if (stop_at_goal_) {
      if (goal_distance < final_heading_control_distance_) {
        const double distance_ratio = std::clamp(
          goal_distance / std::max(final_heading_control_distance_, 1e-3), 0.0, 1.0);
        target_speed = std::min(
          target_speed,
          final_approach_min_speed_ +
            (final_approach_speed_ - final_approach_min_speed_) * distance_ratio);
      }
    }

    if (enable_lidar_safety_ && direction_sign > 0.0) {
      const double safety_scale = computeLidarSafetyScale(now(), target_speed, steering);
      if (safety_scale <= 0.0) {
        publishDriveCommand(0.0, 0.0, now(), path_.header.frame_id);
        speed_integral_ = 0.0;
        commanded_speed_ = 0.0;
        last_speed_error_ = 0.0;
        return;
      }
      target_speed *= safety_scale;
    }

    if (direction_sign < 0.0) {
      target_speed = -std::min(max_reverse_speed_, std::max(final_approach_min_speed_, target_speed));
    }

    const rclcpp::Time stamp = now();
    double dt = 0.0;
    if (last_control_time_.nanoseconds() > 0) {
      dt = (stamp - last_control_time_).seconds();
    }
    last_control_time_ = stamp;

    const double speed_error = target_speed - current_speed;
    if (dt > 1e-3) {
      speed_integral_ += speed_error * dt;
      const double derivative = (speed_error - last_speed_error_) / dt;
      commanded_speed_ = target_speed +
        speed_kp_ * speed_error +
        speed_ki_ * speed_integral_ +
        speed_kd_ * derivative;
    } else {
      commanded_speed_ = target_speed + speed_kp_ * speed_error;
    }
    last_speed_error_ = speed_error;
    commanded_speed_ = direction_sign < 0.0 ?
      std::clamp(commanded_speed_, -max_reverse_speed_, -final_approach_min_speed_) :
      std::clamp(commanded_speed_, min_speed_, max_speed_);

    publishDriveCommand(commanded_speed_, steering, stamp, path_.header.frame_id);

    publishTargetMarker(target_point, path_.header.frame_id);
  }

  size_t findNearestIndex(double x, double y) const
  {
    size_t nearest = 0;
    double best_dist = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < path_.poses.size(); ++i) {
      const auto & p = path_.poses[i].pose.position;
      const double dist = std::hypot(p.x - x, p.y - y);
      if (dist < best_dist) {
        best_dist = dist;
        nearest = i;
      }
    }
    return nearest;
  }

  size_t findLookaheadIndex(size_t start_idx, double lookahead) const
  {
    double travelled = 0.0;
    for (size_t i = start_idx + 1; i < path_.poses.size(); ++i) {
      const auto & prev = path_.poses[i - 1].pose.position;
      const auto & curr = path_.poses[i].pose.position;
      travelled += std::hypot(curr.x - prev.x, curr.y - prev.y);
      if (travelled >= lookahead) {
        return i;
      }
    }
    return path_.poses.size() - 1;
  }

  double estimateCurvatureFeedforward(size_t idx) const
  {
    if (idx == 0 || idx + 1 >= path_.poses.size()) {
      return 0.0;
    }

    const auto & p0 = path_.poses[idx - 1].pose.position;
    const auto & p1 = path_.poses[idx].pose.position;
    const auto & p2 = path_.poses[idx + 1].pose.position;
    const double a = std::hypot(p1.x - p0.x, p1.y - p0.y);
    const double b = std::hypot(p2.x - p1.x, p2.y - p1.y);
    const double c = std::hypot(p2.x - p0.x, p2.y - p0.y);
    const double area2 = p0.x * (p1.y - p2.y) + p1.x * (p2.y - p0.y) + p2.x * (p0.y - p1.y);
    const double denom = a * b * c;
    return (std::abs(denom) < 1e-6) ? 0.0 : 2.0 * area2 / denom;
  }

  double computeDistanceToGoal(double x, double y) const
  {
    const auto & goal = path_.poses.back().pose.position;
    return std::hypot(goal.x - x, goal.y - y);
  }

  geometry_msgs::msg::Point makeTerminalHeadingTarget(
    const geometry_msgs::msg::Pose & goal_pose,
    double goal_yaw) const
  {
    geometry_msgs::msg::Point target = goal_pose.position;
    target.x += final_heading_lookahead_ * std::cos(goal_yaw);
    target.y += final_heading_lookahead_ * std::sin(goal_yaw);
    return target;
  }

  struct TerminalCommand
  {
    geometry_msgs::msg::Point target;
    double steering{0.0};
    bool reverse{false};
  };

  enum class AdjustmentMode
  {
    Parking,
    PullOut,
    UTurn
  };

  TerminalCommand computeParkingAdjustment(
    double x,
    double y,
    double yaw,
    const geometry_msgs::msg::Pose & goal_pose,
    double goal_yaw_error) const
  {
    const double goal_yaw = yawFromPose(goal_pose);
    const double dx = x - goal_pose.position.x;
    const double dy = y - goal_pose.position.y;
    const double longitudinal_error = dx * std::cos(goal_yaw) + dy * std::sin(goal_yaw);
    const double lateral_error = -dx * std::sin(goal_yaw) + dy * std::cos(goal_yaw);
    const double yaw_error_abs = std::abs(goal_yaw_error);
    const auto adjustment_mode = selectAdjustmentMode(yaw_error_abs);

    TerminalCommand command;
    if (adjustment_mode == AdjustmentMode::UTurn) {
      const double turn_direction = goal_yaw_error >= 0.0 ? 1.0 : -1.0;
      command.reverse = false;
      command.target = pointAlongVehicleArc(
        x, y, yaw, uturn_forward_distance_, uturn_lateral_distance_, turn_direction);
      command.steering = std::copysign(steering_limit_rad_, turn_direction);
      return command;
    }

    if (adjustment_mode == AdjustmentMode::PullOut) {
      const double distance_scale = std::clamp(yaw_error_abs / M_PI, 0.0, 1.0);
      const double pull_out_distance =
        large_yaw_anchor_distance_ + distance_scale * parking_anchor_distance_;
      command.reverse = false;
      command.target = pointAlongGoalHeading(goal_pose, pull_out_distance);
      command.steering = computeTerminalSteering(
        x, y, yaw, command.target, false, goal_yaw_error, large_yaw_gain_, lateral_error);
      return command;
    }

    const double anchor_distance = yaw_error_abs < small_yaw_adjustment_threshold_ ?
      std::max(0.16, parking_anchor_distance_ * 0.65) :
      parking_anchor_distance_;
    command.reverse = longitudinal_error >= -anchor_distance - parking_entry_margin_;
    const double target_offset = command.reverse ? -anchor_distance : final_heading_lookahead_;
    command.target = pointAlongGoalHeading(goal_pose, target_offset);
    command.steering = computeTerminalSteering(
      x, y, yaw, command.target, command.reverse, goal_yaw_error, final_yaw_gain_, lateral_error);
    return command;
  }

  double computeTerminalSteering(
    double x,
    double y,
    double yaw,
    const geometry_msgs::msg::Point & target,
    bool reverse,
    double goal_yaw_error,
    double yaw_gain,
    double lateral_error) const
  {
    const double target_heading = std::atan2(target.y - y, target.x - x);
    double alpha = normalizeAngle(target_heading - yaw);
    if (reverse) {
      alpha = normalizeAngle(alpha + M_PI);
    }

    const double target_distance = std::max(std::hypot(target.x - x, target.y - y), min_lookahead_);
    double curvature = 2.0 * std::sin(alpha) / target_distance;
    const double direction_sign = reverse ? -1.0 : 1.0;
    curvature += direction_sign * yaw_gain * goal_yaw_error;
    curvature += direction_sign * 0.6 * lateral_error;
    return std::clamp(
      std::atan(wheelbase_ * curvature),
      -steering_limit_rad_,
      steering_limit_rad_);
  }

  AdjustmentMode selectAdjustmentMode(double yaw_error_abs) const
  {
    switch (active_adjustment_mode_) {
      case AdjustmentMode::UTurn:
        if (yaw_error_abs > uturn_yaw_threshold_ - adjustment_hysteresis_) {
          return active_adjustment_mode_;
        }
        break;
      case AdjustmentMode::PullOut:
        if (yaw_error_abs > small_yaw_adjustment_threshold_ + adjustment_hysteresis_ &&
          yaw_error_abs < uturn_yaw_threshold_ - adjustment_hysteresis_)
        {
          return active_adjustment_mode_;
        }
        break;
      case AdjustmentMode::Parking:
        if (yaw_error_abs < large_yaw_adjustment_threshold_ - adjustment_hysteresis_) {
          return active_adjustment_mode_;
        }
        break;
    }

    if (yaw_error_abs >= uturn_yaw_threshold_) {
      active_adjustment_mode_ = AdjustmentMode::UTurn;
    } else if (yaw_error_abs >= large_yaw_adjustment_threshold_) {
      active_adjustment_mode_ = AdjustmentMode::PullOut;
    } else {
      active_adjustment_mode_ = AdjustmentMode::Parking;
    }
    return active_adjustment_mode_;
  }

  geometry_msgs::msg::Point pointAlongVehicleArc(
    double x,
    double y,
    double yaw,
    double forward_distance,
    double lateral_distance,
    double direction) const
  {
    geometry_msgs::msg::Point target;
    target.x = x + forward_distance * std::cos(yaw) -
      direction * lateral_distance * std::sin(yaw);
    target.y = y + forward_distance * std::sin(yaw) +
      direction * lateral_distance * std::cos(yaw);
    return target;
  }

  geometry_msgs::msg::Point pointAlongGoalHeading(
    const geometry_msgs::msg::Pose & goal_pose,
    double offset) const
  {
    const double goal_yaw = yawFromPose(goal_pose);
    geometry_msgs::msg::Point target = goal_pose.position;
    target.x += offset * std::cos(goal_yaw);
    target.y += offset * std::sin(goal_yaw);
    return target;
  }

  double computeLidarSafetyScale(
    const rclcpp::Time & stamp,
    double speed,
    double steering) const
  {
    if (!has_scan_ || (stamp - last_scan_time_).seconds() > scan_timeout_sec_) {
      return 0.0;
    }

    const double path_obstacle_distance = computePathObstacleDistance(steering);
    const double obstacle_distance = std::min(front_obstacle_distance_, path_obstacle_distance);
    const double dynamic_stop_distance = std::max(
      obstacle_stop_distance_, std::abs(speed) * dynamic_stop_time_ + dynamic_stop_margin_);

    if (obstacle_distance <= dynamic_stop_distance) {
      return 0.0;
    }
    if (obstacle_distance >= obstacle_slow_distance_) {
      return 1.0;
    }
    return std::clamp(
      (obstacle_distance - dynamic_stop_distance) /
        std::max(obstacle_slow_distance_ - dynamic_stop_distance, 1e-3),
      0.0, 1.0);
  }

  double computePathObstacleDistance(double steering) const
  {
    if (latest_scan_.ranges.empty()) {
      return std::numeric_limits<double>::infinity();
    }

    const double half_width = std::max(0.05, safety_corridor_width_ * 0.5);
    const double curvature = std::abs(steering) < 1e-3 ? 0.0 : std::tan(steering) / wheelbase_;
    double min_path_distance = std::numeric_limits<double>::infinity();
    double angle = latest_scan_.angle_min;

    for (const auto range : latest_scan_.ranges) {
      if (std::isfinite(range) &&
        range >= latest_scan_.range_min &&
        range <= latest_scan_.range_max)
      {
        const double px = static_cast<double>(range) * std::cos(angle);
        const double py = static_cast<double>(range) * std::sin(angle);
        if (px > 0.0) {
          if (std::abs(curvature) < 1e-3) {
            if (std::abs(py) <= half_width) {
              min_path_distance = std::min(min_path_distance, px);
            }
          } else {
            const double radius = 1.0 / curvature;
            const double radial_error =
              std::abs(std::hypot(px, py - radius) - std::abs(radius));
            const double arc_angle =
              std::atan2(px, std::abs(radius) - std::copysign(py, radius));
            if (radial_error <= half_width && arc_angle > 0.0) {
              min_path_distance = std::min(min_path_distance, std::abs(radius) * arc_angle);
            }
          }
        }
      }
      angle += latest_scan_.angle_increment;
    }

    return min_path_distance;
  }

  void publishDriveCommand(
    double speed,
    double steering,
    const rclcpp::Time & stamp,
    const std::string & frame_id)
  {
    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = stamp;
    cmd.header.frame_id = frame_id;
    cmd.drive.steering_angle = steering;
    cmd.drive.speed = speed;
    drive_pub_->publish(cmd);
  }

  void publishTargetMarker(const geometry_msgs::msg::Point & point, const std::string & frame_id)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = frame_id;
    marker.ns = "controller_target";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position = point;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.18;
    marker.scale.y = 0.18;
    marker.scale.z = 0.18;
    marker.color.a = 1.0;
    marker.color.r = 1.0F;
    marker.color.g = 0.2F;
    marker.color.b = 0.2F;
    marker_pub_->publish(marker);
  }

  double wheelbase_{0.189};
  double lookahead_gain_{0.8};
  double min_lookahead_{0.35};
  double max_lookahead_{1.6};
  double steering_limit_rad_{0.85};
  double curvature_feedforward_gain_{1.0};
  double speed_kp_{1.0};
  double speed_ki_{0.05};
  double speed_kd_{0.02};
  double max_speed_{0.65};
  double min_speed_{0.0};
  double stop_distance_{0.25};
  bool stop_at_goal_{false};
  double goal_yaw_tolerance_{0.20};
  double final_heading_control_distance_{0.80};
  double final_heading_lookahead_{0.45};
  double heading_prealign_distance_{1.20};
  double heading_prealign_anchor_distance_{0.65};
  double heading_prealign_yaw_gain_{0.75};
  double final_approach_speed_{0.32};
  double final_approach_min_speed_{0.12};
  bool allow_reverse_{true};
  double max_reverse_speed_{0.18};
  bool use_parking_maneuver_{true};
  double parking_activation_distance_{0.42};
  double parking_anchor_distance_{0.26};
  double parking_entry_margin_{0.04};
  double final_yaw_gain_{1.60};
  double small_yaw_adjustment_threshold_{0.25};
  double large_yaw_adjustment_threshold_{0.70};
  double large_yaw_anchor_distance_{0.60};
  double large_yaw_gain_{1.8};
  double uturn_yaw_threshold_{2.60};
  double uturn_forward_distance_{0.55};
  double uturn_lateral_distance_{0.45};
  double adjustment_hysteresis_{0.18};
  double control_rate_{50.0};

  std::string path_topic_;
  std::string speed_profile_topic_;
  std::string odom_topic_;
  std::string drive_topic_;
  std::string scan_topic_;
  double tf_lookup_timeout_sec_{0.05};
  bool enable_lidar_safety_{false};
  double obstacle_front_angle_rad_{35.0 * M_PI / 180.0};
  double obstacle_stop_distance_{0.35};
  double obstacle_slow_distance_{0.85};
  double scan_timeout_sec_{0.35};
  double safety_corridor_width_{0.32};
  double dynamic_stop_time_{0.45};
  double dynamic_stop_margin_{0.08};

  nav_msgs::msg::Path path_;
  nav_msgs::msg::Odometry odom_;
  std::vector<float> speed_profile_;
  bool has_path_{false};
  bool has_odom_{false};
  bool has_scan_{false};
  sensor_msgs::msg::LaserScan latest_scan_;
  double front_obstacle_distance_{std::numeric_limits<double>::infinity()};
  mutable AdjustmentMode active_adjustment_mode_{AdjustmentMode::Parking};

  double speed_integral_{0.0};
  double last_speed_error_{0.0};
  double commanded_speed_{0.0};
  rclcpp::Time last_control_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr speed_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AckermannControllerNode>());
  rclcpp::shutdown();
  return 0;
}
