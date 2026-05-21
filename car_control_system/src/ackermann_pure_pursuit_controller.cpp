#include "car_control_system/ackermann_pure_pursuit_controller.hpp"

#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace car_control_system
{

void AckermannPurePursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  const std::shared_ptr<tf2_ros::Buffer> tf,
  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  parent_ = parent;
  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock lifecycle node");
  }

  logger_ = node->get_logger();
  clock_ = node->get_clock();

  node->declare_parameter(plugin_name_ + ".wheelbase", wheelbase_);
  node->declare_parameter(plugin_name_ + ".min_lookahead", min_lookahead_);
  node->declare_parameter(plugin_name_ + ".max_lookahead", max_lookahead_);
  node->declare_parameter(plugin_name_ + ".lookahead_gain", lookahead_gain_);
  node->declare_parameter(plugin_name_ + ".max_speed", max_speed_);
  node->declare_parameter(plugin_name_ + ".min_speed", min_speed_);
  node->declare_parameter(plugin_name_ + ".max_reverse_speed", max_reverse_speed_);
  node->declare_parameter(plugin_name_ + ".max_steering_angle", max_steering_angle_);
  node->declare_parameter(plugin_name_ + ".approach_distance", approach_distance_);
  node->declare_parameter(plugin_name_ + ".approach_speed", approach_speed_);
  node->declare_parameter(plugin_name_ + ".goal_xy_tolerance", goal_xy_tolerance_);
  node->declare_parameter(plugin_name_ + ".goal_yaw_tolerance", goal_yaw_tolerance_);
  node->declare_parameter(plugin_name_ + ".final_heading_lookahead", final_heading_lookahead_);
  node->declare_parameter(plugin_name_ + ".heading_prealign_distance", heading_prealign_distance_);
  node->declare_parameter(
    plugin_name_ + ".heading_prealign_anchor_distance",
    heading_prealign_anchor_distance_);
  node->declare_parameter(plugin_name_ + ".heading_prealign_yaw_gain", heading_prealign_yaw_gain_);
  node->declare_parameter(plugin_name_ + ".max_lateral_accel", max_lateral_accel_);
  node->declare_parameter(
    plugin_name_ + ".curvature_slowdown_min_speed",
    curvature_slowdown_min_speed_);
  node->declare_parameter(plugin_name_ + ".heading_slowdown_gain", heading_slowdown_gain_);
  node->declare_parameter(
    plugin_name_ + ".precision_adjustment_distance",
    precision_adjustment_distance_);
  node->declare_parameter(plugin_name_ + ".terminal_mode_lock_distance", terminal_mode_lock_distance_);
  node->declare_parameter(
    plugin_name_ + ".rotate_in_place_angular_threshold",
    rotate_in_place_angular_threshold_);
  node->declare_parameter(plugin_name_ + ".reverse_angle_threshold", reverse_angle_threshold_);
  node->declare_parameter(plugin_name_ + ".reverse_penalty", reverse_penalty_);
  node->declare_parameter(plugin_name_ + ".parking_activation_distance", parking_activation_distance_);
  node->declare_parameter(plugin_name_ + ".parking_anchor_distance", parking_anchor_distance_);
  node->declare_parameter(plugin_name_ + ".parking_entry_margin", parking_entry_margin_);
  node->declare_parameter(plugin_name_ + ".final_yaw_gain", final_yaw_gain_);
  node->declare_parameter(
    plugin_name_ + ".small_yaw_adjustment_threshold",
    small_yaw_adjustment_threshold_);
  node->declare_parameter(
    plugin_name_ + ".large_yaw_adjustment_threshold",
    large_yaw_adjustment_threshold_);
  node->declare_parameter(plugin_name_ + ".large_yaw_anchor_distance", large_yaw_anchor_distance_);
  node->declare_parameter(plugin_name_ + ".large_yaw_gain", large_yaw_gain_);
  node->declare_parameter(plugin_name_ + ".uturn_yaw_threshold", uturn_yaw_threshold_);
  node->declare_parameter(plugin_name_ + ".uturn_forward_distance", uturn_forward_distance_);
  node->declare_parameter(plugin_name_ + ".uturn_lateral_distance", uturn_lateral_distance_);
  node->declare_parameter(plugin_name_ + ".adjustment_hysteresis", adjustment_hysteresis_);
  node->declare_parameter(plugin_name_ + ".use_parking_maneuver", use_parking_maneuver_);
  node->declare_parameter(plugin_name_ + ".allow_reverse", allow_reverse_);
  node->declare_parameter(plugin_name_ + ".reverse_tracking_enabled", reverse_tracking_enabled_);
  node->declare_parameter(plugin_name_ + ".collision_check_enabled", collision_check_enabled_);
  node->declare_parameter(plugin_name_ + ".treat_unknown_as_obstacle", treat_unknown_as_obstacle_);
  node->declare_parameter(plugin_name_ + ".collision_time_horizon", collision_time_horizon_);
  node->declare_parameter(
    plugin_name_ + ".collision_simulation_time_step", collision_simulation_time_step_);
  node->declare_parameter(plugin_name_ + ".collision_stop_distance", collision_stop_distance_);
  node->declare_parameter(plugin_name_ + ".collision_slow_distance", collision_slow_distance_);
  node->declare_parameter(plugin_name_ + ".footprint_collision_radius", footprint_collision_radius_);
  node->declare_parameter(plugin_name_ + ".collision_cost_threshold", collision_cost_threshold_);
  node->declare_parameter(plugin_name_ + ".reverse_escape_enabled", reverse_escape_enabled_);
  node->declare_parameter(plugin_name_ + ".reverse_escape_speed", reverse_escape_speed_);
  node->declare_parameter(
    plugin_name_ + ".reverse_escape_min_clearance_scale",
    reverse_escape_min_clearance_scale_);
  node->declare_parameter(plugin_name_ + ".command_smoothing_enabled", command_smoothing_enabled_);
  node->declare_parameter(plugin_name_ + ".max_speed_step", max_speed_step_);
  node->declare_parameter(plugin_name_ + ".max_curvature_step", max_curvature_step_);
  node->declare_parameter(
    plugin_name_ + ".racing_curvature_preview_distance",
    racing_curvature_preview_distance_);

  node->get_parameter(plugin_name_ + ".wheelbase", wheelbase_);
  node->get_parameter(plugin_name_ + ".min_lookahead", min_lookahead_);
  node->get_parameter(plugin_name_ + ".max_lookahead", max_lookahead_);
  node->get_parameter(plugin_name_ + ".lookahead_gain", lookahead_gain_);
  node->get_parameter(plugin_name_ + ".max_speed", max_speed_);
  node->get_parameter(plugin_name_ + ".min_speed", min_speed_);
  node->get_parameter(plugin_name_ + ".max_reverse_speed", max_reverse_speed_);
  node->get_parameter(plugin_name_ + ".max_steering_angle", max_steering_angle_);
  node->get_parameter(plugin_name_ + ".approach_distance", approach_distance_);
  node->get_parameter(plugin_name_ + ".approach_speed", approach_speed_);
  node->get_parameter(plugin_name_ + ".goal_xy_tolerance", goal_xy_tolerance_);
  node->get_parameter(plugin_name_ + ".goal_yaw_tolerance", goal_yaw_tolerance_);
  node->get_parameter(plugin_name_ + ".final_heading_lookahead", final_heading_lookahead_);
  node->get_parameter(plugin_name_ + ".heading_prealign_distance", heading_prealign_distance_);
  node->get_parameter(
    plugin_name_ + ".heading_prealign_anchor_distance",
    heading_prealign_anchor_distance_);
  node->get_parameter(plugin_name_ + ".heading_prealign_yaw_gain", heading_prealign_yaw_gain_);
  node->get_parameter(plugin_name_ + ".max_lateral_accel", max_lateral_accel_);
  node->get_parameter(
    plugin_name_ + ".curvature_slowdown_min_speed",
    curvature_slowdown_min_speed_);
  node->get_parameter(plugin_name_ + ".heading_slowdown_gain", heading_slowdown_gain_);
  node->get_parameter(
    plugin_name_ + ".precision_adjustment_distance",
    precision_adjustment_distance_);
  node->get_parameter(plugin_name_ + ".terminal_mode_lock_distance", terminal_mode_lock_distance_);
  node->get_parameter(
    plugin_name_ + ".rotate_in_place_angular_threshold",
    rotate_in_place_angular_threshold_);
  node->get_parameter(plugin_name_ + ".reverse_angle_threshold", reverse_angle_threshold_);
  node->get_parameter(plugin_name_ + ".reverse_penalty", reverse_penalty_);
  node->get_parameter(plugin_name_ + ".parking_activation_distance", parking_activation_distance_);
  node->get_parameter(plugin_name_ + ".parking_anchor_distance", parking_anchor_distance_);
  node->get_parameter(plugin_name_ + ".parking_entry_margin", parking_entry_margin_);
  node->get_parameter(plugin_name_ + ".final_yaw_gain", final_yaw_gain_);
  node->get_parameter(
    plugin_name_ + ".small_yaw_adjustment_threshold",
    small_yaw_adjustment_threshold_);
  node->get_parameter(
    plugin_name_ + ".large_yaw_adjustment_threshold",
    large_yaw_adjustment_threshold_);
  node->get_parameter(plugin_name_ + ".large_yaw_anchor_distance", large_yaw_anchor_distance_);
  node->get_parameter(plugin_name_ + ".large_yaw_gain", large_yaw_gain_);
  node->get_parameter(plugin_name_ + ".uturn_yaw_threshold", uturn_yaw_threshold_);
  node->get_parameter(plugin_name_ + ".uturn_forward_distance", uturn_forward_distance_);
  node->get_parameter(plugin_name_ + ".uturn_lateral_distance", uturn_lateral_distance_);
  node->get_parameter(plugin_name_ + ".adjustment_hysteresis", adjustment_hysteresis_);
  node->get_parameter(plugin_name_ + ".use_parking_maneuver", use_parking_maneuver_);
  node->get_parameter(plugin_name_ + ".allow_reverse", allow_reverse_);
  node->get_parameter(plugin_name_ + ".reverse_tracking_enabled", reverse_tracking_enabled_);
  node->get_parameter(plugin_name_ + ".collision_check_enabled", collision_check_enabled_);
  node->get_parameter(plugin_name_ + ".treat_unknown_as_obstacle", treat_unknown_as_obstacle_);
  node->get_parameter(plugin_name_ + ".collision_time_horizon", collision_time_horizon_);
  node->get_parameter(
    plugin_name_ + ".collision_simulation_time_step", collision_simulation_time_step_);
  node->get_parameter(plugin_name_ + ".collision_stop_distance", collision_stop_distance_);
  node->get_parameter(plugin_name_ + ".collision_slow_distance", collision_slow_distance_);
  node->get_parameter(plugin_name_ + ".footprint_collision_radius", footprint_collision_radius_);
  node->get_parameter(plugin_name_ + ".collision_cost_threshold", collision_cost_threshold_);
  node->get_parameter(plugin_name_ + ".reverse_escape_enabled", reverse_escape_enabled_);
  node->get_parameter(plugin_name_ + ".reverse_escape_speed", reverse_escape_speed_);
  node->get_parameter(
    plugin_name_ + ".reverse_escape_min_clearance_scale",
    reverse_escape_min_clearance_scale_);
  node->get_parameter(plugin_name_ + ".command_smoothing_enabled", command_smoothing_enabled_);
  node->get_parameter(plugin_name_ + ".max_speed_step", max_speed_step_);
  node->get_parameter(plugin_name_ + ".max_curvature_step", max_curvature_step_);
  node->get_parameter(
    plugin_name_ + ".racing_curvature_preview_distance",
    racing_curvature_preview_distance_);

  min_lookahead_ = std::max(0.05, min_lookahead_);
  max_lookahead_ = std::max(min_lookahead_, max_lookahead_);
  wheelbase_ = std::max(0.05, wheelbase_);
  heading_prealign_distance_ = std::max(approach_distance_, heading_prealign_distance_);
  heading_prealign_anchor_distance_ =
    std::max(final_heading_lookahead_, heading_prealign_anchor_distance_);
  heading_prealign_yaw_gain_ = std::clamp(heading_prealign_yaw_gain_, 0.0, 2.0);
  max_lateral_accel_ = std::max(0.10, max_lateral_accel_);
  curvature_slowdown_min_speed_ =
    std::clamp(curvature_slowdown_min_speed_, min_speed_, max_speed_);
  heading_slowdown_gain_ = std::clamp(heading_slowdown_gain_, 0.0, 2.0);
  precision_adjustment_distance_ =
    std::clamp(precision_adjustment_distance_, goal_xy_tolerance_, approach_distance_);
  terminal_mode_lock_distance_ =
    std::clamp(terminal_mode_lock_distance_, 0.02, precision_adjustment_distance_);
  reverse_angle_threshold_ = std::clamp(reverse_angle_threshold_, 0.1, M_PI);
  parking_activation_distance_ = std::max(goal_xy_tolerance_, parking_activation_distance_);
  parking_anchor_distance_ = std::max(0.05, parking_anchor_distance_);
  large_yaw_anchor_distance_ = std::max(parking_anchor_distance_, large_yaw_anchor_distance_);
  small_yaw_adjustment_threshold_ =
    std::clamp(small_yaw_adjustment_threshold_, goal_yaw_tolerance_, M_PI);
  large_yaw_adjustment_threshold_ =
    std::clamp(large_yaw_adjustment_threshold_, small_yaw_adjustment_threshold_, M_PI);
  uturn_yaw_threshold_ = std::clamp(uturn_yaw_threshold_, large_yaw_adjustment_threshold_, M_PI);
  uturn_forward_distance_ = std::max(0.20, uturn_forward_distance_);
  uturn_lateral_distance_ = std::max(0.15, uturn_lateral_distance_);
  adjustment_hysteresis_ = std::clamp(adjustment_hysteresis_, 0.02, 0.40);
  collision_time_horizon_ = std::clamp(collision_time_horizon_, 0.2, 3.0);
  collision_simulation_time_step_ = std::clamp(collision_simulation_time_step_, 0.02, 0.20);
  collision_stop_distance_ = std::clamp(collision_stop_distance_, 0.02, collision_time_horizon_ * max_speed_);
  collision_slow_distance_ = std::max(collision_stop_distance_ + 0.05, collision_slow_distance_);
  footprint_collision_radius_ = std::max(0.05, footprint_collision_radius_);
  collision_cost_threshold_ = std::clamp(
    collision_cost_threshold_, 1, static_cast<int>(nav2_costmap_2d::LETHAL_OBSTACLE));
  reverse_escape_speed_ = std::clamp(reverse_escape_speed_, 0.03, max_reverse_speed_);
  reverse_escape_min_clearance_scale_ = std::clamp(reverse_escape_min_clearance_scale_, 0.1, 1.0);
  max_speed_step_ = std::clamp(max_speed_step_, 0.02, max_speed_);
  max_curvature_step_ = std::clamp(max_curvature_step_, 0.20, 10.0);
  racing_curvature_preview_distance_ =
    std::clamp(racing_curvature_preview_distance_, min_lookahead_, 2.0);
  current_speed_limit_ = max_speed_;
}

void AckermannPurePursuitController::cleanup()
{
  global_plan_.poses.clear();
}

void AckermannPurePursuitController::activate()
{
}

void AckermannPurePursuitController::deactivate()
{
}

geometry_msgs::msg::TwistStamped AckermannPurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /* goal_checker */)
{
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = pose.header.frame_id;

  if (global_plan_.poses.empty()) {
    return cmd;
  }

  const auto plan = transformPlanToFrame(pose.header.frame_id);
  if (plan.poses.empty()) {
    return cmd;
  }

  const double x = pose.pose.position.x;
  const double y = pose.pose.position.y;
  const double yaw = getYaw(pose.pose);
  const auto & goal = plan.poses.back().pose;
  const double goal_distance = distanceToGoal(plan, x, y);
  const double goal_yaw_error = normalizeAngle(getYaw(goal) - yaw);

  if (goal_distance <= goal_xy_tolerance_ && std::abs(goal_yaw_error) <= goal_yaw_tolerance_) {
    return cmd;
  }

  const size_t nearest = findNearestIndex(plan, x, y);
  const double lookahead = std::clamp(
    min_lookahead_ + lookahead_gain_ * std::abs(velocity.linear.x),
    min_lookahead_, max_lookahead_);
  const auto drive_mode = selectDriveMode(goal_distance, std::abs(goal_yaw_error));

  geometry_msgs::msg::Point target;
  CommandCandidate command;
  double target_speed = current_speed_limit_;
  if (drive_mode == DriveMode::Precision) {
    const double goal_yaw = getYaw(goal);
    target = goal.position;
    target.x += final_heading_lookahead_ * std::cos(goal_yaw);
    target.y += final_heading_lookahead_ * std::sin(goal_yaw);
    const double ratio = std::clamp(goal_distance / std::max(approach_distance_, 1e-3), 0.0, 1.0);
    target_speed = std::min(target_speed, min_speed_ + (approach_speed_ - min_speed_) * ratio);
    if (use_parking_maneuver_ && allow_reverse_ && goal_distance < parking_activation_distance_) {
      command = chooseParkingCommand(
        goal, x, y, yaw, std::max(min_speed_, target_speed), goal_yaw_error);
    } else {
      command = chooseFinalHeadingCommand(
        goal, x, y, yaw, std::max(min_speed_, target_speed), goal_yaw_error);
    }
  } else if (drive_mode == DriveMode::Terminal) {
    const double goal_yaw = getYaw(goal);
    target = goal.position;
    target.x += final_heading_lookahead_ * std::cos(goal_yaw);
    target.y += final_heading_lookahead_ * std::sin(goal_yaw);
    const double ratio = std::clamp(goal_distance / std::max(approach_distance_, 1e-3), 0.0, 1.0);
    target_speed = std::min(target_speed, approach_speed_ + (max_speed_ - approach_speed_) * ratio);
    command = chooseFinalHeadingCommand(
      goal, x, y, yaw, std::max(min_speed_, target_speed), goal_yaw_error);
  } else if (drive_mode == DriveMode::PreAlign) {
    target = pointAlongGoalHeading(goal, -heading_prealign_anchor_distance_);
    const double prealign_ratio = std::clamp(
      (goal_distance - approach_distance_) /
        std::max(heading_prealign_distance_ - approach_distance_, 1e-3),
      0.0,
      1.0);
    target_speed = std::min(
      target_speed,
      approach_speed_ + (max_speed_ - approach_speed_) * prealign_ratio);
    command = makeCandidate(
      target,
      x,
      y,
      yaw,
      std::max(min_speed_, target_speed),
      std::clamp(goal_distance * 0.55, min_lookahead_, max_lookahead_));
    command.curvature = addYawCorrection(
      command.curvature,
      command.speed,
      goal_yaw_error,
      heading_prealign_yaw_gain_);
  } else {
    const size_t target_idx = findLookaheadIndex(plan, nearest, lookahead);
    target = plan.poses[target_idx].pose.position;
    const double preview_curvature = estimateForwardCurvature(
      plan, nearest, racing_curvature_preview_distance_);
    const double racing_speed = computeRacingSpeed(
      preview_curvature,
      normalizeAngle(std::atan2(target.y - y, target.x - x) - yaw),
      target_speed);
    command = chooseTrackingCommand(
      target, x, y, yaw, std::max(min_speed_, racing_speed), lookahead);
  }

  const double collision_scale = collisionVelocityScale(
    x, y, yaw, command.speed, command.curvature);
  const bool collision_blocked = collision_scale <= 0.0;
  if (collision_blocked) {
    const double reverse_clearance = collisionVelocityScale(
      x, y, yaw, -reverse_escape_speed_, 0.0);
    if (allow_reverse_ && reverse_escape_enabled_ &&
      reverse_clearance >= reverse_escape_min_clearance_scale_)
    {
      command.speed = -reverse_escape_speed_;
      command.curvature = 0.0;
    } else {
      command.speed = 0.0;
      command.curvature = 0.0;
    }
  } else if (collision_scale < 1.0) {
    command.speed *= collision_scale;
  }

  if (command_smoothing_enabled_ && !collision_blocked) {
    const auto now = clock_->now();
    double scale = 1.0;
    if (last_command_time_.nanoseconds() > 0) {
      scale = std::clamp((now - last_command_time_).seconds() * 40.0, 0.5, 2.0);
    }
    command.speed = std::clamp(
      command.speed,
      last_command_speed_ - max_speed_step_ * scale,
      last_command_speed_ + max_speed_step_ * scale);
    command.curvature = std::clamp(
      command.curvature,
      last_command_curvature_ - max_curvature_step_ * scale,
      last_command_curvature_ + max_curvature_step_ * scale);
    last_command_time_ = now;
  } else {
    last_command_time_ = clock_->now();
  }

  if (std::abs(command.speed * command.curvature) < rotate_in_place_angular_threshold_ &&
    !collision_blocked &&
    drive_mode == DriveMode::Precision &&
    goal_distance <= goal_xy_tolerance_ &&
    std::abs(goal_yaw_error) > goal_yaw_tolerance_)
  {
    const double final_speed = allow_reverse_ ? -max_reverse_speed_ : min_speed_;
    const double final_curvature = std::copysign(
      std::tan(max_steering_angle_) / wheelbase_,
      final_speed < 0.0 ? -goal_yaw_error : goal_yaw_error);
    command.speed = final_speed;
    command.curvature = final_curvature;
  }

  last_command_speed_ = command.speed;
  last_command_curvature_ = command.curvature;

  cmd.twist.linear.x = command.speed;
  cmd.twist.angular.z = command.speed * command.curvature;

  return cmd;
}

void AckermannPurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  active_drive_mode_ = DriveMode::Racing;
  last_command_speed_ = 0.0;
  last_command_curvature_ = 0.0;
  last_command_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void AckermannPurePursuitController::setSpeedLimit(
  const double & speed_limit,
  const bool & percentage)
{
  if (speed_limit <= 0.0) {
    current_speed_limit_ = max_speed_;
    return;
  }

  if (percentage) {
    current_speed_limit_ = max_speed_ * std::clamp(speed_limit, 0.0, 100.0) / 100.0;
  } else {
    current_speed_limit_ = std::min(max_speed_, speed_limit);
  }
}

double AckermannPurePursuitController::normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

double AckermannPurePursuitController::getYaw(const geometry_msgs::msg::Pose & pose)
{
  const double qx = pose.orientation.x;
  const double qy = pose.orientation.y;
  const double qz = pose.orientation.z;
  const double qw = pose.orientation.w;
  return std::atan2(
    2.0 * (qw * qz + qx * qy),
    1.0 - 2.0 * (qy * qy + qz * qz));
}

nav_msgs::msg::Path AckermannPurePursuitController::transformPlanToFrame(
  const std::string & target_frame) const
{
  if (global_plan_.header.frame_id == target_frame || target_frame.empty()) {
    return global_plan_;
  }

  nav_msgs::msg::Path transformed;
  transformed.header = global_plan_.header;
  transformed.header.frame_id = target_frame;
  transformed.poses.reserve(global_plan_.poses.size());

  for (const auto & pose : global_plan_.poses) {
    try {
      transformed.poses.push_back(tf_->transform(pose, target_frame));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "Failed to transform global plan from %s to %s: %s",
        pose.header.frame_id.c_str(), target_frame.c_str(), ex.what());
      transformed.poses.clear();
      return transformed;
    }
  }
  return transformed;
}

size_t AckermannPurePursuitController::findNearestIndex(
  const nav_msgs::msg::Path & plan,
  double x,
  double y) const
{
  size_t nearest = 0;
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < plan.poses.size(); ++i) {
    const auto & p = plan.poses[i].pose.position;
    const double dist = std::hypot(p.x - x, p.y - y);
    if (dist < best) {
      best = dist;
      nearest = i;
    }
  }
  return nearest;
}

size_t AckermannPurePursuitController::findLookaheadIndex(
  const nav_msgs::msg::Path & plan,
  size_t start_idx,
  double lookahead) const
{
  double travelled = 0.0;
  for (size_t i = start_idx + 1; i < plan.poses.size(); ++i) {
    const auto & prev = plan.poses[i - 1].pose.position;
    const auto & curr = plan.poses[i].pose.position;
    travelled += std::hypot(curr.x - prev.x, curr.y - prev.y);
    if (travelled >= lookahead) {
      return i;
    }
  }
  return plan.poses.size() - 1;
}

double AckermannPurePursuitController::distanceToGoal(
  const nav_msgs::msg::Path & plan,
  double x,
  double y) const
{
  const auto & p = plan.poses.back().pose.position;
  return std::hypot(p.x - x, p.y - y);
}

double AckermannPurePursuitController::estimatePathCurvature(
  const nav_msgs::msg::Path & plan,
  size_t idx) const
{
  if (idx == 0 || idx + 1 >= plan.poses.size()) {
    return 0.0;
  }

  const auto & p0 = plan.poses[idx - 1].pose.position;
  const auto & p1 = plan.poses[idx].pose.position;
  const auto & p2 = plan.poses[idx + 1].pose.position;
  const double a = std::hypot(p1.x - p0.x, p1.y - p0.y);
  const double b = std::hypot(p2.x - p1.x, p2.y - p1.y);
  const double c = std::hypot(p2.x - p0.x, p2.y - p0.y);
  const double area2 =
    p0.x * (p1.y - p2.y) + p1.x * (p2.y - p0.y) + p2.x * (p0.y - p1.y);
  const double denom = a * b * c;
  return std::abs(denom) < 1e-6 ? 0.0 : 2.0 * area2 / denom;
}

double AckermannPurePursuitController::estimateForwardCurvature(
  const nav_msgs::msg::Path & plan,
  size_t start_idx,
  double preview_distance) const
{
  double travelled = 0.0;
  double max_abs_curvature = std::abs(estimatePathCurvature(plan, start_idx));
  for (size_t i = start_idx + 1; i + 1 < plan.poses.size(); ++i) {
    const auto & prev = plan.poses[i - 1].pose.position;
    const auto & curr = plan.poses[i].pose.position;
    travelled += std::hypot(curr.x - prev.x, curr.y - prev.y);
    max_abs_curvature = std::max(max_abs_curvature, std::abs(estimatePathCurvature(plan, i)));
    if (travelled >= preview_distance) {
      break;
    }
  }
  return max_abs_curvature;
}

double AckermannPurePursuitController::computeRacingSpeed(
  double curvature,
  double heading_error,
  double speed_limit) const
{
  const double curvature_abs = std::max(0.02, std::abs(curvature));
  const double corner_speed = std::sqrt(max_lateral_accel_ / curvature_abs);
  const double heading_scale =
    std::clamp(1.0 - heading_slowdown_gain_ * std::abs(heading_error), 0.45, 1.0);
  return std::clamp(
    std::min(speed_limit, corner_speed) * heading_scale,
    curvature_slowdown_min_speed_,
    speed_limit);
}

AckermannPurePursuitController::DriveMode AckermannPurePursuitController::selectDriveMode(
  double goal_distance,
  double yaw_error_abs) const
{
  if (active_drive_mode_ == DriveMode::Precision &&
    goal_distance < precision_adjustment_distance_ + terminal_mode_lock_distance_ &&
    yaw_error_abs > goal_yaw_tolerance_)
  {
    return active_drive_mode_;
  }

  if (goal_distance <= precision_adjustment_distance_ &&
    yaw_error_abs > goal_yaw_tolerance_)
  {
    active_drive_mode_ = DriveMode::Precision;
  } else if (goal_distance < approach_distance_) {
    active_drive_mode_ = DriveMode::Terminal;
  } else if (goal_distance < heading_prealign_distance_) {
    active_drive_mode_ = DriveMode::PreAlign;
  } else {
    active_drive_mode_ = DriveMode::Racing;
  }
  return active_drive_mode_;
}

AckermannPurePursuitController::CommandCandidate AckermannPurePursuitController::makeCandidate(
  const geometry_msgs::msg::Point & target,
  double x,
  double y,
  double yaw,
  double speed,
  double /* lookahead */) const
{
  const double dx = target.x - x;
  const double dy = target.y - y;
  const double target_distance = std::hypot(dx, dy);
  const double alpha = normalizeAngle(std::atan2(dy, dx) - yaw);
  CommandCandidate candidate;
  candidate.speed = speed;
  candidate.curvature = curvatureCommand(alpha, std::max(target_distance, min_lookahead_));
  candidate.heading_error = alpha;
  candidate.score = std::abs(alpha);
  return candidate;
}

AckermannPurePursuitController::CommandCandidate AckermannPurePursuitController::chooseTrackingCommand(
  const geometry_msgs::msg::Point & target,
  double x,
  double y,
  double yaw,
  double speed,
  double lookahead) const
{
  auto forward = makeCandidate(target, x, y, yaw, speed, lookahead);
  if (!allow_reverse_ ||
    !reverse_tracking_enabled_ ||
    std::abs(forward.heading_error) < reverse_angle_threshold_)
  {
    return forward;
  }

  auto reverse = makeCandidate(target, x, y, yaw, -std::min(max_reverse_speed_, speed), lookahead);
  reverse.curvature = curvatureCommand(normalizeAngle(reverse.heading_error + M_PI), lookahead);
  reverse.score = std::abs(normalizeAngle(reverse.heading_error + M_PI)) + reverse_penalty_;

  return reverse.score < forward.score ? reverse : forward;
}

AckermannPurePursuitController::CommandCandidate AckermannPurePursuitController::chooseFinalHeadingCommand(
  const geometry_msgs::msg::Pose & goal,
  double x,
  double y,
  double yaw,
  double speed,
  double goal_yaw_error) const
{
  const double goal_yaw = getYaw(goal);

  geometry_msgs::msg::Point forward_target = goal.position;
  forward_target.x += final_heading_lookahead_ * std::cos(goal_yaw);
  forward_target.y += final_heading_lookahead_ * std::sin(goal_yaw);
  auto forward = makeCandidate(
    forward_target, x, y, yaw, speed, std::max(final_heading_lookahead_, min_lookahead_));
  forward.score = std::abs(goal_yaw_error) + 0.4 * std::abs(forward.heading_error);

  if (!allow_reverse_) {
    return forward;
  }

  geometry_msgs::msg::Point reverse_target = goal.position;
  reverse_target.x -= final_heading_lookahead_ * std::cos(goal_yaw);
  reverse_target.y -= final_heading_lookahead_ * std::sin(goal_yaw);
  auto reverse = makeCandidate(
    reverse_target, x, y, yaw, -std::min(max_reverse_speed_, speed),
    std::max(final_heading_lookahead_, min_lookahead_));
  reverse.curvature = curvatureCommand(
    normalizeAngle(reverse.heading_error + M_PI),
    std::max(final_heading_lookahead_, min_lookahead_));
  reverse.score =
    std::abs(goal_yaw_error) + 0.4 * std::abs(normalizeAngle(reverse.heading_error + M_PI)) +
    reverse_penalty_;

  if (std::abs(goal_yaw_error) > goal_yaw_tolerance_) {
    return reverse.score < forward.score ? reverse : forward;
  }
  return forward;
}

AckermannPurePursuitController::CommandCandidate AckermannPurePursuitController::chooseParkingCommand(
  const geometry_msgs::msg::Pose & goal,
  double x,
  double y,
  double yaw,
  double speed,
  double goal_yaw_error) const
{
  const double goal_yaw = getYaw(goal);
  const double dx = x - goal.position.x;
  const double dy = y - goal.position.y;
  const double longitudinal_error = dx * std::cos(goal_yaw) + dy * std::sin(goal_yaw);
  const double lateral_error = -dx * std::sin(goal_yaw) + dy * std::cos(goal_yaw);
  const double parking_lookahead = std::max(final_heading_lookahead_, min_lookahead_);
  const double reverse_speed = -std::min(max_reverse_speed_, std::max(min_speed_, speed));
  const double forward_speed = std::min(approach_speed_, std::max(min_speed_, speed));
  const double yaw_error_abs = std::abs(goal_yaw_error);
  const auto adjustment_mode = selectAdjustmentMode(yaw_error_abs);

  if (adjustment_mode == AdjustmentMode::UTurn && yaw_error_abs > uturn_yaw_threshold_) {
    const double turn_direction = goal_yaw_error >= 0.0 ? 1.0 : -1.0;
    auto forward = makeCandidate(
      pointAlongVehicleArc(
        x, y, yaw, uturn_forward_distance_, uturn_lateral_distance_, turn_direction),
      x, y, yaw, forward_speed, std::max(uturn_forward_distance_, parking_lookahead));
    forward.curvature = std::clamp(
      std::tan(max_steering_angle_) / wheelbase_ * turn_direction,
      -std::tan(max_steering_angle_) / wheelbase_,
      std::tan(max_steering_angle_) / wheelbase_);
    forward.curvature = addYawCorrection(
      forward.curvature, forward.speed, goal_yaw_error, large_yaw_gain_);
    forward.score = yaw_error_abs + std::abs(lateral_error);
    return forward;
  }

  if (adjustment_mode == AdjustmentMode::PullOut) {
    const double distance_scale = std::clamp(
      yaw_error_abs / M_PI,
      0.0,
      1.0);
    const double pull_out_distance =
      large_yaw_anchor_distance_ + distance_scale * parking_anchor_distance_;
    auto forward = makeCandidate(
      pointAlongGoalHeading(goal, pull_out_distance), x, y, yaw,
      forward_speed, std::max(pull_out_distance, parking_lookahead));
    forward.curvature = addYawCorrection(
      forward.curvature, forward.speed, goal_yaw_error, large_yaw_gain_);
    forward.score =
      yaw_error_abs + 0.5 * std::abs(lateral_error) + 0.2 * std::abs(longitudinal_error);
    return forward;
  }

  if (longitudinal_error < -parking_anchor_distance_ - parking_entry_margin_) {
    auto forward = makeCandidate(
      pointAlongGoalHeading(goal, final_heading_lookahead_), x, y, yaw,
      forward_speed, parking_lookahead);
    forward.curvature = addYawCorrection(
      forward.curvature, forward.speed, goal_yaw_error, final_yaw_gain_);
    forward.score = std::abs(goal_yaw_error) + 0.6 * std::abs(lateral_error);
    return forward;
  }

  const double anchor_distance = yaw_error_abs < small_yaw_adjustment_threshold_ ?
    std::max(0.16, parking_anchor_distance_ * 0.65) :
    parking_anchor_distance_;

  auto reverse = makeCandidate(
    pointAlongGoalHeading(goal, -anchor_distance), x, y, yaw,
    reverse_speed, parking_lookahead);
  reverse.curvature = curvatureCommand(
    normalizeAngle(reverse.heading_error + M_PI), parking_lookahead);
  reverse.curvature = addYawCorrection(
    reverse.curvature, reverse.speed, goal_yaw_error, final_yaw_gain_);
  reverse.score =
    std::abs(goal_yaw_error) + 0.8 * std::abs(lateral_error) +
    0.3 * std::abs(std::min(0.0, longitudinal_error));

  if (std::abs(lateral_error) < goal_xy_tolerance_ &&
    std::abs(goal_yaw_error) < 2.0 * goal_yaw_tolerance_ &&
    std::abs(longitudinal_error) < goal_xy_tolerance_)
  {
    reverse.speed = std::copysign(min_speed_, reverse.speed);
  }

  return reverse;
}

AckermannPurePursuitController::AdjustmentMode AckermannPurePursuitController::selectAdjustmentMode(
  double yaw_error_abs) const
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

geometry_msgs::msg::Point AckermannPurePursuitController::pointAlongVehicleArc(
  double x,
  double y,
  double yaw,
  double forward_distance,
  double lateral_distance,
  double direction) const
{
  geometry_msgs::msg::Point point;
  point.x = x + forward_distance * std::cos(yaw) - direction * lateral_distance * std::sin(yaw);
  point.y = y + forward_distance * std::sin(yaw) + direction * lateral_distance * std::cos(yaw);
  return point;
}

geometry_msgs::msg::Point AckermannPurePursuitController::pointAlongGoalHeading(
  const geometry_msgs::msg::Pose & goal,
  double offset) const
{
  const double goal_yaw = getYaw(goal);
  geometry_msgs::msg::Point point = goal.position;
  point.x += offset * std::cos(goal_yaw);
  point.y += offset * std::sin(goal_yaw);
  return point;
}

double AckermannPurePursuitController::addYawCorrection(
  double curvature,
  double speed,
  double goal_yaw_error,
  double yaw_gain) const
{
  const double max_curvature = std::tan(max_steering_angle_) / wheelbase_;
  const double speed_sign = speed < 0.0 ? -1.0 : 1.0;
  const double yaw_curvature = speed_sign * yaw_gain * goal_yaw_error;
  return std::clamp(curvature + yaw_curvature, -max_curvature, max_curvature);
}

double AckermannPurePursuitController::curvatureCommand(double alpha, double lookahead) const
{
  double curvature = 2.0 * std::sin(alpha) / std::max(lookahead, 1e-3);
  const double max_curvature = std::tan(max_steering_angle_) / wheelbase_;
  return std::clamp(curvature, -max_curvature, max_curvature);
}

double AckermannPurePursuitController::collisionVelocityScale(
  double x,
  double y,
  double yaw,
  double speed,
  double curvature) const
{
  if (!collision_check_enabled_ || !costmap_ros_ || std::abs(speed) < 1e-4) {
    return 1.0;
  }

  double sim_x = x;
  double sim_y = y;
  double sim_yaw = yaw;
  const double abs_speed = std::abs(speed);
  const int steps = std::max(
    1, static_cast<int>(std::ceil(collision_time_horizon_ / collision_simulation_time_step_)));

  for (int i = 1; i <= steps; ++i) {
    sim_x += speed * std::cos(sim_yaw) * collision_simulation_time_step_;
    sim_y += speed * std::sin(sim_yaw) * collision_simulation_time_step_;
    sim_yaw = normalizeAngle(
      sim_yaw + speed * curvature * collision_simulation_time_step_);

    if (!isFootprintSafe(sim_x, sim_y)) {
      const double distance = abs_speed * collision_simulation_time_step_ * i;
      if (distance <= collision_stop_distance_) {
        return 0.0;
      }
      return std::clamp(
        (distance - collision_stop_distance_) /
          std::max(collision_slow_distance_ - collision_stop_distance_, 1e-3),
        0.0,
        1.0);
    }
  }

  return 1.0;
}

bool AckermannPurePursuitController::isFootprintSafe(double x, double y) const
{
  const auto * costmap = costmap_ros_->getCostmap();
  if (costmap == nullptr) {
    return true;
  }

  const double r = footprint_collision_radius_;
  const std::array<std::pair<double, double>, 9> samples = {{
    {0.0, 0.0},
    {r, 0.0},
    {-r, 0.0},
    {0.0, r},
    {0.0, -r},
    {0.707 * r, 0.707 * r},
    {0.707 * r, -0.707 * r},
    {-0.707 * r, 0.707 * r},
    {-0.707 * r, -0.707 * r},
  }};

  for (const auto & sample : samples) {
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!costmap->worldToMap(x + sample.first, y + sample.second, mx, my)) {
      return false;
    }

    const unsigned char cost = costmap->getCost(mx, my);
    if (cost == nav2_costmap_2d::NO_INFORMATION) {
      if (treat_unknown_as_obstacle_) {
        return false;
      }
      continue;
    }
    if (cost >= static_cast<unsigned char>(collision_cost_threshold_)) {
      return false;
    }
  }

  return true;
}

}  // namespace car_control_system

PLUGINLIB_EXPORT_CLASS(
  car_control_system::AckermannPurePursuitController,
  nav2_core::Controller)
