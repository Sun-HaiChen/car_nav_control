#ifndef CAR_CONTROL_SYSTEM__ACKERMANN_PURE_PURSUIT_CONTROLLER_HPP_
#define CAR_CONTROL_SYSTEM__ACKERMANN_PURE_PURSUIT_CONTROLLER_HPP_

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/goal_checker.hpp>
#include <nav2_costmap_2d/costmap_2d_ros.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include <memory>
#include <string>

namespace car_control_system
{

class AckermannPurePursuitController : public nav2_core::Controller
{
public:
  AckermannPurePursuitController() = default;
  ~AckermannPurePursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    const std::shared_ptr<tf2_ros::Buffer> tf,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setPlan(const nav_msgs::msg::Path & path) override;
  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  struct CommandCandidate
  {
    double speed{0.0};
    double curvature{0.0};
    double heading_error{0.0};
    double score{0.0};
  };

  enum class AdjustmentMode
  {
    Parking,
    PullOut,
    UTurn
  };

  enum class DriveMode
  {
    Racing,
    PreAlign,
    Terminal,
    Precision
  };

  static double normalizeAngle(double angle);
  static double getYaw(const geometry_msgs::msg::Pose & pose);

  nav_msgs::msg::Path transformPlanToFrame(const std::string & target_frame) const;
  size_t findNearestIndex(const nav_msgs::msg::Path & plan, double x, double y) const;
  size_t findLookaheadIndex(const nav_msgs::msg::Path & plan, size_t start_idx, double lookahead) const;
  double distanceToGoal(const nav_msgs::msg::Path & plan, double x, double y) const;
  double estimatePathCurvature(const nav_msgs::msg::Path & plan, size_t idx) const;
  double estimateForwardCurvature(
    const nav_msgs::msg::Path & plan,
    size_t start_idx,
    double preview_distance) const;
  double computeRacingSpeed(double curvature, double heading_error, double speed_limit) const;
  DriveMode selectDriveMode(double goal_distance, double yaw_error_abs) const;
  CommandCandidate makeCandidate(
    const geometry_msgs::msg::Point & target,
    double x,
    double y,
    double yaw,
    double speed,
    double lookahead) const;
  CommandCandidate chooseTrackingCommand(
    const geometry_msgs::msg::Point & target,
    double x,
    double y,
    double yaw,
    double speed,
    double lookahead) const;
  CommandCandidate chooseFinalHeadingCommand(
    const geometry_msgs::msg::Pose & goal,
    double x,
    double y,
    double yaw,
    double speed,
    double goal_yaw_error) const;
  CommandCandidate chooseParkingCommand(
    const geometry_msgs::msg::Pose & goal,
    double x,
    double y,
    double yaw,
    double speed,
    double goal_yaw_error) const;
  AdjustmentMode selectAdjustmentMode(double yaw_error_abs) const;
  geometry_msgs::msg::Point pointAlongVehicleArc(
    double x,
    double y,
    double yaw,
    double forward_distance,
    double lateral_distance,
    double direction) const;
  geometry_msgs::msg::Point pointAlongGoalHeading(
    const geometry_msgs::msg::Pose & goal,
    double offset) const;
  double addYawCorrection(
    double curvature,
    double speed,
    double goal_yaw_error,
    double yaw_gain) const;
  double curvatureCommand(double alpha, double lookahead) const;
  double collisionVelocityScale(double x, double y, double yaw, double speed, double curvature) const;
  bool isFootprintSafe(double x, double y) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr parent_;
  rclcpp::Logger logger_{rclcpp::get_logger("AckermannPurePursuitController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  std::string plugin_name_;
  nav_msgs::msg::Path global_plan_;

  double wheelbase_{0.14};
  double min_lookahead_{0.20};
  double max_lookahead_{0.55};
  double lookahead_gain_{0.35};
  double max_speed_{0.55};
  double min_speed_{0.08};
  double max_reverse_speed_{0.18};
  double max_steering_angle_{0.90};
  double approach_distance_{0.70};
  double approach_speed_{0.24};
  double goal_xy_tolerance_{0.10};
  double goal_yaw_tolerance_{0.20};
  double final_heading_lookahead_{0.22};
  double heading_prealign_distance_{1.20};
  double heading_prealign_anchor_distance_{0.65};
  double heading_prealign_yaw_gain_{0.75};
  double max_lateral_accel_{0.90};
  double curvature_slowdown_min_speed_{0.20};
  double heading_slowdown_gain_{0.35};
  double precision_adjustment_distance_{0.28};
  double terminal_mode_lock_distance_{0.18};
  double rotate_in_place_angular_threshold_{0.15};
  double reverse_angle_threshold_{1.35};
  double reverse_penalty_{0.35};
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
  bool use_parking_maneuver_{true};
  double current_speed_limit_{0.0};
  bool allow_reverse_{false};
  bool reverse_tracking_enabled_{false};
  bool collision_check_enabled_{true};
  bool treat_unknown_as_obstacle_{false};
  double collision_time_horizon_{1.2};
  double collision_simulation_time_step_{0.05};
  double collision_stop_distance_{0.22};
  double collision_slow_distance_{0.75};
  double footprint_collision_radius_{0.17};
  int collision_cost_threshold_{253};
  bool reverse_escape_enabled_{true};
  double reverse_escape_speed_{0.12};
  double reverse_escape_min_clearance_scale_{0.75};
  bool command_smoothing_enabled_{true};
  double max_speed_step_{0.10};
  double max_curvature_step_{1.20};
  double racing_curvature_preview_distance_{0.80};
  mutable double last_command_speed_{0.0};
  mutable double last_command_curvature_{0.0};
  mutable rclcpp::Time last_command_time_{0, 0, RCL_ROS_TIME};
  mutable AdjustmentMode active_adjustment_mode_{AdjustmentMode::Parking};
  mutable DriveMode active_drive_mode_{DriveMode::Racing};
};

}  // namespace car_control_system

#endif  // CAR_CONTROL_SYSTEM__ACKERMANN_PURE_PURSUIT_CONTROLLER_HPP_
