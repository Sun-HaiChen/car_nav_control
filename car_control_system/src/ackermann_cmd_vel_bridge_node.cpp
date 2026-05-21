#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <string>

class AckermannCmdVelBridgeNode : public rclcpp::Node
{
public:
  AckermannCmdVelBridgeNode()
  : Node("ackermann_cmd_vel_bridge")
  {
    declare_parameter("wheelbase", 0.16);
    declare_parameter("steering_limit_rad", 0.85);
    declare_parameter("max_speed", 0.65);
    declare_parameter("min_turning_speed", 0.12);
    declare_parameter("cmd_vel_topic", "/cmd_vel");
    declare_parameter("drive_topic", "/ackermann_cmd");
    declare_parameter("command_timeout_sec", 0.35);
    declare_parameter("enable_lidar_safety", true);
    declare_parameter("scan_topic", "/scan");
    declare_parameter("obstacle_front_angle_deg", 42.0);
    declare_parameter("obstacle_stop_distance", 0.36);
    declare_parameter("obstacle_slow_distance", 0.95);
    declare_parameter("scan_timeout_sec", 0.45);
    declare_parameter("safety_corridor_width", 0.32);
    declare_parameter("dynamic_stop_time", 0.45);
    declare_parameter("dynamic_stop_margin", 0.08);

    wheelbase_ = get_parameter("wheelbase").as_double();
    steering_limit_rad_ = get_parameter("steering_limit_rad").as_double();
    max_speed_ = get_parameter("max_speed").as_double();
    min_turning_speed_ = get_parameter("min_turning_speed").as_double();
    cmd_vel_topic_ = get_parameter("cmd_vel_topic").as_string();
    drive_topic_ = get_parameter("drive_topic").as_string();
    command_timeout_sec_ = get_parameter("command_timeout_sec").as_double();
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

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(10),
      std::bind(&AckermannCmdVelBridgeNode::cmdVelCallback, this, std::placeholders::_1));

    if (enable_lidar_safety_) {
      scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&AckermannCmdVelBridgeNode::scanCallback, this, std::placeholders::_1));
    }

    drive_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic_, 10);
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&AckermannCmdVelBridgeNode::watchdog, this));
  }

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    last_cmd_time_ = now();
    has_cmd_ = true;

    double speed = std::clamp(msg->linear.x, -max_speed_, max_speed_);
    const double omega = msg->angular.z;
    double steering = 0.0;

    if (std::abs(omega) > 1e-4) {
      if (std::abs(speed) < min_turning_speed_) {
        speed = std::copysign(min_turning_speed_, std::abs(speed) > 1e-4 ? speed : omega);
      }

      const double curvature = omega / speed;
      steering = std::atan(wheelbase_ * curvature);
      steering = std::clamp(steering, -steering_limit_rad_, steering_limit_rad_);

      const double curvature_limited_speed =
        std::abs(wheelbase_ * omega / std::tan(std::max(std::abs(steering), 1e-3)));
      speed = std::copysign(std::min(std::abs(speed), curvature_limited_speed), speed);
    }

    const double safety_scale = speed > 0.0 ? computeLidarSafetyScale(now(), speed, steering) : 1.0;
    if (safety_scale <= 0.0) {
      publishDrive(0.0, 0.0);
      return;
    }

    publishDrive(speed * safety_scale, steering);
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

  double computeLidarSafetyScale(
    const rclcpp::Time & stamp,
    double speed,
    double steering) const
  {
    if (!enable_lidar_safety_) {
      return 1.0;
    }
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
            const double center_y = radius;
            const double radial_error = std::abs(std::hypot(px, py - center_y) - std::abs(radius));
            const double arc_angle = std::atan2(px, std::abs(radius) - std::copysign(py, radius));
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

  void watchdog()
  {
    if (!has_cmd_) {
      return;
    }
    if ((now() - last_cmd_time_).seconds() > command_timeout_sec_) {
      publishDrive(0.0, 0.0);
      has_cmd_ = false;
    }
  }

  void publishDrive(double speed, double steering)
  {
    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "base_link";
    cmd.drive.speed = speed;
    cmd.drive.steering_angle = steering;
    drive_pub_->publish(cmd);
  }

  double wheelbase_{0.16};
  double steering_limit_rad_{0.85};
  double max_speed_{0.65};
  double min_turning_speed_{0.12};
  double command_timeout_sec_{0.35};
  bool enable_lidar_safety_{true};
  double obstacle_front_angle_rad_{42.0 * M_PI / 180.0};
  double obstacle_stop_distance_{0.36};
  double obstacle_slow_distance_{0.95};
  double scan_timeout_sec_{0.45};
  double safety_corridor_width_{0.32};
  double dynamic_stop_time_{0.45};
  double dynamic_stop_margin_{0.08};
  double front_obstacle_distance_{std::numeric_limits<double>::infinity()};
  bool has_scan_{false};
  bool has_cmd_{false};
  sensor_msgs::msg::LaserScan latest_scan_;

  std::string cmd_vel_topic_;
  std::string drive_topic_;
  std::string scan_topic_;
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_scan_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AckermannCmdVelBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
