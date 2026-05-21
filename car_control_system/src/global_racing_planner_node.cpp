#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace
{
struct Waypoint
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double curvature{0.0};
  double speed{0.0};
  double s{0.0};
};

double distance2d(const Waypoint & a, const Waypoint & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

}  // namespace

class GlobalRacingPlannerNode : public rclcpp::Node
{
public:
  GlobalRacingPlannerNode()
  : Node("global_racing_planner")
  {
    declare_parameter("frame_id", "map");
    declare_parameter("waypoint_file", "");
    declare_parameter("closed_track", true);
    declare_parameter("resample_distance", 0.15);
    declare_parameter("smoothing_window", 3);
    declare_parameter("max_speed", 2.0);
    declare_parameter("min_speed", 0.3);
    declare_parameter("max_lateral_accel", 1.5);
    declare_parameter("max_longitudinal_accel", 1.2);
    declare_parameter("max_longitudinal_decel", 1.8);
    declare_parameter("publish_rate", 2.0);

    frame_id_ = get_parameter("frame_id").as_string();
    waypoint_file_ = get_parameter("waypoint_file").as_string();
    closed_track_ = get_parameter("closed_track").as_bool();
    resample_distance_ = get_parameter("resample_distance").as_double();
    smoothing_window_ = std::max(1, static_cast<int>(get_parameter("smoothing_window").as_int()));
    max_speed_ = get_parameter("max_speed").as_double();
    min_speed_ = get_parameter("min_speed").as_double();
    max_lateral_accel_ = get_parameter("max_lateral_accel").as_double();
    max_longitudinal_accel_ = get_parameter("max_longitudinal_accel").as_double();
    max_longitudinal_decel_ = get_parameter("max_longitudinal_decel").as_double();
    publish_rate_ = get_parameter("publish_rate").as_double();

    path_pub_ = create_publisher<nav_msgs::msg::Path>("racing_line", rclcpp::QoS(1).transient_local());
    speed_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "racing_speed_profile", rclcpp::QoS(1).transient_local());
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>(
      "racing_line_marker", rclcpp::QoS(1).transient_local());

    buildPlan();

    const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, publish_rate_));
    publish_timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::milliseconds>(period),
      std::bind(&GlobalRacingPlannerNode::publishOutputs, this));
  }

private:
  void buildPlan()
  {
    const auto raw = loadWaypoints(waypoint_file_);
    if (raw.size() < 3) {
      RCLCPP_ERROR(get_logger(), "Need at least 3 waypoints to build racing line");
      return;
    }

    auto resampled = resamplePath(raw);
    smoothPath(resampled);
    computeGeometry(resampled);
    computeSpeedProfile(resampled);

    racing_line_ = std::move(resampled);
    cached_path_ = makePathMessage(racing_line_);
    cached_speed_profile_ = makeSpeedProfileMessage(racing_line_);
    cached_marker_ = makeMarkerMessage(racing_line_);
  }

  std::vector<Waypoint> loadWaypoints(const std::string & file_path)
  {
    std::vector<Waypoint> points;
    std::ifstream file(file_path);
    if (!file.is_open()) {
      RCLCPP_ERROR(get_logger(), "Cannot open waypoint file: %s", file_path.c_str());
      return points;
    }

    std::string line;
    while (std::getline(file, line)) {
      if (line.empty() || line[0] == '#') {
        continue;
      }

      std::replace(line.begin(), line.end(), ',', ' ');
      std::stringstream ss(line);
      Waypoint p;
      if (ss >> p.x >> p.y) {
        points.push_back(p);
      }
    }
    return points;
  }

  std::vector<Waypoint> resamplePath(const std::vector<Waypoint> & raw)
  {
    std::vector<Waypoint> sampled;
    sampled.push_back(raw.front());

    double accumulated = 0.0;
    for (size_t i = 1; i < raw.size(); ++i) {
      Waypoint start = raw[i - 1];
      const Waypoint end = raw[i];
      double segment_length = distance2d(start, end);

      while (accumulated + segment_length >= resample_distance_) {
        const double ratio = (resample_distance_ - accumulated) / segment_length;
        Waypoint mid;
        mid.x = start.x + ratio * (end.x - start.x);
        mid.y = start.y + ratio * (end.y - start.y);
        sampled.push_back(mid);
        start = mid;
        segment_length = distance2d(start, end);
        accumulated = 0.0;
      }
      accumulated += segment_length;
    }

    if (closed_track_ && sampled.size() > 2) {
      sampled.push_back(sampled.front());
    } else if (distance2d(sampled.back(), raw.back()) > 1e-3) {
      sampled.push_back(raw.back());
    }

    return sampled;
  }

  void smoothPath(std::vector<Waypoint> & path)
  {
    if (path.size() < 3 || smoothing_window_ <= 1) {
      return;
    }

    std::vector<Waypoint> smoothed = path;
    for (size_t i = 0; i < path.size(); ++i) {
      double sum_x = 0.0;
      double sum_y = 0.0;
      int count = 0;
      for (int offset = -smoothing_window_; offset <= smoothing_window_; ++offset) {
        const int idx = static_cast<int>(i) + offset;
        if (!closed_track_) {
          if (idx < 0 || idx >= static_cast<int>(path.size())) {
            continue;
          }
          sum_x += path[static_cast<size_t>(idx)].x;
          sum_y += path[static_cast<size_t>(idx)].y;
          ++count;
          continue;
        }

        int wrapped = idx;
        while (wrapped < 0) {
          wrapped += static_cast<int>(path.size() - 1);
        }
        while (wrapped >= static_cast<int>(path.size() - 1)) {
          wrapped -= static_cast<int>(path.size() - 1);
        }
        sum_x += path[static_cast<size_t>(wrapped)].x;
        sum_y += path[static_cast<size_t>(wrapped)].y;
        ++count;
      }
      if (count > 0) {
        smoothed[i].x = sum_x / static_cast<double>(count);
        smoothed[i].y = sum_y / static_cast<double>(count);
      }
    }
    path = std::move(smoothed);
  }

  void computeGeometry(std::vector<Waypoint> & path)
  {
    double s_acc = 0.0;
    for (size_t i = 0; i < path.size(); ++i) {
      const size_t prev = (i == 0) ? 0 : i - 1;
      const size_t next = (i + 1 < path.size()) ? i + 1 : i;

      if (i > 0) {
        s_acc += distance2d(path[i - 1], path[i]);
      }
      path[i].s = s_acc;

      const double dx = path[next].x - path[prev].x;
      const double dy = path[next].y - path[prev].y;
      path[i].yaw = std::atan2(dy, dx);

      if (prev == i || next == i) {
        path[i].curvature = 0.0;
        continue;
      }

      const auto & p0 = path[prev];
      const auto & p1 = path[i];
      const auto & p2 = path[next];
      const double a = distance2d(p0, p1);
      const double b = distance2d(p1, p2);
      const double c = distance2d(p0, p2);
      const double area2 =
        p0.x * (p1.y - p2.y) + p1.x * (p2.y - p0.y) + p2.x * (p0.y - p1.y);
      const double denom = a * b * c;
      path[i].curvature = (std::abs(denom) < 1e-6) ? 0.0 : 2.0 * area2 / denom;
    }
  }

  void computeSpeedProfile(std::vector<Waypoint> & path)
  {
    if (path.empty()) {
      return;
    }

    for (auto & p : path) {
      const double curvature_abs = std::max(0.02, std::abs(p.curvature));
      const double corner_speed = std::sqrt(max_lateral_accel_ / curvature_abs);
      p.speed = std::clamp(corner_speed, min_speed_, max_speed_);
    }

    for (size_t i = 1; i < path.size(); ++i) {
      const double ds = std::max(1e-3, path[i].s - path[i - 1].s);
      const double reachable = std::sqrt(
        path[i - 1].speed * path[i - 1].speed + 2.0 * max_longitudinal_accel_ * ds);
      path[i].speed = std::min(path[i].speed, reachable);
    }

    if (path.size() < 2) {
      return;
    }

    for (size_t i = path.size() - 1; i > 0; --i) {
      const double ds = std::max(1e-3, path[i].s - path[i - 1].s);
      const double reachable = std::sqrt(
        path[i].speed * path[i].speed + 2.0 * max_longitudinal_decel_ * ds);
      path[i - 1].speed = std::min(path[i - 1].speed, reachable);
    }
  }

  nav_msgs::msg::Path makePathMessage(const std::vector<Waypoint> & path)
  {
    nav_msgs::msg::Path msg;
    msg.header.frame_id = frame_id_;
    msg.header.stamp = now();

    for (const auto & p : path) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg.header;
      pose.pose.position.x = p.x;
      pose.pose.position.y = p.y;
      pose.pose.orientation.z = std::sin(p.yaw * 0.5);
      pose.pose.orientation.w = std::cos(p.yaw * 0.5);
      msg.poses.push_back(pose);
    }
    return msg;
  }

  std_msgs::msg::Float32MultiArray makeSpeedProfileMessage(const std::vector<Waypoint> & path)
  {
    std_msgs::msg::Float32MultiArray msg;
    msg.layout.dim.resize(1);
    msg.layout.dim[0].label = "speed_profile";
    msg.layout.dim[0].size = path.size();
    msg.layout.dim[0].stride = path.size();
    for (const auto & p : path) {
      msg.data.push_back(static_cast<float>(p.speed));
    }
    return msg;
  }

  visualization_msgs::msg::Marker makeMarkerMessage(const std::vector<Waypoint> & path)
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = frame_id_;
    marker.header.stamp = now();
    marker.ns = "racing_line";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.05;
    marker.color.a = 1.0;
    marker.color.r = 0.1F;
    marker.color.g = 0.9F;
    marker.color.b = 0.2F;

    for (const auto & p : path) {
      geometry_msgs::msg::Point pt;
      pt.x = p.x;
      pt.y = p.y;
      marker.points.push_back(pt);
    }
    return marker;
  }

  void publishOutputs()
  {
    if (racing_line_.empty()) {
      return;
    }
    cached_path_.header.stamp = now();
    for (auto & pose : cached_path_.poses) {
      pose.header.stamp = cached_path_.header.stamp;
    }
    cached_marker_.header.stamp = cached_path_.header.stamp;

    path_pub_->publish(cached_path_);
    speed_pub_->publish(cached_speed_profile_);
    marker_pub_->publish(cached_marker_);
  }

  std::string frame_id_;
  std::string waypoint_file_;
  bool closed_track_{true};
  double resample_distance_{0.15};
  int smoothing_window_{3};
  double max_speed_{2.0};
  double min_speed_{0.3};
  double max_lateral_accel_{1.5};
  double max_longitudinal_accel_{1.2};
  double max_longitudinal_decel_{1.8};
  double publish_rate_{2.0};

  std::vector<Waypoint> racing_line_;
  nav_msgs::msg::Path cached_path_;
  std_msgs::msg::Float32MultiArray cached_speed_profile_;
  visualization_msgs::msg::Marker cached_marker_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr speed_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GlobalRacingPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
