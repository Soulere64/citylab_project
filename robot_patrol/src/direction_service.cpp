#include "custom_interfaces/srv/get_direction.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

using GetDirection = custom_interfaces::srv::GetDirection;
using LaserScan = sensor_msgs::msg::LaserScan;
using std::placeholders::_1;
using std::placeholders::_2;

class DirectionService : public rclcpp::Node {
public:
  DirectionService() : Node("direction_service_node") {
    service_ = this->create_service<GetDirection>(
        "/direction_service",
        std::bind(&DirectionService::direction_callback, this, _1, _2));

    RCLCPP_INFO(this->get_logger(), "Service Server Ready");
  }

private:
  static constexpr double kFrontThreshold = 0.35; // meters
  static constexpr double kDeg = M_PI / 180.0;
  static constexpr double kUsefulRange = 3.0;
  static constexpr double kLidarOffset = 0.0;

  rclcpp::Service<GetDirection>::SharedPtr service_;

  // Converts an angle (rad, robot frame) into a valid index of scan.ranges.
  // The modulo keeps it working when angle_min == 0 (real robot) as well as
  // when angle_min == -pi (simulation).
  static int index_from_angle(const LaserScan &scan, double angle) {
    const int n = static_cast<int>(scan.ranges.size());
    int index = static_cast<int>(std::round(
        (angle + kLidarOffset - scan.angle_min) / scan.angle_increment));
    return ((index % n) + n) % n; // circular wrap, always positive
  }

  // Returns a usable distance: inf / nan readings mean "nothing detected",
  // so they are clamped to range_max instead of breaking the sum.
  static double safe_range(const LaserScan &scan, int index) {
    const float r = scan.ranges[index];
    if (!std::isfinite(r) || r > kUsefulRange) {
      return kUsefulRange;
    }
    if (r < 0.05f) {
      return kUsefulRange;
    }
    return static_cast<double>(r);
  }

  // Sums every ray between two angles, walking forward with circular wrap.
  static double sum_section(const LaserScan &scan, double angle_start,
                            double angle_end) {
    const int n = static_cast<int>(scan.ranges.size());
    const int i_start = index_from_angle(scan, angle_start);
    const int i_end = index_from_angle(scan, angle_end);

    double total = 0.0;
    for (int i = i_start;; i = (i + 1) % n) {
      total += safe_range(scan, i);
      if (i == i_end) {
        break;
      }
    }
    return total;
  }

  void
  direction_callback(const std::shared_ptr<GetDirection::Request> request,
                     const std::shared_ptr<GetDirection::Response> response) {
    RCLCPP_INFO(this->get_logger(), "Service Requested");
    const LaserScan &scan = request->laser_data;

    if (scan.ranges.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received an empty laser scan.");
      response->direction = "right";
      RCLCPP_INFO(this->get_logger(), "Service Completed -> %s",
                  response->direction.c_str());
      return;
    }

    // Three 60-degree sections covering the front 180 degrees of the robot.
    const double total_dist_sec_right =
        sum_section(scan, -90.0 * kDeg, -30.0 * kDeg);
    const double total_dist_sec_front =
        sum_section(scan, -30.0 * kDeg, 30.0 * kDeg);
    const double total_dist_sec_left =
        sum_section(scan, 30.0 * kDeg, 90.0 * kDeg);

    double front_dist = kUsefulRange;
    for (double a = -20.0 * kDeg; a <= 20.0 * kDeg; a += scan.angle_increment) {
      front_dist =
          std::min(front_dist, safe_range(scan, index_from_angle(scan, a)));
    }

    if (front_dist > kFrontThreshold) {
      response->direction = "forward";
    } else if (total_dist_sec_left > total_dist_sec_right) {
      response->direction = "left";
    } else {
      response->direction = "right";
    }

    RCLCPP_INFO(this->get_logger(),
                "right=%.2f front=%.2f left=%.2f | front_ray=%.2f -> %s",
                total_dist_sec_right, total_dist_sec_front, total_dist_sec_left,
                front_dist, response->direction.c_str());
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DirectionService>());
  rclcpp::shutdown();
  return 0;
}