#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <algorithm>
#include <cmath>

using namespace std::chrono_literals;

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol") {
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        std::bind(&Patrol::laser_callback, this, std::placeholders::_1));

    cmd_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    control_timer_ =
        this->create_wall_timer(100ms, std::bind(&Patrol::control_loop, this));
  }

private:
  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    last_scan_ = msg;
  }

  void control_loop() {
    if (!last_scan_) {
      return;
    }

    geometry_msgs::msg::Twist cmd;

    if (obstacle_in_front()) {
      find_safest_direction();
      cmd.linear.x = 0.1;
      cmd.angular.z = direction_ / 2.0;
    } else {
      cmd.linear.x = 0.1;
      cmd.angular.z = 0.0;
    }

    cmd_pub_->publish(cmd);
  }

  int index_from_angle(float angle) {
    int n = last_scan_->ranges.size();
    int i = static_cast<int>((angle - last_scan_->angle_min) /
                             last_scan_->angle_increment);
    return ((i % n) + n) % n;
  }

  bool obstacle_in_front() {
    const float robot_half_width = 0.10f;
    const float threshold = 0.35f;

    float half_angle = std::atan2(robot_half_width, threshold);
    int window = static_cast<int>(half_angle / last_scan_->angle_increment);
    int center = index_from_angle(0.0f);
    int n = last_scan_->ranges.size();

    for (int k = -window; k <= window; ++k) {
      int i = ((center + k) % n + n) % n;
      float r = last_scan_->ranges[i];
      if (std::isinf(r) || std::isnan(r)) {
        continue;
      }
      if (r < threshold) {
        return true;
      }
    }
    return false;
  }

  void find_safest_direction() {
    float max_range = 0.0f;
    int best_index = -1;
    int n = last_scan_->ranges.size();

    int window = static_cast<int>((M_PI / 2) / last_scan_->angle_increment);
    int center = index_from_angle(0.0f);

    for (int k = -window; k <= window; ++k) {
      int i = ((center + k) % n + n) % n;
      float r = last_scan_->ranges[i];
      if (std::isinf(r) || std::isnan(r)) {
        continue;
      }
      if (r > max_range) {
        max_range = r;
        best_index = i;
      }
    }

    if (best_index < 0) {
      direction_ = 0.0f;
      return;
    }

    float angle =
        best_index * last_scan_->angle_increment + last_scan_->angle_min;
    if (angle > M_PI) {
      angle -= 2 * M_PI;
    }
    direction_ = angle;
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  sensor_msgs::msg::LaserScan::SharedPtr last_scan_;
  float direction_ = 0.0;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}