#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include <cmath>

using namespace std::chrono_literals;

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol") {
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/fastbot_1/scan", 10,
        std::bind(&Patrol::laser_callback, this, std::placeholders::_1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/fastbot_1/cmd_vel", 10);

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

  bool obstacle_in_front() {
    const float robot_half_width = 0.10f; // m
    const float threshold = 0.35f;        // m

    float half_angle = std::atan2(robot_half_width, threshold);
    int window = static_cast<int>(half_angle / last_scan_->angle_increment);

    int center = last_scan_->ranges.size() / 2;
    int start = std::max(0, center - window);
    int end = std::min(static_cast<int>(last_scan_->ranges.size()) - 1,
                       center + window);

    for (int i = start; i <= end; ++i) {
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
    float max_range = 0.0;
    int best_index = -1;

    int start_index =
        (-M_PI / 2 - last_scan_->angle_min) / last_scan_->angle_increment;
    int end_index =
        (M_PI / 2 - last_scan_->angle_min) / last_scan_->angle_increment;

    for (int i = start_index; i <= end_index; ++i) {
      float r = last_scan_->ranges[i];

      if (std::isinf(r) || std::isnan(r)) {
        continue;
      }
      if (r > max_range) {
        max_range = r;
        best_index = i;
      }
    }

    direction_ =
        last_scan_->angle_min + best_index * last_scan_->angle_increment;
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