#include "custom_interfaces/srv/get_direction.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <chrono>
#include <memory>
#include <string>

using namespace std::chrono_literals;
using GetDirection = custom_interfaces::srv::GetDirection;

class Patrol : public rclcpp::Node {
public:
  Patrol() : Node("patrol_with_service") {
    laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", 10,
        std::bind(&Patrol::laser_callback, this, std::placeholders::_1));

    cmd_pub_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    client_ = this->create_client<GetDirection>("/direction_service");

    while (!client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Waiting for /direction_service...");
    }

    turn_until_ = this->now();

    control_timer_ =
        this->create_wall_timer(100ms, std::bind(&Patrol::control_loop, this));

    RCLCPP_INFO(this->get_logger(), "Patrol node started.");
  }

private:
  static constexpr double kLinearSpeed = 0.1;
  static constexpr double kAngularSpeed = 0.5;
  static constexpr double kTurnHoldSeconds = 1.0;

  void laser_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    last_scan_ = msg;
  }

  void control_loop() {
    if (!last_scan_) {
      return;
    }

    request_direction();
    publish_velocity();
  }

  void request_direction() {
    // Only one request in flight at a time: the timer runs at 10 Hz and the
    // service may answer later, so without this guard requests would pile up.
    if (request_pending_) {
      return;
    }

    auto request = std::make_shared<GetDirection::Request>();
    request->laser_data = *last_scan_;

    request_pending_ = true;

    // Asynchronous call: a synchronous spin_until_future_complete() here would
    // block the very executor that has to process the response -> deadlock.
    client_->async_send_request(
        request, [this](rclcpp::Client<GetDirection>::SharedFuture future) {
          direction_ = future.get()->direction;
          request_pending_ = false;
        });
  }

  void publish_velocity() {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = kLinearSpeed;

    // Once a turn starts, hold it for a minimum duration. Without this the
    // robot flips between forward and left at sensor rate, turning only a few
    // degrees at a time and never clearing the obstacle.
    if (direction_ != "forward") {
      turning_direction_ = direction_;
      turn_until_ =
          this->now() + rclcpp::Duration::from_seconds(kTurnHoldSeconds);
    }

    const std::string active = (this->now() < turn_until_)
                                   ? turning_direction_
                                   : std::string("forward");

    if (active == "left") {
      cmd.angular.z = kAngularSpeed;
    } else if (active == "right") {
      cmd.angular.z = -kAngularSpeed;
    } else {
      cmd.angular.z = 0.0;
    }

    cmd_pub_->publish(cmd);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Client<GetDirection>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr control_timer_;

  sensor_msgs::msg::LaserScan::SharedPtr last_scan_;
  std::string direction_ = "forward";
  bool request_pending_ = false;
  std::string turning_direction_ = "forward";
  rclcpp::Time turn_until_;
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Patrol>());
  rclcpp::shutdown();
  return 0;
}