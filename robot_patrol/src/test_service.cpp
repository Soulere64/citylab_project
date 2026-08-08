#include "custom_interfaces/srv/get_direction.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <chrono>
#include <memory>

using namespace std::chrono_literals;
using GetDirection = custom_interfaces::srv::GetDirection;
using LaserScan = sensor_msgs::msg::LaserScan;

class TestService : public rclcpp::Node {
public:
  TestService() : Node("test_service_node") {
    client_ = this->create_client<GetDirection>("/direction_service");

    while (!client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(this->get_logger(), "Interrupted while waiting.");
        return;
      }
      RCLCPP_INFO(this->get_logger(), "Waiting for /direction_service...");
    }

    laser_sub_ = this->create_subscription<LaserScan>(
        "/fastbot_1/scan", 10,
        std::bind(&TestService::laser_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Service Client Ready");
  }

private:
  void laser_callback(const LaserScan::SharedPtr msg) {
    if (request_pending_) {
      return;
    }

    auto request = std::make_shared<GetDirection::Request>();
    request->laser_data = *msg;

    request_pending_ = true;
    RCLCPP_INFO(this->get_logger(), "Service Request");

    // Asynchronous call: calling the service synchronously from inside this callback would block the executor that has to process the response.
    client_->async_send_request(
        request, [this](rclcpp::Client<GetDirection>::SharedFuture future) {
          RCLCPP_INFO(this->get_logger(), "Service Response: %s",
                      future.get()->direction.c_str());
          request_pending_ = false;
        });
  }

  rclcpp::Subscription<LaserScan>::SharedPtr laser_sub_;
  rclcpp::Client<GetDirection>::SharedPtr client_;
  bool request_pending_ = false;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TestService>());
  rclcpp::shutdown();
  return 0;
}