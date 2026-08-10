#include "geometry_msgs/msg/pose2_d.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_patrol/action/go_to_pose.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <thread>

using namespace std::chrono_literals;
using GoToPose = robot_patrol::action::GoToPose;
using GoalHandleGoToPose = rclcpp_action::ServerGoalHandle<GoToPose>;
using std::placeholders::_1;
using std::placeholders::_2;

class GoToPoseAction : public rclcpp::Node {
public:
  GoToPoseAction() : Node("go_to_pose_action_node") {
    action_server_ = rclcpp_action::create_server<GoToPose>(
        this, "/go_to_pose",
        std::bind(&GoToPoseAction::handle_goal, this, _1, _2),
        std::bind(&GoToPoseAction::handle_cancel, this, _1),
        std::bind(&GoToPoseAction::handle_accepted, this, _1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/fastbot_1/odom", 10,
        std::bind(&GoToPoseAction::odom_callback, this, _1));

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/fastbot_1/cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "Action Server Ready");
  }

private:
  static constexpr double kLinearSpeed = 0.2;        // m/s, imposed by the task
  static constexpr double kMaxAngularSpeed = 1.0;    // rad/s, saturation
  static constexpr double kKp = 1.5;                 // proportional gain
  static constexpr double kPositionTolerance = 0.08; // m
  static constexpr double kYawTolerance = 0.05;      // rad
  static constexpr auto kControlPeriod = 50ms;
  static constexpr double kAlignTolerance = 0.3;  // rad, ~17 degrees

  // Wraps any angle into [-pi, pi] so the robot always turns the short way.
  static double normalize_angle(double angle) {
    while (angle > M_PI) {
      angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
      angle += 2.0 * M_PI;
    }
    return angle;
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(pos_mutex_);
    current_pos_.x = msg->pose.pose.position.x;
    current_pos_.y = msg->pose.pose.position.y;
    current_pos_.theta = tf2::getYaw(msg->pose.pose.orientation);
  }

  geometry_msgs::msg::Pose2D get_current_pos() {
    std::lock_guard<std::mutex> lock(pos_mutex_);
    return current_pos_;
  }

  void stop_robot() { cmd_pub_->publish(geometry_msgs::msg::Twist()); }

  rclcpp_action::GoalResponse
  handle_goal(const rclcpp_action::GoalUUID &uuid,
              std::shared_ptr<const GoToPose::Goal> goal) {
    (void)uuid;
    RCLCPP_INFO(this->get_logger(),
                "Action Called | goal: x=%.2f y=%.2f theta=%.2f deg",
                goal->goal_pos.x, goal->goal_pos.y, goal->goal_pos.theta);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse
  handle_cancel(const std::shared_ptr<GoalHandleGoToPose> goal_handle) {
    (void)goal_handle;
    RCLCPP_INFO(this->get_logger(), "Goal cancel requested");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleGoToPose> goal_handle) {
    // Run in its own thread: the loop below lasts seconds and would otherwise
    // block the executor, stopping odometry callbacks and new goals.
    std::thread{std::bind(&GoToPoseAction::execute, this, _1), goal_handle}
        .detach();
  }

  void execute(const std::shared_ptr<GoalHandleGoToPose> goal_handle) {
    const auto goal = goal_handle->get_goal();
    {
      std::lock_guard<std::mutex> lock(pos_mutex_);
      desired_pos_ = goal->goal_pos;
    }

    auto feedback = std::make_shared<GoToPose::Feedback>();
    auto result = std::make_shared<GoToPose::Result>();
    rclcpp::Rate rate(1.0 /
                      std::chrono::duration<double>(kControlPeriod).count());

    auto last_feedback = this->now();

    // --- Phase 1: drive towards (x, y) ---
    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        stop_robot();
        result->status = false;
        goal_handle->canceled(result);
        RCLCPP_INFO(this->get_logger(), "Goal canceled");
        return;
      }

      const auto current = get_current_pos();
      const double dx = desired_pos_.x - current.x;
      const double dy = desired_pos_.y - current.y;
      const double distance = std::hypot(dx, dy);

      if (distance < kPositionTolerance) {
        break;
      }

      // The direction vector gives the heading to follow; the difference with
      // the current yaw is the error the P controller corrects.
      const double target_yaw = std::atan2(dy, dx);
      const double yaw_error = normalize_angle(target_yaw - current.theta);

      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = (std::fabs(yaw_error) > kAlignTolerance) ? 0.0 : kLinearSpeed;
      cmd.angular.z = std::clamp(kKp * yaw_error, -kMaxAngularSpeed, kMaxAngularSpeed);
      cmd_pub_->publish(cmd);

      // Feedback is published once per second, as required by the task.
      if ((this->now() - last_feedback).seconds() >= 1.0) {
        feedback->current_pos = current;
        goal_handle->publish_feedback(feedback);
        last_feedback = this->now();
      }

      rate.sleep();
    }

    stop_robot();

    // --- Phase 2: rotate in place to the requested orientation ---
    // The goal theta arrives in degrees while odometry yaw is in radians.
    const double desired_yaw = desired_pos_.theta * M_PI / 180.0;

    while (rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        stop_robot();
        result->status = false;
        goal_handle->canceled(result);
        RCLCPP_INFO(this->get_logger(), "Goal canceled");
        return;
      }

      const auto current = get_current_pos();
      const double yaw_error = normalize_angle(desired_yaw - current.theta);

      if (std::fabs(yaw_error) < kYawTolerance) {
        break;
      }

      geometry_msgs::msg::Twist cmd;
      cmd.linear.x = 0.0;
      cmd.angular.z =
          std::clamp(kKp * yaw_error, -kMaxAngularSpeed, kMaxAngularSpeed);
      cmd_pub_->publish(cmd);

      if ((this->now() - last_feedback).seconds() >= 1.0) {
        feedback->current_pos = current;
        goal_handle->publish_feedback(feedback);
        last_feedback = this->now();
      }

      rate.sleep();
    }

    stop_robot();

    result->status = true;
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "Action Completed");
  }

  rclcpp_action::Server<GoToPose>::SharedPtr action_server_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

  geometry_msgs::msg::Pose2D current_pos_;
  geometry_msgs::msg::Pose2D desired_pos_;
  std::mutex pos_mutex_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoToPoseAction>());
  rclcpp::shutdown();
  return 0;
}