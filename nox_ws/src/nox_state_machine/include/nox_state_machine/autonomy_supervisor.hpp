#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include "nox_interfaces/msg/system_state.hpp"
#include "nox_interfaces/srv/set_autonomy_mode.hpp"

#include <string>
#include <vector>

namespace nox_state_machine {

class AutonomySupervisor : public rclcpp::Node {
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav  = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  explicit AutonomySupervisor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onJoy(const sensor_msgs::msg::Joy::SharedPtr msg);
  void onTriggerService(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void startAutonomousMission();
  void sendNextWaypoint();
  void requestRobotMode(uint8_t mode);

  std::string map_frame_;
  bool autonomy_auto_{false};
  bool loop_patrol_{true};
  bool mission_active_{false};
  size_t current_wp_idx_{0};
  std::vector<double> waypoints_xy_;

  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr trigger_srv_;
  rclcpp::Client<nox_interfaces::srv::SetAutonomyMode>::SharedPtr mode_client_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
};

}  // namespace nox_state_machine