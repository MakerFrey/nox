#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <string>
#include <vector>
#include <cmath>

namespace nox_description {

class JointStateSimBridge : public rclcpp::Node {
public:
  explicit JointStateSimBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void publishJointStates();

  std::string run_mode_;
  double hip_stand_{0.0};
  double thigh_stand_{0.67};
  double calf_stand_{-1.30};

  double linear_x_{0.0};
  double linear_y_{0.0};
  double angular_z_{0.0};
  double gait_phase_{0.0};
  rclcpp::Time last_cmd_time_;
  rclcpp::Time last_pub_time_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  };

} 