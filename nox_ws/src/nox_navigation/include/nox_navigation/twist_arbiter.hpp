#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <string>
#include <cmath>

namespace nox_navigation {

class TwistArbiter : public rclcpp::Node {
public:
  explicit TwistArbiter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onJoyTwist(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onTeleopTwist(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onNavTwist(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onL1Cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void publishArbitratedTwist();

  double joy_timeout_sec_{0.4};
  double teleop_timeout_sec_{0.5};
  double nav_timeout_sec_{0.5};
  double emergency_stop_dist_m_{0.22};
  double max_vx_{1.2};
  double max_vy_{0.5};
  double max_vz_{1.8};

  bool front_blocked_{false};
  geometry_msgs::msg::Twist joy_cmd_;
  geometry_msgs::msg::Twist teleop_cmd_;
  geometry_msgs::msg::Twist nav_cmd_;

  rclcpp::Time last_joy_time_;
  rclcpp::Time last_teleop_time_;
  rclcpp::Time last_nav_time_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_out_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr joy_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr l1_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace nox_navigation