#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <string>
#include <cmath>

namespace nox_localization {

class AdaptiveOdomCovNode : public rclcpp::Node {
public:
  explicit AdaptiveOdomCovNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onBodyImu(const sensor_msgs::msg::Imu::SharedPtr msg);
  void onLegOdom(const nav_msgs::msg::Odometry::SharedPtr msg);

  std::string odom_frame_;
  std::string base_footprint_frame_;

  double base_vel_var_{0.015};
  double slip_gain_{4.5};
  double latest_gyro_z_{0.0};
  double latest_accel_norm_{9.81};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr adapted_odom_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

}  // namespace nox_localization