#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>

namespace nox_bringup {

class SystemWatchdog : public rclcpp::Node {
public:
  explicit SystemWatchdog(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void publishDiagnostics();

  rclcpp::Time last_xt16_;
  rclcpp::Time last_l1_;
  rclcpp::Time last_cam_;
  rclcpp::Time last_ukf_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr xt16_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr l1_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr cam_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ukf_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace nox_bringup