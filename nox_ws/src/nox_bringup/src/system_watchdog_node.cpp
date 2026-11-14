#include "nox_bringup/system_watchdog.hpp"
#include <chrono>

namespace nox_bringup {

SystemWatchdog::SystemWatchdog(const rclcpp::NodeOptions & options)
: Node("system_watchdog_node", options)
{
  const auto init_t = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_xt16_ = init_t;
  last_l1_   = init_t;
  last_cam_  = init_t;
  last_ukf_  = init_t;

  xt16_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "/xt16/lidar_points_filtered", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr) { last_xt16_ = now(); });

  l1_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "/utlidar/cloud_filtered", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::PointCloud2::SharedPtr) { last_l1_ = now(); });

  cam_sub_ = create_subscription<sensor_msgs::msg::Image>(
    "/vision/rgb/image_raw", rclcpp::SensorDataQoS(),
    [this](const sensor_msgs::msg::Image::SharedPtr) { last_cam_ = now(); });

  ukf_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/odometry/filtered", 10,
    [this](const nav_msgs::msg::Odometry::SharedPtr) { last_ukf_ = now(); });

  diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

  timer_ = create_wall_timer(
    std::chrono::seconds(1),
    std::bind(&SystemWatchdog::publishDiagnostics, this));

  RCLCPP_INFO(get_logger(), "C++20 System Watchdog monitoring XT16, L1, Camera, and UKF streams.");
}

void SystemWatchdog::publishDiagnostics()
{
  const auto cur = now();
  const bool xt16_ok = (cur - last_xt16_).seconds() < 1.5;
  const bool l1_ok   = (cur - last_l1_).seconds()   < 1.5;
  const bool cam_ok  = (cur - last_cam_).seconds()  < 1.5;
  const bool ukf_ok  = (cur - last_ukf_).seconds()  < 1.0;

  diagnostic_msgs::msg::DiagnosticStatus st;
  st.name = "nox_autonomy_health";
  st.hardware_id = "unitree_go2_edu_plus_xt16";
  st.level = (xt16_ok && l1_ok && cam_ok && ukf_ok)
               ? diagnostic_msgs::msg::DiagnosticStatus::OK
               : diagnostic_msgs::msg::DiagnosticStatus::WARN;
  st.message = std::string("XT16:") + (xt16_ok ? "OK " : "WAIT ") +
               "L1:" + (l1_ok ? "OK " : "WAIT ") +
               "CAM:" + (cam_ok ? "OK " : "WAIT ") +
               "UKF:" + (ukf_ok ? "OK" : "WAIT");

  diagnostic_msgs::msg::DiagnosticArray arr;
  arr.header.stamp = cur;
  arr.status.push_back(st);
  diag_pub_->publish(arr);
}

}  // namespace nox_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nox_bringup::SystemWatchdog>());
  rclcpp::shutdown();
  return 0;
}