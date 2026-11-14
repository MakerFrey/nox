#include "nox_navigation/twist_arbiter.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <algorithm>
#include <chrono>

namespace nox_navigation {

TwistArbiter::TwistArbiter(const rclcpp::NodeOptions & options)
: Node("twist_arbiter_node", options)
{
  joy_timeout_sec_       = declare_parameter<double>("arbiter.joy_timeout_sec", 0.4);
  teleop_timeout_sec_    = declare_parameter<double>("arbiter.teleop_timeout_sec", 0.5);
  nav_timeout_sec_       = declare_parameter<double>("arbiter.nav_timeout_sec", 0.5);
  emergency_stop_dist_m_ = declare_parameter<double>("arbiter.emergency_stop_distance_m", 0.22);
  max_vx_                = declare_parameter<double>("arbiter.max_linear_x", 1.2);
  max_vy_                = declare_parameter<double>("arbiter.max_linear_y", 0.5);
  max_vz_                = declare_parameter<double>("arbiter.max_angular_z", 1.8);

  const auto zero_time = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_joy_time_    = zero_time;
  last_teleop_time_ = zero_time;
  last_nav_time_    = zero_time;

  cmd_out_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

  joy_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_joy", 10, std::bind(&TwistArbiter::onJoyTwist, this, std::placeholders::_1));
  teleop_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_teleop", 10, std::bind(&TwistArbiter::onTeleopTwist, this, std::placeholders::_1));
  nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel_nav", 10, std::bind(&TwistArbiter::onNavTwist, this, std::placeholders::_1));
  l1_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "/utlidar/cloud_filtered", rclcpp::SensorDataQoS(),
    std::bind(&TwistArbiter::onL1Cloud, this, std::placeholders::_1));

  timer_ = create_wall_timer(
    std::chrono::milliseconds(20),
    std::bind(&TwistArbiter::publishArbitratedTwist, this));

  RCLCPP_INFO(get_logger(), "C++20 Twist Arbiter & L1 Collision Reflex Guard active [50 Hz].");
}

void TwistArbiter::onJoyTwist(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  joy_cmd_ = *msg;
  last_joy_time_ = now();
}

void TwistArbiter::onTeleopTwist(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  teleop_cmd_ = *msg;
  last_teleop_time_ = now();
}

void TwistArbiter::onNavTwist(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  nav_cmd_ = *msg;
  last_nav_time_ = now();
}

void TwistArbiter::onL1Cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  size_t close_pts = 0;
  sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
    const float x = *it_x, y = *it_y, z = *it_z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    if (x > 0.05f && x < emergency_stop_dist_m_ && std::abs(y) < 0.18f && z > -0.15f && z < 0.30f) {
      if (++close_pts >= 8) break;
    }
  }
  front_blocked_ = (close_pts >= 8);
}

void TwistArbiter::publishArbitratedTwist()
{
  const auto current = now();
  geometry_msgs::msg::Twist out;
  bool active = false;

  // Priority 1: Handheld Joystick (/cmd_vel_joy)
  if ((current - last_joy_time_).seconds() <= joy_timeout_sec_) {
    out = joy_cmd_;
    active = true;
  }
  // Priority 2: Keyboard / Web Teleop (/cmd_vel_teleop)
  else if ((current - last_teleop_time_).seconds() <= teleop_timeout_sec_) {
    out = teleop_cmd_;
    active = true;
  }
  // Priority 3: Autonomous Nav2 Stack (/cmd_vel_nav)
  else if ((current - last_nav_time_).seconds() <= nav_timeout_sec_) {
    out = nav_cmd_;
    if (front_blocked_ && out.linear.x > 0.0) {
      out.linear.x = 0.0;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "L1 Reflex Guard: obstacle within %.2fm! Halting forward autonomous motion.",
                           emergency_stop_dist_m_);
    }
    active = true;
  }

  if (active) {
    out.linear.x  = std::clamp(out.linear.x, -max_vx_, max_vx_);
    out.linear.y  = std::clamp(out.linear.y, -max_vy_, max_vy_);
    out.angular.z = std::clamp(out.angular.z, -max_vz_, max_vz_);
    cmd_out_pub_->publish(out);
  }
}

}  // namespace nox_navigation

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nox_navigation::TwistArbiter>());
  rclcpp::shutdown();
  return 0;
}