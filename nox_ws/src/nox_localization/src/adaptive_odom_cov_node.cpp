#include "nox_localization/adaptive_odom_cov_node.hpp"
#include <algorithm>

namespace nox_localization {

AdaptiveOdomCovNode::AdaptiveOdomCovNode(const rclcpp::NodeOptions & options)
: Node("adaptive_odom_cov_node", options)
{
  odom_frame_           = declare_parameter<std::string>("frames.odom_frame", "odom");
  base_footprint_frame_ = declare_parameter<std::string>("frames.base_footprint_frame", "base_footprint");
  base_vel_var_         = declare_parameter<double>("localization.base_velocity_variance", 0.015);
  slip_gain_            = declare_parameter<double>("localization.slip_covariance_gain", 4.5);

  adapted_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/go2/leg_odom_adapted", 20);

  imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
    "/go2/body_imu", 50,
    std::bind(&AdaptiveOdomCovNode::onBodyImu, this, std::placeholders::_1));

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "/go2/leg_odom", 20,
    std::bind(&AdaptiveOdomCovNode::onLegOdom, this, std::placeholders::_1));

  RCLCPP_INFO(get_logger(), "C++20 Adaptive Quadruped Slip Covariance Pre-Filter active.");
}

void AdaptiveOdomCovNode::onBodyImu(const sensor_msgs::msg::Imu::SharedPtr msg)
{
  latest_gyro_z_ = msg->angular_velocity.z;
  latest_accel_norm_ = std::hypot(
    msg->linear_acceleration.x,
    msg->linear_acceleration.y,
    msg->linear_acceleration.z);
}

void AdaptiveOdomCovNode::onLegOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  auto out = *msg;
  out.header.frame_id = odom_frame_;
  out.child_frame_id  = base_footprint_frame_;

  // Quantify kinematic foot-slip from yaw-rate discrepancy and foot-impact shock
  const double yaw_discrepancy = std::abs(msg->twist.twist.angular.z - latest_gyro_z_);
  const double impact_shock    = std::max(0.0, std::abs(latest_accel_norm_ - 9.81) - 1.5);
  const double slip_factor     = 1.0 + slip_gain_ * (yaw_discrepancy + 0.35 * impact_shock);

  const double vx_var   = base_vel_var_ * slip_factor;
  const double vy_var   = base_vel_var_ * 1.5 * slip_factor;
  const double vz_var   = base_vel_var_ * 2.5 * slip_factor;
  const double vyaw_var = base_vel_var_ * slip_factor;

  out.twist.covariance.fill(0.0);
  out.twist.covariance[0]  = vx_var;    // linear x
  out.twist.covariance[7]  = vy_var;    // linear y
  out.twist.covariance[14] = vz_var;    // linear z
  out.twist.covariance[21] = 0.05;      // angular x
  out.twist.covariance[28] = 0.05;      // angular y
  out.twist.covariance[35] = vyaw_var;  // angular z

  adapted_odom_pub_->publish(out);
}

}  // namespace nox_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nox_localization::AdaptiveOdomCovNode>());
  rclcpp::shutdown();
  return 0;
}