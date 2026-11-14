#include "nox_description/joint_state_sim_bridge.hpp"
#include <chrono>

namespace nox_description {

JointStateSimBridge::JointStateSimBridge(const rclcpp::NodeOptions & options)
: Node("joint_state_sim_bridge_node", options)
{
  run_mode_    = this->declare_parameter<std::string>("system.run_mode", "sim");
  hip_stand_   = this->declare_parameter<double>("stand_pose.hip_roll", 0.0);
  thigh_stand_ = this->declare_parameter<double>("stand_pose.thigh_pitch", 0.0);
  calf_stand_  = this->declare_parameter<double>("stand_pose.calf_pitch", 0.0);

  last_cmd_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
  last_pub_time_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());

  if (run_mode_ == "sim") {
    joint_pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);
    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&JointStateSimBridge::onCmdVel, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&JointStateSimBridge::publishJointStates, this));

    RCLCPP_INFO(this->get_logger(), "C++20 Sim 12-DOF Joint State Bridge active.");
  }
}

void JointStateSimBridge::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  linear_x_ = msg->linear.x;
  linear_y_ = msg->linear.y;
  angular_z_ = msg->angular.z;
  last_cmd_time_ = this->now();
}

void JointStateSimBridge::publishJointStates()
{
  const auto now = this->now();
  // Wait for /clock to start and never publish duplicate or backwards timestamps
  if (now.nanoseconds() == 0 || now <= last_pub_time_) {
    return;
  }
  last_pub_time_ = now;

  if (last_cmd_time_.nanoseconds() > 0 && (now - last_cmd_time_).seconds() > 0.5) {
    linear_x_ = 0.0;
    linear_y_ = 0.0;
    angular_z_ = 0.0;
  }

  const double speed = std::hypot(linear_x_, linear_y_) + 0.4 * std::abs(angular_z_);
  double swing_amp = 0.0;
  if (speed > 1e-3) {
    gait_phase_ += 0.20 * std::min(speed * 2.5, 2.0);
    swing_amp = std::min(0.25 * speed, 0.28);
  }

  const double diag_a = std::sin(gait_phase_) * swing_amp;
  const double diag_b = std::sin(gait_phase_ + M_PI) * swing_amp;

  sensor_msgs::msg::JointState js;
  js.header.stamp = now;
  js.name = {
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"
  };

  js.position = {
    hip_stand_, thigh_stand_ + diag_a, calf_stand_ - 0.6 * std::max(0.0, diag_a),
    hip_stand_, thigh_stand_ + diag_b, calf_stand_ - 0.6 * std::max(0.0, diag_b),
    hip_stand_, thigh_stand_ + diag_b, calf_stand_ - 0.6 * std::max(0.0, diag_b),
    hip_stand_, thigh_stand_ + diag_a, calf_stand_ - 0.6 * std::max(0.0, diag_a)
  };

  joint_pub_->publish(js);
}

}  // namespace nox_description

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nox_description::JointStateSimBridge>());
  rclcpp::shutdown();
  return 0;
}