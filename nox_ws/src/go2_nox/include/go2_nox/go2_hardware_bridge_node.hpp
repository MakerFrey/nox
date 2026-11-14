#pragma once

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include "nox_interfaces/msg/system_state.hpp"
#include "nox_interfaces/srv/set_autonomy_mode.hpp"

#ifdef HAS_UNITREE_ROS2
#include "unitree_go/msg/sport_mode_state.hpp"
#include "unitree_go/msg/low_state.hpp"
#include "unitree_api/msg/request.hpp"
#endif

#include <string>
#include <vector>
#include <cmath>
#include <cstdint>

namespace go2_nox {

class Go2HardwareBridge : public rclcpp::Node {
public:
  explicit Go2HardwareBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  // Unitree Go2 Sport API IDs
  static constexpr int64_t API_ID_DAMP           = 1001;
  static constexpr int64_t API_ID_BALANCE_STAND  = 1002;
  static constexpr int64_t API_ID_STOP_MOVE      = 1003;
  static constexpr int64_t API_ID_STAND_UP       = 1004;
  static constexpr int64_t API_ID_STAND_DOWN     = 1005;
  static constexpr int64_t API_ID_RECOVERY_STAND = 1006;
  static constexpr int64_t API_ID_MOVE           = 1008;

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onL1Cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void onWatchdogTimer();
  void onModeService(
    const std::shared_ptr<nox_interfaces::srv::SetAutonomyMode::Request> req,
    std::shared_ptr<nox_interfaces::srv::SetAutonomyMode::Response> res);

#ifdef HAS_UNITREE_ROS2
  void onSportModeState(const unitree_go::msg::SportModeState::SharedPtr msg);
  void onLowState(const unitree_go::msg::LowState::SharedPtr msg);
  void sendSportRequest(int64_t api_id, const std::string & json_params = "{}");
#endif

  std::string run_mode_;
  std::string odom_frame_;
  std::string base_footprint_frame_;
  std::string base_imu_frame_;
  std::string l1_lidar_frame_;

  double cmd_timeout_sec_{0.4};
  double min_l1_range_{0.12};
  double max_l1_range_{15.0};
  std::vector<double> crop_min_{-0.55, -0.25, -0.35};
  std::vector<double> crop_max_{0.10, 0.25, 0.25};

  uint8_t current_mode_{nox_interfaces::msg::SystemState::MODE_STAND_READY};
  float battery_voltage_{28.8f};
  float battery_pct_{100.0f};
  bool l1_online_{false};
  bool moving_{false};
  rclcpp::Time last_cmd_time_;
  rclcpp::Time last_l1_time_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr l1_filtered_pub_;
  rclcpp::Publisher<nox_interfaces::msg::SystemState>::SharedPtr state_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr l1_sub_;
  rclcpp::Service<nox_interfaces::srv::SetAutonomyMode>::SharedPtr mode_srv_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;

#ifdef HAS_UNITREE_ROS2
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sport_req_pub_;
  rclcpp::Subscription<unitree_go::msg::SportModeState>::SharedPtr sport_state_sub_;
  rclcpp::Subscription<unitree_go::msg::LowState>::SharedPtr low_state_sub_;
#endif
};

} 