#include "go2_nox/go2_hardware_bridge_node.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstring>

namespace go2_nox {

Go2HardwareBridge::Go2HardwareBridge(const rclcpp::NodeOptions & options)
: Node("go2_hardware_bridge_node", options)
{
  run_mode_             = declare_parameter<std::string>("system.run_mode", "sim");
  odom_frame_           = declare_parameter<std::string>("frames.odom_frame", "odom");
  base_footprint_frame_ = declare_parameter<std::string>("frames.base_footprint_frame", "base_footprint");
  base_imu_frame_       = declare_parameter<std::string>("frames.base_imu_frame", "imu_link");
  l1_lidar_frame_       = declare_parameter<std::string>("frames.l1_lidar_frame", "utlidar_lidar");

  cmd_timeout_sec_ = declare_parameter<double>("control.cmd_vel_timeout_sec", 0.4);
  bool auto_stand  = declare_parameter<bool>("control.auto_stand_on_start", true);
  min_l1_range_    = declare_parameter<double>("l1_filter.min_range_m", 0.12);
  max_l1_range_    = declare_parameter<double>("l1_filter.max_range_m", 15.0);
  crop_min_        = declare_parameter<std::vector<double>>("l1_filter.crop_box_min", {-0.55, -0.25, -0.35});
  crop_max_        = declare_parameter<std::vector<double>>("l1_filter.crop_box_max", {0.10, 0.25, 0.25});

  last_cmd_time_ = now();
  last_l1_time_  = now();

  l1_filtered_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/utlidar/cloud_filtered", 10);
  state_pub_       = create_publisher<nox_interfaces::msg::SystemState>("/nox/system_state", 10);

  l1_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "/utlidar/cloud", rclcpp::SensorDataQoS(),
    std::bind(&Go2HardwareBridge::onL1Cloud, this, std::placeholders::_1));

  mode_srv_ = create_service<nox_interfaces::srv::SetAutonomyMode>(
    "/nox/set_autonomy_mode",
    std::bind(&Go2HardwareBridge::onModeService, this, std::placeholders::_1, std::placeholders::_2));

  if (run_mode_ == "real") {
    odom_pub_  = create_publisher<nav_msgs::msg::Odometry>("/go2/leg_odom", 20);
    imu_pub_   = create_publisher<sensor_msgs::msg::Imu>("/go2/body_imu", 50);
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", 20);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, std::bind(&Go2HardwareBridge::onCmdVel, this, std::placeholders::_1));

#ifdef HAS_UNITREE_ROS2
    sport_req_pub_ = create_publisher<unitree_api::msg::Request>("/api/sport/request", 10);
    sport_state_sub_ = create_subscription<unitree_go::msg::SportModeState>(
      "/sportmodestate", 20, std::bind(&Go2HardwareBridge::onSportModeState, this, std::placeholders::_1));
    low_state_sub_ = create_subscription<unitree_go::msg::LowState>(
      "/lowstate", 20, std::bind(&Go2HardwareBridge::onLowState, this, std::placeholders::_1));

    if (auto_stand) {
      sendSportRequest(API_ID_RECOVERY_STAND);
      sendSportRequest(API_ID_BALANCE_STAND);
    }
    RCLCPP_INFO(get_logger(), "go2_nox REAL hardware bridge active (unitree_sdk2 DDS connected).");
#else
    (void)auto_stand;
    RCLCPP_WARN(get_logger(), "Built without unitree_go/unitree_api headers. Source ~/unitree_ros2/setup.sh and rebuild for real hardware.");
#endif
  } else {
    RCLCPP_INFO(get_logger(), "go2_nox running in SIM mode (filtering L1 cloud & publishing /nox/system_state).");
  }

  watchdog_timer_ = create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&Go2HardwareBridge::onWatchdogTimer, this));
}

void Go2HardwareBridge::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  last_cmd_time_ = now();
  if (current_mode_ == nox_interfaces::msg::SystemState::MODE_EMERGENCY_DAMP) {
    return;
  }

#ifdef HAS_UNITREE_ROS2
  const double vx   = std::clamp(msg->linear.x, -1.5, 1.5);
  const double vy   = std::clamp(msg->linear.y, -0.6, 0.6);
  const double vyaw = std::clamp(msg->angular.z, -2.0, 2.0);

  if (std::abs(vx) < 1e-3 && std::abs(vy) < 1e-3 && std::abs(vyaw) < 1e-3) {
    if (moving_) {
      sendSportRequest(API_ID_STOP_MOVE);
      moving_ = false;
    }
  } else {
    char buf[128];
    std::snprintf(buf, sizeof(buf), "{\"x\":%.3f,\"y\":%.3f,\"z\":%.3f}", vx, vy, vyaw);
    sendSportRequest(API_ID_MOVE, std::string(buf));
    moving_ = true;
  }
#else
  (void)msg;
#endif
}

void Go2HardwareBridge::onL1Cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  last_l1_time_ = now();
  l1_online_ = true;

  auto out = std::make_shared<sensor_msgs::msg::PointCloud2>();
  out->header = msg->header;
  if (out->header.frame_id.empty()) {
    out->header.frame_id = l1_lidar_frame_;
  }

  sensor_msgs::PointCloud2Modifier mod(*out);
  mod.setPointCloud2FieldsByString(1, "xyz");

  std::vector<float> valid_pts;
  valid_pts.reserve(msg->width * msg->height * 3);

  sensor_msgs::PointCloud2ConstIterator<float> it_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(*msg, "z");

  for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z) {
    const float x = *it_x, y = *it_y, z = *it_z;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

    if (x > crop_min_[0] && x < crop_max_[0] &&
        y > crop_min_[1] && y < crop_max_[1] &&
        z > crop_min_[2] && z < crop_max_[2]) {
      continue;  // Exclude hits on Go2 front legs/chassis
    }

    const double r = std::hypot(x, y, z);
    if (r < min_l1_range_ || r > max_l1_range_) continue;

    valid_pts.push_back(x);
    valid_pts.push_back(y);
    valid_pts.push_back(z);
  }

  const size_t num_pts = valid_pts.size() / 3;
  mod.resize(num_pts);
  if (num_pts > 0) {
    std::memcpy(out->data.data(), valid_pts.data(), valid_pts.size() * sizeof(float));
  }
  l1_filtered_pub_->publish(*out);
}

void Go2HardwareBridge::onWatchdogTimer()
{
  const auto current_time = now();
#ifdef HAS_UNITREE_ROS2
  if (run_mode_ == "real" && moving_ && (current_time - last_cmd_time_).seconds() > cmd_timeout_sec_) {
    sendSportRequest(API_ID_STOP_MOVE);
    moving_ = false;
  }
#endif

  if ((current_time - last_l1_time_).seconds() > 1.5) {
    l1_online_ = false;
  }

  nox_interfaces::msg::SystemState st;
  st.header.stamp = current_time;
  st.current_mode = current_mode_;
  st.mode_name = (current_mode_ == nox_interfaces::msg::SystemState::MODE_AUTONOMOUS_SLAM) ? "AUTONOMOUS_SLAM" :
                 (current_mode_ == nox_interfaces::msg::SystemState::MODE_EMERGENCY_DAMP) ? "EMERGENCY_DAMP" : "STAND_READY";
  st.is_simulation = (run_mode_ == "sim");
  st.battery_voltage = battery_voltage_;
  st.battery_percentage = battery_pct_;
  st.l1_online = l1_online_;
  state_pub_->publish(st);
}

void Go2HardwareBridge::onModeService(
  const std::shared_ptr<nox_interfaces::srv::SetAutonomyMode::Request> req,
  std::shared_ptr<nox_interfaces::srv::SetAutonomyMode::Response> res)
{
  current_mode_ = req->target_mode;
#ifdef HAS_UNITREE_ROS2
  if (run_mode_ == "real") {
    if (current_mode_ == nox_interfaces::msg::SystemState::MODE_EMERGENCY_DAMP) {
      sendSportRequest(API_ID_DAMP);
    } else if (current_mode_ == nox_interfaces::msg::SystemState::MODE_STAND_READY) {
      sendSportRequest(API_ID_RECOVERY_STAND);
      sendSportRequest(API_ID_BALANCE_STAND);
    }
  }
#endif
  res->success = true;
  res->message = "Mode updated to " + std::to_string(current_mode_);
}

#ifdef HAS_UNITREE_ROS2
void Go2HardwareBridge::onSportModeState(const unitree_go::msg::SportModeState::SharedPtr msg)
{
  const auto stamp = now();

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_footprint_frame_;
  odom.pose.pose.position.x = msg->position[0];
  odom.pose.pose.position.y = msg->position[1];
  odom.pose.pose.position.z = msg->position[2];
  odom.pose.pose.orientation.w = msg->imu_state.quaternion[0];
  odom.pose.pose.orientation.x = msg->imu_state.quaternion[1];
  odom.pose.pose.orientation.y = msg->imu_state.quaternion[2];
  odom.pose.pose.orientation.z = msg->imu_state.quaternion[3];
  odom.twist.twist.linear.x  = msg->velocity[0];
  odom.twist.twist.linear.y  = msg->velocity[1];
  odom.twist.twist.linear.z  = msg->velocity[2];
  odom.twist.twist.angular.z = msg->yaw_speed;
  odom_pub_->publish(odom);

  sensor_msgs::msg::Imu imu;
  imu.header.stamp = stamp;
  imu.header.frame_id = base_imu_frame_;
  imu.orientation = odom.pose.pose.orientation;
  imu.angular_velocity.x = msg->imu_state.gyroscope[0];
  imu.angular_velocity.y = msg->imu_state.gyroscope[1];
  imu.angular_velocity.z = msg->imu_state.gyroscope[2];
  imu.linear_acceleration.x = msg->imu_state.accelerometer[0];
  imu.linear_acceleration.y = msg->imu_state.accelerometer[1];
  imu.linear_acceleration.z = msg->imu_state.accelerometer[2];
  imu_pub_->publish(imu);
}

void Go2HardwareBridge::onLowState(const unitree_go::msg::LowState::SharedPtr msg)
{
  battery_voltage_ = msg->power_v;
  battery_pct_     = static_cast<float>(msg->bms_state.soc);

  sensor_msgs::msg::JointState js;
  js.header.stamp = now();
  js.name = {
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"
  };
  js.position.reserve(12);
  js.velocity.reserve(12);
  js.effort.reserve(12);

  for (size_t i = 0; i < 12; ++i) {
    js.position.push_back(msg->motor_state[i].q);
    js.velocity.push_back(msg->motor_state[i].dq);
    js.effort.push_back(msg->motor_state[i].tau_est);
  }
  joint_pub_->publish(js);
}

void Go2HardwareBridge::sendSportRequest(int64_t api_id, const std::string & json_params)
{
  unitree_api::msg::Request req;
  req.header.identity.id = now().nanoseconds();
  req.header.identity.api_id = api_id;
  req.parameter = json_params;
  sport_req_pub_->publish(req);
}
#endif

} 

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<go2_nox::Go2HardwareBridge>());
  rclcpp::shutdown();
  return 0;
}