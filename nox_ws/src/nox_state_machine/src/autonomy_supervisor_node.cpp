#include "nox_state_machine/autonomy_supervisor.hpp"
#include <chrono>

namespace nox_state_machine {

AutonomySupervisor::AutonomySupervisor(const rclcpp::NodeOptions & options)
: Node("autonomy_supervisor_node", options)
{
  map_frame_     = declare_parameter<std::string>("frames.map_frame", "map");
  autonomy_auto_ = declare_parameter<bool>("system.autonomy_auto", false);
  loop_patrol_   = declare_parameter<bool>("mission.loop_patrol", true);
  waypoints_xy_  = declare_parameter<std::vector<double>>(
    "mission.patrol_waypoints_xy", {1.5, 0.0, 1.5, 1.5, 0.0, 1.5, 0.0, 0.0});

  joy_sub_ = create_subscription<sensor_msgs::msg::Joy>(
    "/joy", 10, std::bind(&AutonomySupervisor::onJoy, this, std::placeholders::_1));

  trigger_srv_ = create_service<std_srvs::srv::Trigger>(
    "/nox/trigger_autonomy",
    std::bind(&AutonomySupervisor::onTriggerService, this, std::placeholders::_1, std::placeholders::_2));

  mode_client_ = create_client<nox_interfaces::srv::SetAutonomyMode>("/nox/set_autonomy_mode");
  nav_client_  = rclcpp_action::create_client<NavigateToPose>(this, "/navigate_to_pose");

  if (autonomy_auto_) {
    autostart_timer_ = create_wall_timer(
      std::chrono::seconds(6), [this]() {
        autostart_timer_->cancel();
        startAutonomousMission();
      });
  }

  RCLCPP_INFO(get_logger(), "C++20 Autonomy Supervisor ready. Call /nox/trigger_autonomy or press START on controller.");
}

void AutonomySupervisor::onJoy(const sensor_msgs::msg::Joy::SharedPtr msg)
{
  // Button 7 (Start) engages autonomous patrol; Button 1 (B) triggers emergency damping
  if (msg->buttons.size() > 7 && msg->buttons[7] == 1 && !mission_active_) {
    startAutonomousMission();
  } else if (msg->buttons.size() > 1 && msg->buttons[1] == 1) {
    mission_active_ = false;
    nav_client_->async_cancel_all_goals();
    requestRobotMode(nox_interfaces::msg::SystemState::MODE_EMERGENCY_DAMP);
  }
}

void AutonomySupervisor::onTriggerService(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (!mission_active_) {
    startAutonomousMission();
    res->success = true;
    res->message = "Autonomous patrol mission started.";
  } else {
    mission_active_ = false;
    nav_client_->async_cancel_all_goals();
    requestRobotMode(nox_interfaces::msg::SystemState::MODE_STAND_READY);
    res->success = true;
    res->message = "Autonomous patrol mission stopped.";
  }
}

void AutonomySupervisor::startAutonomousMission()
{
  mission_active_ = true;
  current_wp_idx_ = 0;
  requestRobotMode(nox_interfaces::msg::SystemState::MODE_AUTONOMOUS_SLAM);
  sendNextWaypoint();
}

void AutonomySupervisor::sendNextWaypoint()
{
  if (!mission_active_ || waypoints_xy_.size() < 2) return;

  if (!nav_client_->wait_for_action_server(std::chrono::seconds(2))) {
    RCLCPP_WARN(get_logger(), "Nav2 /navigate_to_pose server not yet online; mission queued.");
    return;
  }

  const size_t num_wps = waypoints_xy_.size() / 2;
  if (current_wp_idx_ >= num_wps) {
    if (loop_patrol_) {
      current_wp_idx_ = 0;
    } else {
      mission_active_ = false;
      RCLCPP_INFO(get_logger(), "Autonomous patrol completed.");
      return;
    }
  }

  NavigateToPose::Goal goal;
  goal.pose.header.stamp = now();
  goal.pose.header.frame_id = map_frame_;
  goal.pose.pose.position.x = waypoints_xy_[current_wp_idx_ * 2];
  goal.pose.pose.position.y = waypoints_xy_[current_wp_idx_ * 2 + 1];
  goal.pose.pose.orientation.w = 1.0;

  RCLCPP_INFO(get_logger(), "Dispatching Waypoint %zu: [X: %.2f, Y: %.2f]",
              current_wp_idx_ + 1, goal.pose.pose.position.x, goal.pose.pose.position.y);

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions opts;
  opts.result_callback = [this](const GoalHandleNav::WrappedResult & result) {
    if (mission_active_ && result.code == rclcpp_action::ResultCode::SUCCEEDED) {
      ++current_wp_idx_;
      sendNextWaypoint();
    }
  };
  nav_client_->async_send_goal(goal, opts);
}

void AutonomySupervisor::requestRobotMode(uint8_t mode)
{
  if (!mode_client_->service_is_ready()) return;
  auto req = std::make_shared<nox_interfaces::srv::SetAutonomyMode::Request>();
  req->target_mode = mode;
  mode_client_->async_send_request(req);
}

}  // namespace nox_state_machine

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nox_state_machine::AutonomySupervisor>());
  rclcpp::shutdown();
  return 0;
}