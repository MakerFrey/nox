#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <atomic>
#include <string>
#include <thread>
#include <vector>
#include <cmath>
#include <cstdint>

namespace hesai_nox {

class HesaiXt16Node : public rclcpp::Node {
public:
  explicit HesaiXt16Node(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~HesaiXt16Node() override;

private:
  void onRawCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void udpReceiveLoop();

  std::string run_mode_;
  std::string xt16_frame_;
  int udp_port_{2368};
  double min_range_{0.20};
  double max_range_{80.0};
  std::vector<double> crop_min_{-0.38, -0.22, -0.45};
  std::vector<double> crop_max_{0.25, 0.22, 0.02};

  int sock_fd_{-1};
  std::atomic<bool> running_{false};
  std::thread udp_thread_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr filtered_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr raw_sub_;
};

} 