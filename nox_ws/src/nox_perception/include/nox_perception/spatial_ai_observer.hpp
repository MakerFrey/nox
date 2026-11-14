#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <opencv2/dnn.hpp>
#include "nox_interfaces/msg/spatial_detection3_d.hpp"

#include <string>
#include <vector>
#include <memory>
#include <cmath>

namespace nox_perception {

struct Detection2D {
  cv::Rect bbox;
  std::string label;
  int class_id;
  float confidence;
};

class SpatialAiObserver : public rclcpp::Node {
public:
  explicit SpatialAiObserver(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg);
  void onDepthImage(const sensor_msgs::msg::Image::SharedPtr msg);
  void onRgbImage(const sensor_msgs::msg::Image::SharedPtr msg);
  void pollStockGstreamerCamera();

  std::vector<Detection2D> detectTargets(const cv::Mat & bgr_frame, const cv::Mat & depth_frame);
  float computeMedianDepthMeters(const cv::Rect & roi) const;

  std::string run_mode_;
  std::string camera_type_;
  std::string map_frame_;
  std::string camera_optical_frame_;
  std::string gst_pipeline_;
  std::string onnx_model_path_;

  double min_depth_m_{0.20};
  double max_depth_m_{8.50};
  double conf_threshold_{0.45};

  bool has_intrinsics_{false};
  double fx_{640.0}, fy_{640.0}, cx_{640.0}, cy_{360.0};
  cv::Mat latest_depth_;

  bool dnn_loaded_{false};
  cv::dnn::Net net_;
  cv::VideoCapture gst_cap_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr stock_rgb_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr hud_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<nox_interfaces::msg::SpatialDetection3D>::SharedPtr det3d_pub_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr rgb_sub_;
  rclcpp::TimerBase::SharedPtr gst_timer_;
};

} 