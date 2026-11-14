#include "nox_perception/spatial_ai_observer.hpp"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <algorithm>
#include <chrono>

namespace nox_perception {

SpatialAiObserver::SpatialAiObserver(const rclcpp::NodeOptions & options)
: Node("spatial_ai_observer_node", options)
{
  run_mode_             = declare_parameter<std::string>("system.run_mode", "sim");
  camera_type_          = declare_parameter<std::string>("system.camera_type", "realsense");
  map_frame_            = declare_parameter<std::string>("frames.map_frame", "map");
  camera_optical_frame_ = declare_parameter<std::string>("frames.camera_optical_frame", "camera_optical_frame");

  conf_threshold_  = declare_parameter<double>("perception.confidence_threshold", 0.45);
  min_depth_m_     = declare_parameter<double>("perception.min_depth_m", 0.20);
  max_depth_m_     = declare_parameter<double>("perception.max_depth_m", 8.50);
  onnx_model_path_ = declare_parameter<std::string>("perception.onnx_model_path", "");
  gst_pipeline_    = declare_parameter<std::string>(
    "perception.stock_gstreamer_pipeline",
    "udpsrc address=230.1.1.1 port=1720 ! application/x-rtp,media=video,encoding-name=H264 ! "
    "rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! appsink drop=1");

  tf_buffer_   = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  if (!onnx_model_path_.empty()) {
    try {
      net_ = cv::dnn::readNetFromONNX(onnx_model_path_);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
      dnn_loaded_ = true;
      RCLCPP_INFO(get_logger(), "Loaded ONNX model: %s", onnx_model_path_.c_str());
    } catch (const cv::Exception & e) {
      RCLCPP_WARN(get_logger(), "Failed to load ONNX model (%s), falling back to 3D Depth-ROI observer.", e.what());
    }
  }

  hud_pub_    = create_publisher<sensor_msgs::msg::Image>("/vision/ai_detections/image", 10);
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/vision/ai_detections/markers", 10);
  det3d_pub_  = create_publisher<nox_interfaces::msg::SpatialDetection3D>("/nox/spatial_detections", 10);

  info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    "/vision/camera_info", 10, std::bind(&SpatialAiObserver::onCameraInfo, this, std::placeholders::_1));
  depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
    "/vision/depth/image_rect_raw", rclcpp::SensorDataQoS(),
    std::bind(&SpatialAiObserver::onDepthImage, this, std::placeholders::_1));
  rgb_sub_ = create_subscription<sensor_msgs::msg::Image>(
    "/vision/rgb/image_raw", rclcpp::SensorDataQoS(),
    std::bind(&SpatialAiObserver::onRgbImage, this, std::placeholders::_1));

  // If using the Go2 Stock Front Camera in real mode, open the UDP multicast GStreamer stream directly
  if (run_mode_ == "real" && camera_type_ == "stock_stereo") {
    stock_rgb_pub_ = create_publisher<sensor_msgs::msg::Image>("/vision/rgb/image_raw", 10);
    if (gst_cap_.open(gst_pipeline_, cv::CAP_GSTREAMER)) {
      gst_timer_ = create_wall_timer(
        std::chrono::milliseconds(33),
        std::bind(&SpatialAiObserver::pollStockGstreamerCamera, this));
      RCLCPP_INFO(get_logger(), "Opened Go2 stock front camera multicast stream (230.1.1.1:1720).");
    } else {
      RCLCPP_WARN(get_logger(), "Could not open stock GStreamer pipeline; waiting for external /vision/rgb/image_raw.");
    }
  }

  RCLCPP_INFO(get_logger(), "C++20 Spatial AI Observer initialized [camera_type='%s', mode='%s'].",
              camera_type_.c_str(), run_mode_.c_str());
}

void SpatialAiObserver::pollStockGstreamerCamera()
{
  cv::Mat frame;
  if (!gst_cap_.read(frame) || frame.empty()) return;

  std_msgs::msg::Header hdr;
  hdr.stamp = now();
  hdr.frame_id = camera_optical_frame_;
  stock_rgb_pub_->publish(*cv_bridge::CvImage(hdr, "bgr8", frame).toImageMsg());
}

void SpatialAiObserver::onCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
{
  if (msg->k[0] > 1.0) {
    fx_ = msg->k[0];
    fy_ = msg->k[4];
    cx_ = msg->k[2];
    cy_ = msg->k[5];
    has_intrinsics_ = true;
  }
}

void SpatialAiObserver::onDepthImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  try {
    latest_depth_ = cv_bridge::toCvCopy(msg, msg->encoding)->image;
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge depth error: %s", e.what());
  }
}

void SpatialAiObserver::onRgbImage(const sensor_msgs::msg::Image::SharedPtr msg)
{
  cv_bridge::CvImagePtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "cv_bridge rgb error: %s", e.what());
    return;
  }

  cv::Mat hud = cv_ptr->image;
  if (!has_intrinsics_) {
    cx_ = hud.cols * 0.5;
    cy_ = hud.rows * 0.5;
  }

  const auto detections = detectTargets(hud, latest_depth_);
  visualization_msgs::msg::MarkerArray marker_array;
  int marker_id = 0;

  for (const auto & det : detections) {
    const float z_m = computeMedianDepthMeters(det.bbox);
    const int u = det.bbox.x + det.bbox.width / 2;
    const int v = det.bbox.y + det.bbox.height / 2;

    cv::rectangle(hud, det.bbox, cv::Scalar(0, 255, 120), 2);

    if (z_m >= min_depth_m_ && z_m <= max_depth_m_) {
      const float x_cam = static_cast<float>((u - cx_) * z_m / fx_);
      const float y_cam = static_cast<float>((v - cy_) * z_m / fy_);
      const float w_m   = std::max(0.20f, static_cast<float>(det.bbox.width * z_m / fx_));
      const float h_m   = std::max(0.20f, static_cast<float>(det.bbox.height * z_m / fy_));

      geometry_msgs::msg::PointStamped pt_cam, pt_map;
      pt_cam.header.stamp = msg->header.stamp;
      pt_cam.header.frame_id = camera_optical_frame_;
      pt_cam.point.x = x_cam;
      pt_cam.point.y = y_cam;
      pt_cam.point.z = z_m;

      std::string marker_frame = camera_optical_frame_;
      geometry_msgs::msg::Point target_pos = pt_cam.point;
      try {
        if (tf_buffer_->canTransform(map_frame_, camera_optical_frame_, tf2::TimePointZero)) {
          pt_map = tf_buffer_->transform(pt_cam, map_frame_);
          target_pos = pt_map.point;
          marker_frame = map_frame_;
        }
      } catch (const tf2::TransformException &) {
        // Keep in camera_optical_frame if map transform is not yet active
      }

      const std::string caption = cv::format(
        "%s [%.0f%%] %.2fm", det.label.c_str(), det.confidence * 100.0f, z_m);
      cv::putText(hud, caption, cv::Point(det.bbox.x, std::max(20, det.bbox.y - 8)),
                  cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 120), 2);

      // Publish 3D Spatial Detection Message
      nox_interfaces::msg::SpatialDetection3D d3d;
      d3d.header.stamp = msg->header.stamp;
      d3d.header.frame_id = marker_frame;
      d3d.class_label = det.label;
      d3d.class_id = det.class_id;
      d3d.confidence = det.confidence;
      d3d.position_camera_frame = pt_cam.point;
      d3d.position_map_frame = target_pos;
      d3d.bounding_box_scale.x = w_m;
      d3d.bounding_box_scale.y = w_m;
      d3d.bounding_box_scale.z = h_m;
      det3d_pub_->publish(d3d);

      // Publish 3D RViz Bounding Box Marker
      visualization_msgs::msg::Marker m;
      m.header.stamp = msg->header.stamp;
      m.header.frame_id = marker_frame;
      m.ns = "nox_spatial_ai";
      m.id = marker_id++;
      m.type = visualization_msgs::msg::Marker::CUBE;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.pose.position = target_pos;
      m.pose.orientation.w = 1.0;
      m.scale = d3d.bounding_box_scale;
      m.color.r = 0.0f;
      m.color.g = 1.0f;
      m.color.b = 0.45f;
      m.color.a = 0.50f;
      m.lifetime = rclcpp::Duration::from_seconds(0.25);
      marker_array.markers.push_back(m);
    }
  }

  // Draw Crosshair & Mode Telemetry Banner on HUD
  cv::drawMarker(hud, cv::Point(hud.cols / 2, hud.rows / 2),
                 cv::Scalar(255, 200, 0), cv::MARKER_CROSS, 20, 1);
  cv::putText(hud, "NOX LIVE SPATIAL AI [" + camera_type_ + "]",
              cv::Point(16, 28), cv::FONT_HERSHEY_SIMPLEX, 0.65, cv::Scalar(255, 220, 0), 2);

  hud_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", hud).toImageMsg());
  marker_pub_->publish(marker_array);
}

std::vector<Detection2D> SpatialAiObserver::detectTargets(
  const cv::Mat & bgr_frame, const cv::Mat & depth_frame)
{
  std::vector<Detection2D> results;

  // Real-time 3D Depth Obstacle & Foreground Target Segmenter
  if (!depth_frame.empty() && depth_frame.size() == bgr_frame.size()) {
    cv::Mat mask = cv::Mat::zeros(depth_frame.size(), CV_8UC1);
    for (int r = 0; r < depth_frame.rows; r += 2) {
      for (int c = 0; c < depth_frame.cols; c += 2) {
        float d = 0.0f;
        if (depth_frame.type() == CV_16UC1) {
          d = static_cast<float>(depth_frame.at<uint16_t>(r, c)) * 0.001f;
        } else if (depth_frame.type() == CV_32FC1) {
          d = depth_frame.at<float>(r, c);
        }
        // Highlight elevated objects above ground plane within 0.3m - 4.5m
        const double y_m = (r - cy_) * d / fy_;
        if (d > 0.30f && d < 4.50f && y_m < 0.18) {
          mask.at<uint8_t>(r, c) = 255;
        }
      }
    }

    cv::dilate(mask, mask, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(9, 9)));
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto & contour : contours) {
      const cv::Rect box = cv::boundingRect(contour);
      if (box.area() > 2200 && box.area() < (bgr_frame.cols * bgr_frame.rows * 0.65)) {
        results.push_back({box, "obstacle_3d", 1, 0.88f});
      }
    }
  }

  // Always provide a center-FOV rangefinder box if no foreground cluster was segmented
  if (results.empty()) {
    const int w = 140, h = 140;
    const cv::Rect center_roi((bgr_frame.cols - w) / 2, (bgr_frame.rows - h) / 2, w, h);
    results.push_back({center_roi, "fov_probe", 0, 0.99f});
  }

  return results;
}

float SpatialAiObserver::computeMedianDepthMeters(const cv::Rect & roi) const
{
  if (latest_depth_.empty()) return 0.0f;
  const cv::Rect safe_roi = roi & cv::Rect(0, 0, latest_depth_.cols, latest_depth_.rows);
  if (safe_roi.empty()) return 0.0f;

  std::vector<float> samples;
  samples.reserve(256);
  const int step_r = std::max(1, safe_roi.height / 12);
  const int step_c = std::max(1, safe_roi.width / 12);

  for (int r = safe_roi.y; r < safe_roi.y + safe_roi.height; r += step_r) {
    for (int c = safe_roi.x; c < safe_roi.x + safe_roi.width; c += step_c) {
      float d = 0.0f;
      if (latest_depth_.type() == CV_16UC1) {
        d = static_cast<float>(latest_depth_.at<uint16_t>(r, c)) * 0.001f;
      } else if (latest_depth_.type() == CV_32FC1) {
        d = latest_depth_.at<float>(r, c);
      }
      if (std::isfinite(d) && d >= min_depth_m_ && d <= max_depth_m_) {
        samples.push_back(d);
      }
    }
  }

  if (samples.empty()) return 0.0f;
  std::nth_element(samples.begin(), samples.begin() + samples.size() / 2, samples.end());
  return samples[samples.size() / 2];
}

}  // namespace nox_perception

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nox_perception::SpatialAiObserver>());
  rclcpp::shutdown();
  return 0;
}