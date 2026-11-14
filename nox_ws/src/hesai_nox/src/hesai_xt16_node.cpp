#include "hesai_nox/hesai_xt16_node.hpp"
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <cstring>

namespace hesai_nox {

namespace {
// PandarXT-16 vertical elevation angles in radians (-15 deg to +15 deg, 2 deg step)
constexpr std::array<float, 16> kXt16ElevationsRad = {
  0.2617994f,  0.2268928f,  0.1919862f,  0.1570796f,
  0.1221730f,  0.0872665f,  0.0523599f,  0.0174533f,
 -0.0174533f, -0.0523599f, -0.0872665f, -0.1221730f,
 -0.1570796f, -0.1919862f, -0.2268928f, -0.2617994f
};
}  // namespace

HesaiXt16Node::HesaiXt16Node(const rclcpp::NodeOptions & options)
: Node("hesai_xt16_node", options)
{
  run_mode_   = declare_parameter<std::string>("system.run_mode", "sim");
  xt16_frame_ = declare_parameter<std::string>("frames.xt16_frame", "xt16_lidar");
  udp_port_   = declare_parameter<int>("hesai.udp_port", 2368);
  min_range_  = declare_parameter<double>("hesai.min_range_m", 0.20);
  max_range_  = declare_parameter<double>("hesai.max_range_m", 80.0);
  crop_min_   = declare_parameter<std::vector<double>>("hesai.body_crop_min", {-0.38, -0.22, -0.45});
  crop_max_   = declare_parameter<std::vector<double>>("hesai.body_crop_max", {0.25, 0.22, 0.02});

  filtered_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/xt16/lidar_points_filtered", 10);

  raw_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    "/xt16/lidar_points", rclcpp::SensorDataQoS(),
    std::bind(&HesaiXt16Node::onRawCloud, this, std::placeholders::_1));

  if (run_mode_ == "real") {
    raw_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/xt16/lidar_points", 10);
    running_ = true;
    udp_thread_ = std::thread(&HesaiXt16Node::udpReceiveLoop, this);
    RCLCPP_INFO(get_logger(), "Hesai PandarXT-16 C++20 UDP driver listening on port %d.", udp_port_);
  } else {
    RCLCPP_INFO(get_logger(), "Hesai PandarXT-16 node running in SIM filter mode.");
  }
}

HesaiXt16Node::~HesaiXt16Node()
{
  running_ = false;
  if (sock_fd_ >= 0) {
    ::close(sock_fd_);
  }
  if (udp_thread_.joinable()) {
    udp_thread_.join();
  }
}

void HesaiXt16Node::onRawCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
{
  auto out = std::make_shared<sensor_msgs::msg::PointCloud2>();
  out->header = msg->header;
  out->header.frame_id = xt16_frame_;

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
      continue;  // Exclude Go2 torso/cables below dorsal mount
    }

    const double dist = std::hypot(x, y, z);
    if (dist < min_range_ || dist > max_range_) continue;

    valid_pts.push_back(x);
    valid_pts.push_back(y);
    valid_pts.push_back(z);
  }

  const size_t n = valid_pts.size() / 3;
  mod.resize(n);
  if (n > 0) {
    std::memcpy(out->data.data(), valid_pts.data(), valid_pts.size() * sizeof(float));
  }
  filtered_pub_->publish(*out);
}

void HesaiXt16Node::udpReceiveLoop()
{
  sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
  if (sock_fd_ < 0) return;

  int rcvbuf = 16 * 1024 * 1024;
  ::setsockopt(sock_fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

  timeval tv{};
  tv.tv_sec = 0;
  tv.tv_usec = 200000;
  ::setsockopt(sock_fd_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(udp_port_));
  addr.sin_addr.s_addr = INADDR_ANY;

  if (::bind(sock_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    RCLCPP_ERROR(get_logger(), "Failed to bind UDP port %d for Hesai XT16.", udp_port_);
    return;
  }

  std::vector<float> sweep_xyz;
  sweep_xyz.reserve(28800 * 3);
  uint16_t prev_azimuth = 0;
  uint8_t buf[1500];

  while (running_ && rclcpp::ok()) {
    const ssize_t nbytes = ::recvfrom(sock_fd_, buf, sizeof(buf), 0, nullptr, nullptr);
    if (nbytes < 550) continue;

    // Verify Hesai PandarXT SOP bytes (0xEE 0xFF)
    if (buf[0] != 0xEE || buf[1] != 0xFF) continue;

    const uint8_t laser_num = buf[2];
    const uint8_t block_num = buf[3];
    if (laser_num != 16 || block_num != 8) continue;

    size_t offset = 12;  // 6-byte pre-header + 6-byte header
    for (uint8_t b = 0; b < block_num; ++b) {
      const uint16_t azimuth_raw = static_cast<uint16_t>(buf[offset] | (buf[offset + 1] << 8));
      offset += 2;

      if (azimuth_raw < prev_azimuth && !sweep_xyz.empty()) {
        sensor_msgs::msg::PointCloud2 cloud;
        cloud.header.stamp = now();
        cloud.header.frame_id = xt16_frame_;
        sensor_msgs::PointCloud2Modifier mod(cloud);
        mod.setPointCloud2FieldsByString(1, "xyz");
        const size_t pt_count = sweep_xyz.size() / 3;
        mod.resize(pt_count);
        std::memcpy(cloud.data.data(), sweep_xyz.data(), sweep_xyz.size() * sizeof(float));
        raw_pub_->publish(cloud);
        sweep_xyz.clear();
      }
      prev_azimuth = azimuth_raw;

      const float az_rad = static_cast<float>(azimuth_raw) * 0.01f * static_cast<float>(M_PI / 180.0);
      const float cos_az = std::cos(az_rad);
      const float sin_az = std::sin(az_rad);

      for (uint8_t ch = 0; ch < 16; ++ch) {
        const uint16_t dist_raw = static_cast<uint16_t>(buf[offset] | (buf[offset + 1] << 8));
        offset += 4;  // 2 bytes distance (4mm unit) + 1 byte reflectivity + 1 byte reserved
        if (dist_raw == 0) continue;

        const float r = static_cast<float>(dist_raw) * 0.004f;
        const float el = kXt16ElevationsRad[ch];
        const float xy = r * std::cos(el);
        sweep_xyz.push_back(xy * sin_az);
        sweep_xyz.push_back(xy * cos_az);
        sweep_xyz.push_back(r * std::sin(el));
      }
    }
  }
}

} 

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<hesai_nox::HesaiXt16Node>());
  rclcpp::shutdown();
  return 0;
}