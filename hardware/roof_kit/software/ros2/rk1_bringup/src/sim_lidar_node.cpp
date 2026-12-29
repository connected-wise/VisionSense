// SPDX-License-Identifier: Apache-2.0
// Point clouds without a lidar, on the topics and with the fields of ouster_ros 0.15.3 (ouster_ros::Point in os_point.h).
// The scene is a flat road and a wall around the car. No range noise, no missing points except the sky.
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rk1_bringup
{

struct alignas(16) Point
{
  float x, y, z, w, intensity;
  uint32_t t;
  uint16_t reflectivity, ring, ambient, pad;
  uint32_t range;
};
static_assert(sizeof(Point) == 48);

class SimLidarNode : public rclcpp::Node
{
public:
  explicit SimLidarNode(const rclcpp::NodeOptions & options)
  : Node("os_driver", options)
  {
    const auto frame = declare_parameter("point_cloud_frame", std::string("lidar_top_base_link"));
    rate_ = declare_parameter("rate", 10.0);
    columns_ = static_cast<uint32_t>(declare_parameter<int64_t>("columns", 512));   // a real scan has 1024 or 2048
    beams_ = static_cast<uint32_t>(declare_parameter<int64_t>("beams", 128));
    height_ = declare_parameter("height", 2.0);
    wall_ = declare_parameter("wall", 40.0);
    if (rate_ <= 0.0 || columns_ < 2 || beams_ < 2) {
      throw std::invalid_argument("rate, columns or beams");
    }
    build(frame);
    points_ = create_publisher<sensor_msgs::msg::PointCloud2>("points", 5);
    scan_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("scan", 5);
    timer_ = create_wall_timer(std::chrono::milliseconds(2), [this] {tick();});
  }

private:
  void build(const std::string & frame)
  {
    using F = sensor_msgs::msg::PointField;
    const auto field = [this](const char * name, size_t offset, uint8_t type) {
        F f;
        f.name = name;
        f.offset = static_cast<uint32_t>(offset);
        f.datatype = type;
        f.count = 1;
        cloud_.fields.push_back(f);
      };
    field("x", offsetof(Point, x), F::FLOAT32);
    field("y", offsetof(Point, y), F::FLOAT32);
    field("z", offsetof(Point, z), F::FLOAT32);
    field("intensity", offsetof(Point, intensity), F::FLOAT32);
    field("t", offsetof(Point, t), F::UINT32);
    field("reflectivity", offsetof(Point, reflectivity), F::UINT16);
    field("ring", offsetof(Point, ring), F::UINT16);
    field("ambient", offsetof(Point, ambient), F::UINT16);
    field("range", offsetof(Point, range), F::UINT32);
    cloud_.header.frame_id = scan_.header.frame_id = frame;
    cloud_.height = beams_;
    cloud_.width = columns_;
    cloud_.point_step = sizeof(Point);
    cloud_.row_step = cloud_.point_step * columns_;
    cloud_.is_dense = true;
    cloud_.data.resize(size_t{cloud_.row_step} * beams_);
    scan_.angle_min = static_cast<float>(-M_PI);
    scan_.angle_increment = static_cast<float>(2 * M_PI / columns_);
    scan_.angle_max = scan_.angle_min + scan_.angle_increment * static_cast<float>(columns_ - 1);
    scan_.range_min = 0.5f;
    scan_.range_max = 200.0f;
    scan_.scan_time = static_cast<float>(1.0 / rate_);
    scan_.time_increment = scan_.scan_time / static_cast<float>(columns_);
    scan_.ranges.resize(columns_);
    for (uint32_t b = 0; b < beams_; b++) {
      const double up = (22.0 - 44.0 * b / (beams_ - 1)) * M_PI / 180;
      for (uint32_t c = 0; c < columns_; c++) {
        const double a = -M_PI + 2 * M_PI * c / columns_;
        double flat = wall_;                                     // horizontal distance
        double r = flat / std::cos(up);
        if (up < 0 && -height_ / std::tan(up) < flat) {
          flat = -height_ / std::tan(up);
          r = -height_ / std::sin(up);
        }
        Point p{};
        if (flat * std::tan(up) < 6.0) {                         // the wall is 8 m high, above it is sky: all zero
          p.x = static_cast<float>(flat * std::cos(a));
          p.y = static_cast<float>(flat * std::sin(a));
          p.z = static_cast<float>(r * std::sin(up));
          p.w = 1.0f;
          p.intensity = 100.0f;
          p.reflectivity = 50;
          p.range = static_cast<uint32_t>(r * 1000);
        }
        p.t = static_cast<uint32_t>(1e9 / rate_ * c / columns_);
        p.ring = static_cast<uint16_t>(b);
        std::memcpy(&cloud_.data[(size_t{b} * columns_ + c) * sizeof(Point)], &p, sizeof p);
        if (b == beams_ / 2) {
          scan_.ranges[c] = static_cast<float>(p.range) * 0.001f;
        }
      }
    }
  }

  // Scans start at even parts of the second, as with phase lock.
  void tick()
  {
    const int64_t now = get_clock()->now().nanoseconds();
    const int64_t period = static_cast<int64_t>(1e9 / rate_);
    const int64_t number = now / period - 1;          // the scan that has ended last
    if (number <= last_) {
      return;
    }
    last_ = number;
    cloud_.header.stamp = scan_.header.stamp = rclcpp::Time(number * period);
    points_->publish(cloud_);
    scan_pub_->publish(scan_);
  }

  double rate_, height_, wall_;
  uint32_t columns_, beams_;
  int64_t last_ = 0;
  sensor_msgs::msg::PointCloud2 cloud_;
  sensor_msgs::msg::LaserScan scan_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rk1_bringup

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_bringup::SimLidarNode)
