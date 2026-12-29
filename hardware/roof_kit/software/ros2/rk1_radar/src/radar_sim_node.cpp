// SPDX-License-Identifier: Apache-2.0
// Target lists without a radar, on the topics and with the fields of the driver of the maker.
#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "rk1_radar/target_cloud.hpp"

namespace rk1_radar
{

class RadarSimNode : public rclcpp::Node
{
public:
  explicit RadarSimNode(const rclcpp::NodeOptions & options)
  : Node("smart_radar", options)
  {
    const auto topics = declare_parameter("driver_topics", std::vector<std::string>{});
    const double cycle = declare_parameter("cycle", 0.055);
    stamp_offset_ = declare_parameter("stamp_offset", 0.0);
    count_ = static_cast<int>(declare_parameter<int64_t>("targets", 40));
    for (const auto & t : topics) {
      pubs_.push_back(create_publisher<sensor_msgs::msg::PointCloud2>(t, 10));
    }
    timer_ = create_wall_timer(std::chrono::duration<double>(cycle), [this] {send();});
  }

private:
  void send()
  {
    const double t = now().seconds();
    for (size_t r = 0; r < pubs_.size(); r++) {
      std::vector<Target> list;
      for (int i = 0; i < count_; i++) {
        // Targets on a grid of angles that come and go in range.
        const double azimuth = (i % 8 - 3.5) * 0.12, speed = (i % 5 - 2) * 4.0;
        const double range = 10.0 + std::fmod(7.0 * i + 50.0 + speed * std::fmod(t, 1000.0) + 1e5, 80.0);
        constexpr float nan = std::numeric_limits<float>::quiet_NaN();
        Target p{};
        p.range = static_cast<float>(range);
        p.azimuth_angle = static_cast<float>(azimuth);
        p.x = static_cast<float>(range * std::cos(azimuth));
        p.y = static_cast<float>(range * std::sin(azimuth));
        p.radial_speed = static_cast<float>(speed + 0.05 * noise_(random_));
        p.rcs = static_cast<float>(5.0 + noise_(random_));
        p.power = 60.0f;
        p.noise = 20.0f;
        p.snr = 40.0f;
        p.variance_range = p.variance_speed = p.variance_azimuth_angle = p.variance_elevation_angle = p.false_alarm_probability = nan;
        list.push_back(p);
      }
      auto m = make_cloud(list);
      m.header.stamp = now() + rclcpp::Duration::from_seconds(stamp_offset_);
      m.header.frame_id = "umrr";
      pubs_[r]->publish(m);
    }
  }
  double stamp_offset_;
  int count_;
  std::mt19937 random_{1};
  std::normal_distribution<double> noise_;
  std::vector<rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr> pubs_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rk1_radar

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_radar::RadarSimNode)
