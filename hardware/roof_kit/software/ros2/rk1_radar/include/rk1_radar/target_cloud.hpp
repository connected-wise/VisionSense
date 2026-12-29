// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>

namespace rk1_radar
{

// Fields of the target cloud of umrr_ros2_driver (struct RadarPoint in smartmicro_radar_node.cpp). A test in this package has the list.
struct Target
{
  float x, y, z;
  float radial_speed, power, rcs, noise, snr;
  float azimuth_angle, elevation_angle, range;
  float variance_range, variance_speed, variance_azimuth_angle, variance_elevation_angle, false_alarm_probability;
  uint32_t flags;
  uint16_t peak_idx;
};

sensor_msgs::msg::PointCloud2 make_cloud(const std::vector<Target> & targets);
// Empty if the cloud can be used, else what is wrong with it.
std::string check_cloud(const sensor_msgs::msg::PointCloud2 & cloud);

// The library of the maker sets the time of a target list. Nobody outside knows how, and a radar on CAN has no common clock.
// The stamp is taken only if it can be true: not in the future and not older than max_age. Else the arrival counts.
struct StampRule
{
  int64_t max_age = 200000000;
  int64_t future = 1000000;
  int64_t delay = 0;         // from the measurement to the arrival of the list, to be measured for each model
  bool always_arrival = false;
};
int64_t choose_stamp(int64_t driver_stamp, int64_t arrival, const StampRule & rule, bool & replaced);

}  // namespace rk1_radar
