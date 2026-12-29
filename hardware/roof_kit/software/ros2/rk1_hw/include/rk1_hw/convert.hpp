// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rk1_msgs/msg/camera_trigger.hpp>
#include <rk1_msgs/msg/gnss_status.hpp>
#include <rk1_msgs/msg/nav_health.hpp>
#include <rk1_msgs/msg/power_channels.hpp>
#include <rk1_msgs/msg/power_limit.hpp>
#include <rk1_msgs/msg/power_rails.hpp>
#include <rk1_msgs/msg/power_state.hpp>
#include <rk1_msgs/msg/thermal_status.hpp>
#include <rk1_msgs/msg/time_status.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>

extern "C" {
#include "rk_proto.h"
}

// Protocol values to ROS messages in SI units. No state, no clock. The caller sets the header.
namespace rk1_hw
{

builtin_interfaces::msg::Time to_time(int64_t ns);
int64_t to_ns(const builtin_interfaces::msg::Time & t);

std::vector<std::string> power_fault_names(uint32_t bits);
std::vector<std::string> nav_fault_names(uint32_t bits);
std::string event_name(bool nav, uint16_t code);

void convert(const rkp_pwr_state_t & in, rk1_msgs::msg::PowerState & out);
void convert(const rkp_pwr_rails_t & in, rk1_msgs::msg::PowerRails & out);
void convert(const rkp_pwr_channels_t & in, rk1_msgs::msg::PowerChannels & out);
void convert(const rkp_pwr_limit_t & in, rk1_msgs::msg::PowerLimit & out);
void convert(const rkp_pwr_thermal_t & in, rk1_msgs::msg::ThermalStatus & out);

struct ImuNoise
{
  double gyro_variance;    // (rad/s)^2
  double accel_variance;   // (m/s2)^2
};
void convert(const rkp_imu_t & in, const ImuNoise & noise, sensor_msgs::msg::Imu & out);
void convert(const rkp_gnss_pvt_t & in, sensor_msgs::msg::NavSatFix & out);
// ENU velocity of the antenna. False if the receiver gave none.
bool convert(const rkp_gnss_pvt_t & in, geometry_msgs::msg::TwistStamped & out);
void convert(const rkp_gnss_pvt_t & in, rk1_msgs::msg::GnssStatus & out);
void convert(const rkp_gnss_heading_t & in, rk1_msgs::msg::GnssStatus & out);
// Orientation of the kit in ENU. mount_yaw is the direction of the antenna line in the kit frame, counterclockwise.
// False without a heading. Roll is unknown and gets a very large variance.
bool convert(const rkp_gnss_heading_t & in, double mount_yaw, sensor_msgs::msg::Imu & out);
void convert(const rkp_nav_health_t & in, rk1_msgs::msg::NavHealth & out);
void convert(const rkp_time_status_t & in, rk1_msgs::msg::TimeStatus & out);
// The stamp of the trigger is not set here, see trigger_time().
void convert(const rkp_cam_trig_t & in, rk1_msgs::msg::CameraTrigger & out);

struct TriggerTime
{
  uint64_t tai_ns;
  bool measured;
};
// The event input of the receiver measures the real edge. The header has only the plan.
TriggerTime trigger_time(const rkp_cam_trig_t & in, uint64_t header_time);

}  // namespace rk1_hw
