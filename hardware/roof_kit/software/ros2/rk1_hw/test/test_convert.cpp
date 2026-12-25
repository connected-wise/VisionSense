// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>

#include "rk1_hw/convert.hpp"

using namespace rk1_hw;   // NOLINT

static double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
}
static double pitch_of(const geometry_msgs::msg::Quaternion & q) {return std::asin(2 * (q.w * q.y - q.z * q.x));}

TEST(Convert, Time)
{
  EXPECT_EQ(to_time(1234567890123456789).sec, 1234567890);
  EXPECT_EQ(to_time(1234567890123456789).nanosec, 123456789u);
  EXPECT_EQ(to_time(-1).sec, -1);
  EXPECT_EQ(to_time(-1).nanosec, 999999999u);
  EXPECT_EQ(to_ns(to_time(987654321012345678)), 987654321012345678);
}

TEST(Convert, HeadingToEnuYaw)
{
  rkp_gnss_heading_t h{};
  h.mode = RKP_HEADING_MODE_FIXED;
  h.heading_sd = 0.01f;
  h.pitch_sd = 0.02f;
  sensor_msgs::msg::Imu m;
  h.heading = 0.0f;                      // north
  ASSERT_TRUE(convert(h, 0.0, m));
  EXPECT_NEAR(yaw_of(m.orientation), M_PI / 2, 1e-6);
  h.heading = static_cast<float>(M_PI / 2);   // east
  ASSERT_TRUE(convert(h, 0.0, m));
  EXPECT_NEAR(yaw_of(m.orientation), 0.0, 1e-6);
  h.heading = static_cast<float>(M_PI);       // south
  h.pitch = 0.1f;                        // nose up
  ASSERT_TRUE(convert(h, 0.0, m));
  EXPECT_NEAR(yaw_of(m.orientation), -M_PI / 2, 1e-6);
  EXPECT_NEAR(pitch_of(m.orientation), -0.1, 1e-6);
  EXPECT_NEAR(m.orientation_covariance[8], 1e-4, 1e-9);
  EXPECT_NEAR(m.orientation_covariance[4], 4e-4, 1e-9);
  EXPECT_GT(m.orientation_covariance[0], 1e5);
  EXPECT_EQ(m.angular_velocity_covariance[0], -1.0);
  EXPECT_EQ(m.linear_acceleration_covariance[0], -1.0);
  // Antennas mounted across the car: the line points to the left.
  h.heading = 0.0f;
  ASSERT_TRUE(convert(h, M_PI / 2, m));
  EXPECT_NEAR(yaw_of(m.orientation), 0.0, 1e-6);
  h.mode = RKP_HEADING_MODE_NO_HEADING;
  EXPECT_FALSE(convert(h, 0.0, m));
}

TEST(Convert, FixCovarianceOrder)
{
  rkp_gnss_pvt_t p{};
  p.fix = RKP_FIX_RTK_FIXED;
  p.flags = RKP_PVT_FLAGS_COVARIANCE_VALID | RKP_PVT_FLAGS_HEIGHT_VALID | RKP_PVT_FLAGS_VELOCITY_VALID;
  p.latitude = 48.1;
  p.longitude = 11.5;
  p.height = 565123;
  const float cov[6] = {1, 2, 3, 0.4f, 0.5f, 0.6f};   // ee, nn, uu, en, eu, nu
  std::memcpy(p.position_cov, cov, sizeof cov);
  p.velocity[0] = 3;
  p.velocity[1] = -4;
  p.velocity[2] = 0.5;
  sensor_msgs::msg::NavSatFix f;
  convert(p, f);
  EXPECT_EQ(f.status.status, sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX);
  EXPECT_DOUBLE_EQ(f.altitude, 565.123);
  const double want[9] = {1, 0.4f, 0.5f, 0.4f, 2, 0.6f, 0.5f, 0.6f, 3};
  for (int i = 0; i < 9; i++) {
    EXPECT_DOUBLE_EQ(f.position_covariance[i], want[i]) << i;
  }
  EXPECT_EQ(f.position_covariance_type, sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_KNOWN);
  geometry_msgs::msg::TwistStamped v;
  ASSERT_TRUE(convert(p, v));
  EXPECT_DOUBLE_EQ(v.twist.linear.y, -4.0);

  p.fix = RKP_FIX_NO_FIX;
  p.flags = 0;
  convert(p, f);
  EXPECT_EQ(f.status.status, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
  EXPECT_TRUE(std::isnan(f.latitude));
  EXPECT_TRUE(std::isnan(f.altitude));
  EXPECT_EQ(f.position_covariance_type, sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN);
  EXPECT_FALSE(convert(p, v));
}

TEST(Convert, ImuFollowsRep145)
{
  rkp_imu_t i{};
  i.gyro[2] = 0.25f;
  i.accel[2] = 9.8f;
  sensor_msgs::msg::Imu m;
  convert(i, {1e-6, 4e-6}, m);
  EXPECT_EQ(m.orientation_covariance[0], -1.0);
  EXPECT_FLOAT_EQ(m.angular_velocity.z, 0.25f);
  EXPECT_DOUBLE_EQ(m.angular_velocity_covariance[8], 1e-6);
  EXPECT_DOUBLE_EQ(m.linear_acceleration_covariance[4], 4e-6);
}

TEST(Convert, PowerUnitsAndUnknownValues)
{
  rkp_pwr_state_t s{};
  s.state = RKP_POWER_STATE_STOPPING;
  s.reason = RKP_POWER_REASON_IGNITION_OFF;
  s.timer = 0xffff;
  rk1_msgs::msg::PowerState so;
  convert(s, so);
  EXPECT_EQ(so.state_name, "STOPPING");
  EXPECT_EQ(so.reason_name, "IGNITION_OFF");
  EXPECT_TRUE(std::isnan(so.seconds_to_off));

  rkp_pwr_rails_t r{};
  r.battery = 1360;
  r.battery_current = 14200;
  r.bus = 23500;
  rk1_msgs::msg::PowerRails ro;
  convert(r, ro);
  EXPECT_FLOAT_EQ(ro.battery_voltage, 13.6f);
  EXPECT_FLOAT_EQ(ro.battery_current, 14.2f);
  EXPECT_FLOAT_EQ(ro.bus_voltage, 23.5f);

  rkp_pwr_channels_t c{};
  c.channel[0].current = 900;
  c.channel[0].status = RKP_CHANNEL_STATUS_ON;
  c.channel[8].status = RKP_CHANNEL_STATUS_TRIPPED;
  rk1_msgs::msg::PowerChannels co;
  convert(c, co);
  ASSERT_EQ(co.channels.size(), 14u);
  EXPECT_EQ(co.channels[0].name, "LIDAR_A");
  EXPECT_FLOAT_EQ(co.channels[0].current, 0.9f);
  EXPECT_EQ(co.channels[8].name, "CAMERA_A");
  EXPECT_EQ(co.channels[8].status, rk1_msgs::msg::PowerChannel::TRIPPED);

  rkp_pwr_thermal_t t{};
  t.phase_a = 6120;
  t.phase_b = 0x7fff;
  t.fan_duty[1] = 45;
  rk1_msgs::msg::ThermalStatus to;
  convert(t, to);
  EXPECT_FLOAT_EQ(to.phase_a, 61.2f);
  EXPECT_TRUE(std::isnan(to.phase_b));
  EXPECT_FLOAT_EQ(to.fan_duty[1], 0.45f);

  rkp_pwr_limit_t l{};
  l.request = RKP_LIMIT_REQUEST_REDUCE;
  l.module_power = 860;
  rk1_msgs::msg::PowerLimit lo;
  convert(l, lo);
  EXPECT_FLOAT_EQ(lo.module_power, 86.0f);
}

TEST(Convert, TriggerPrefersTheMeasuredEdge)
{
  rkp_cam_trig_t c{};
  c.event_time = 1000080;
  EXPECT_EQ(trigger_time(c, 1000000).tai_ns, 1000000u);
  EXPECT_FALSE(trigger_time(c, 1000000).measured);
  c.flags = RKP_TRIG_FLAGS_EVENT_TIME_VALID;
  EXPECT_EQ(trigger_time(c, 1000000).tai_ns, 1000080u);
  EXPECT_TRUE(trigger_time(c, 1000000).measured);
}

TEST(Convert, Names)
{
  EXPECT_EQ(power_fault_names(RKP_POWER_FAULTS_FAN_0 | RKP_POWER_FAULTS_HOT), (std::vector<std::string>{"FAN_0", "HOT"}));
  EXPECT_EQ(nav_fault_names(RKP_NAV_FAULTS_PPS_MISSING), (std::vector<std::string>{"PPS_MISSING"}));
  EXPECT_EQ(nav_fault_names(1u << 22), (std::vector<std::string>{"BIT_22"}));
  EXPECT_EQ(event_name(false, RKP_EVENT_CHANNEL_TRIP), "CHANNEL_TRIP");
  EXPECT_EQ(event_name(true, RKP_EVENT_FAULT_SET + 5), "FAULT_SET PPS_MISSING");
  EXPECT_EQ(event_name(false, RKP_EVENT_FAULT_CLEARED + 17), "FAULT_CLEARED FAN_0");
}
