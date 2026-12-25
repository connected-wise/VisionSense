// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <linux/can.h>
#include <linux/can/error.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cstring>
#include <filesystem>
#include <fstream>

#include "rk1_radar/can_link.hpp"
#include "rk1_radar/target_cloud.hpp"

using namespace rk1_radar;   // NOLINT
constexpr int64_t kMs = 1000000;

TEST(Cloud, HasTheFieldsOfTheDriver)
{
  Target t{};
  t.x = 1.5f;
  t.false_alarm_probability = 0.25f;
  t.flags = 7;
  t.peak_idx = 9;
  const auto m = make_cloud({t, t});
  // Order, type and offset of struct RadarPoint in umrr_ros2_driver, commit 12c8707.
  const std::vector<std::string> names{
    "x", "y", "z", "radial_speed", "power", "rcs", "noise", "snr", "azimuth_angle", "elevation_angle", "range", "variance_range",
    "variance_speed", "variance_azimuth_angle", "variance_elevation_angle", "false_alarm_probability", "flags", "peak_idx"};
  ASSERT_EQ(m.fields.size(), names.size());
  for (size_t i = 0; i < names.size(); i++) {
    EXPECT_EQ(m.fields[i].name, names[i]);
    EXPECT_EQ(m.fields[i].offset, 4 * i);
  }
  EXPECT_EQ(m.point_step, 72u);
  EXPECT_EQ(m.width, 2u);
  float f;
  std::memcpy(&f, &m.data[72 + 60], 4);
  EXPECT_EQ(f, 0.25f);
  EXPECT_EQ(m.data[72 + 64], 7);
  EXPECT_EQ(m.data[72 + 68], 9);
  EXPECT_EQ(check_cloud(m), "");
}

TEST(Cloud, RefusesWrongLists)
{
  auto m = make_cloud({Target{}});
  m.data.pop_back();
  EXPECT_NE(check_cloud(m), "");
  m = make_cloud({Target{}});
  m.fields.erase(m.fields.begin() + 3);
  EXPECT_EQ(check_cloud(m), "no field radial_speed");
  EXPECT_EQ(check_cloud(make_cloud({})), "");    // an empty road is no fault
}

TEST(Stamp, DriverTimeOnlyIfItCanBeTrue)
{
  const int64_t now = 1798000000000000000;
  StampRule r;
  bool replaced;
  EXPECT_EQ(choose_stamp(now - 60 * kMs, now, r, replaced), now - 60 * kMs);
  EXPECT_FALSE(replaced);
  for (const int64_t bad : {int64_t{0}, now - 300 * kMs, now + 5 * kMs, int64_t{123456789}}) {
    EXPECT_EQ(choose_stamp(bad, now, r, replaced), now);
    EXPECT_TRUE(replaced);
  }
  r.delay = 40 * kMs;
  EXPECT_EQ(choose_stamp(0, now, r, replaced), now - 40 * kMs);
  r.always_arrival = true;
  EXPECT_EQ(choose_stamp(now - 60 * kMs, now, r, replaced), now - 40 * kMs);
}

TEST(Can, ReadsTheInterface)
{
  const std::string root = ::testing::TempDir() + "rk1_net_" + std::to_string(getpid()), dir = root + "/radar0";
  mkdir(root.c_str(), 0755);
  mkdir(dir.c_str(), 0755);
  mkdir((dir + "/statistics").c_str(), 0755);
  const auto put = [&](const std::string & f, const std::string & v) {std::ofstream(dir + "/" + f) << v << "\n";};
  EXPECT_FALSE(read_can_interface("radar0", root).exists);
  put("flags", "0x40080");
  put("mtu", "16");
  put("statistics/rx_packets", "1234");
  put("statistics/rx_dropped", "5");
  auto c = read_can_interface("radar0", root);
  EXPECT_TRUE(c.exists);
  EXPECT_FALSE(c.up);
  EXPECT_FALSE(c.fd);
  EXPECT_EQ(c.rx_packets, 1234u);
  EXPECT_EQ(c.rx_dropped, 5u);
  put("flags", "0x40081");
  put("mtu", "72");
  c = read_can_interface("radar0", root);
  EXPECT_TRUE(c.up);
  EXPECT_TRUE(c.fd);
  std::filesystem::remove_all(root);
}

TEST(Can, ErrorFrames)
{
  CanErrors e;
  can_frame f{};
  f.can_id = 0x123;                       // a normal frame does not count
  count_error_frame(f, e);
  EXPECT_EQ(e.total(), 0u);
  f.can_id = CAN_ERR_FLAG | CAN_ERR_CRTL;
  f.data[1] = CAN_ERR_CRTL_RX_WARNING;
  count_error_frame(f, e);
  EXPECT_EQ(e.total(), 0u);
  f.data[1] = CAN_ERR_CRTL_RX_PASSIVE;
  count_error_frame(f, e);
  f.data[1] = CAN_ERR_CRTL_RX_OVERFLOW;
  count_error_frame(f, e);
  EXPECT_EQ(e.error_passive, 1u);
  EXPECT_EQ(e.overflow, 1u);
  f.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  count_error_frame(f, e);
  EXPECT_TRUE(e.off_now);
  f.can_id = CAN_ERR_FLAG | CAN_ERR_RESTARTED;
  count_error_frame(f, e);
  EXPECT_FALSE(e.off_now);
  EXPECT_EQ(e.bus_off, 1u);
  EXPECT_EQ(e.restarts, 1u);
}

TEST(Can, SocketOnAMissingInterface)
{
  CanErrorSocket s;
  EXPECT_NE(s.open("rk1_none"), "");
  EXPECT_FALSE(s.is_open());
  CanErrors e;
  s.read(e);
  EXPECT_EQ(e.total(), 0u);
}
