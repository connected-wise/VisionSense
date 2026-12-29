// SPDX-License-Identifier: Apache-2.0
#include "rk1_radar/target_cloud.hpp"

#include <cstddef>
#include <cstring>

namespace rk1_radar
{

using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

PointCloud2 make_cloud(const std::vector<Target> & targets)
{
  PointCloud2 m;
  const auto add = [&m](const char * name, size_t offset, uint8_t type) {
      PointField f;
      f.name = name;
      f.offset = static_cast<uint32_t>(offset);
      f.datatype = type;
      f.count = 1;
      m.fields.push_back(f);
    };
  static const char * const names[] = {
    "x", "y", "z", "radial_speed", "power", "rcs", "noise", "snr", "azimuth_angle", "elevation_angle", "range", "variance_range",
    "variance_speed", "variance_azimuth_angle", "variance_elevation_angle", "false_alarm_probability"};
  size_t offset = 0;
  for (const char * n : names) {
    add(n, offset, PointField::FLOAT32);
    offset += 4;
  }
  add("flags", offsetof(Target, flags), PointField::UINT32);
  add("peak_idx", offsetof(Target, peak_idx), PointField::UINT16);
  m.height = 1;
  m.width = static_cast<uint32_t>(targets.size());
  m.point_step = sizeof(Target);
  m.row_step = m.point_step * m.width;
  m.is_dense = false;
  m.data.resize(m.row_step);
  if (!targets.empty()) {
    std::memcpy(m.data.data(), targets.data(), m.data.size());
  }
  return m;
}

std::string check_cloud(const PointCloud2 & cloud)
{
  for (const char * n : {"x", "y", "z", "radial_speed", "rcs"}) {
    bool ok = false;
    for (const auto & f : cloud.fields) {
      ok = ok || (f.name == n && f.datatype == PointField::FLOAT32 && f.offset + 4 <= cloud.point_step);
    }
    if (!ok) {
      return std::string("no field ") + n;
    }
  }
  if (cloud.data.size() != size_t{cloud.row_step} * cloud.height || size_t{cloud.row_step} < size_t{cloud.width} * cloud.point_step) {
    return "size does not fit";
  }
  return "";
}

int64_t choose_stamp(int64_t driver_stamp, int64_t arrival, const StampRule & rule, bool & replaced)
{
  replaced = rule.always_arrival || driver_stamp > arrival + rule.future || arrival - driver_stamp > rule.max_age;
  return (replaced ? arrival : driver_stamp) - rule.delay;
}

}  // namespace rk1_radar
