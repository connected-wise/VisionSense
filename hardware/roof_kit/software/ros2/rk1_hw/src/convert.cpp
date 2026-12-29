// SPDX-License-Identifier: Apache-2.0
#include "rk1_hw/convert.hpp"

#include <cmath>
#include <limits>

#include "rk_names.hpp"

namespace rk1_hw
{

namespace
{
constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr double kUnknownVariance = 1e6;

float centi(int16_t v) {return v == 0x7fff ? kNaN : static_cast<float>(v) * 0.01f;}
float scaled(uint16_t v, float k) {return static_cast<float>(v) * k;}

std::vector<std::string> fault_names(uint32_t bits, const char * (*name)(uint32_t))
{
  std::vector<std::string> out;
  for (unsigned n = 0; n < 32; n++) {
    if (bits & (1u << n)) {
      const std::string text = name(1u << n);
      out.push_back(text.empty() ? "BIT_" + std::to_string(n) : text);
    }
  }
  return out;
}

bool finite(const float * v, int n)
{
  for (int i = 0; i < n; i++) {
    if (!std::isfinite(v[i])) {
      return false;
    }
  }
  return true;
}
}  // namespace

builtin_interfaces::msg::Time to_time(int64_t ns)
{
  builtin_interfaces::msg::Time t;
  int64_t s = ns / 1000000000, rest = ns % 1000000000;
  if (rest < 0) {
    rest += 1000000000;
    s--;
  }
  t.sec = static_cast<int32_t>(s);
  t.nanosec = static_cast<uint32_t>(rest);
  return t;
}

int64_t to_ns(const builtin_interfaces::msg::Time & t)
{
  return int64_t{t.sec} * 1000000000 + t.nanosec;
}

std::vector<std::string> power_fault_names(uint32_t bits) {return fault_names(bits, names::power_fault);}
std::vector<std::string> nav_fault_names(uint32_t bits) {return fault_names(bits, names::nav_fault);}

std::string event_name(bool nav, uint16_t code)
{
  const uint16_t base = code & 0xff00u, bit = code & 0xffu;
  if ((base == RKP_EVENT_FAULT_SET || base == RKP_EVENT_FAULT_CLEARED) && bit < 32) {
    const char * n = nav ? names::nav_fault(1u << bit) : names::power_fault(1u << bit);
    return std::string(base == RKP_EVENT_FAULT_SET ? "FAULT_SET " : "FAULT_CLEARED ") + (*n ? n : std::to_string(bit).c_str());
  }
  const std::string n = names::event(code);
  return n.empty() ? "EVENT_" + std::to_string(code) : n;
}

void convert(const rkp_pwr_state_t & in, rk1_msgs::msg::PowerState & out)
{
  out.state = in.state;
  out.state_name = names::power_state(in.state);
  out.reason = in.reason;
  out.reason_name = names::power_reason(in.reason);
  out.inputs = in.inputs;
  out.faults = in.faults;
  out.faults_latched = in.faults_latched;
  out.seconds_to_off = in.timer == 0xffffu ? kNaN : static_cast<float>(in.timer);
  out.step = in.step;
  out.carrier_restarts = in.carrier_restarts;
}

void convert(const rkp_pwr_rails_t & in, rk1_msgs::msg::PowerRails & out)
{
  out.battery_voltage = scaled(in.battery, 0.01f);
  out.battery_current = scaled(in.battery_current, 0.001f);
  out.input_voltage = scaled(in.input, 0.01f);
  out.bus_voltage = scaled(in.bus, 0.001f);
  out.phase_a_current = scaled(in.phase_a, 0.001f);
  out.phase_b_current = scaled(in.phase_b, 0.001f);
  out.camera_bus_voltage = scaled(in.camera_bus, 0.001f);
  out.ignition_voltage = scaled(in.ignition, 0.01f);
  out.stop_loop_voltage = scaled(in.stop_loop, 0.001f);
  out.supply_voltage = scaled(in.vdda, 0.001f);
  out.energy = in.energy;
}

void convert(const rkp_pwr_channels_t & in, rk1_msgs::msg::PowerChannels & out)
{
  out.channels.clear();
  uint32_t n = 0;
  for (const auto & c : in.channel) {
    rk1_msgs::msg::PowerChannel m;
    m.name = names::channel(n++);
    m.current = scaled(c.current, 0.001f);
    m.status = c.status;
    m.status_name = names::channel_status(c.status);
    out.channels.push_back(m);
  }
  rk1_msgs::msg::PowerChannel m;
  m.name = "STANDBY_5V";
  m.current = kNaN;
  m.status = in.standby_5v;
  m.status_name = names::channel_status(in.standby_5v);
  out.channels.push_back(m);
}

void convert(const rkp_pwr_limit_t & in, rk1_msgs::msg::PowerLimit & out)
{
  out.request = in.request;
  out.reason = in.reason;
  out.reason_name = names::power_reason(in.reason);
  out.module_power = in.module_power == 0xffffu ? kNaN : scaled(in.module_power, 0.1f);
}

void convert(const rkp_pwr_thermal_t & in, rk1_msgs::msg::ThermalStatus & out)
{
  out.phase_a = centi(in.phase_a);
  out.phase_b = centi(in.phase_b);
  out.front_end = centi(in.front_end);
  out.board = centi(in.chip);
  for (int i = 0; i < 2; i++) {
    out.fan_speed[i] = static_cast<float>(in.fan_speed[i]);
    out.fan_duty[i] = static_cast<float>(in.fan_duty[i]) * 0.01f;
  }
  out.flags = in.flags;
}

void convert(const rkp_imu_t & in, const ImuNoise & noise, sensor_msgs::msg::Imu & out)
{
  out.angular_velocity.x = in.gyro[0];
  out.angular_velocity.y = in.gyro[1];
  out.angular_velocity.z = in.gyro[2];
  out.linear_acceleration.x = in.accel[0];
  out.linear_acceleration.y = in.accel[1];
  out.linear_acceleration.z = in.accel[2];
  out.orientation_covariance.fill(0.0);
  out.angular_velocity_covariance.fill(0.0);
  out.linear_acceleration_covariance.fill(0.0);
  out.orientation_covariance[0] = -1.0;    // REP 145: no orientation in raw data
  for (int i = 0; i < 3; i++) {
    out.angular_velocity_covariance[i * 4] = noise.gyro_variance;
    out.linear_acceleration_covariance[i * 4] = noise.accel_variance;
  }
}

void convert(const rkp_gnss_pvt_t & in, sensor_msgs::msg::NavSatFix & out)
{
  using sensor_msgs::msg::NavSatFix;
  using sensor_msgs::msg::NavSatStatus;
  switch (in.fix) {
    case RKP_FIX_FIX_2D:
    case RKP_FIX_SINGLE: out.status.status = NavSatStatus::STATUS_FIX; break;
    case RKP_FIX_SBAS: out.status.status = NavSatStatus::STATUS_SBAS_FIX; break;
    case RKP_FIX_DGNSS:
    case RKP_FIX_RTK_FLOAT:
    case RKP_FIX_RTK_FIXED: out.status.status = NavSatStatus::STATUS_GBAS_FIX; break;
    default: out.status.status = NavSatStatus::STATUS_NO_FIX;
  }
  // The protocol does not say which systems were used. The receiver tracks all four.
  out.status.service = NavSatStatus::SERVICE_GPS | NavSatStatus::SERVICE_GLONASS | NavSatStatus::SERVICE_COMPASS |
    NavSatStatus::SERVICE_GALILEO;
  const bool fix = in.fix != RKP_FIX_NO_FIX;
  constexpr double nan = std::numeric_limits<double>::quiet_NaN();
  out.latitude = fix ? in.latitude : nan;
  out.longitude = fix ? in.longitude : nan;
  out.altitude = fix && (in.flags & RKP_PVT_FLAGS_HEIGHT_VALID) ? in.height * 1e-3 : nan;
  const float * c = in.position_cov;
  if (fix && (in.flags & RKP_PVT_FLAGS_COVARIANCE_VALID) && finite(c, 6)) {
    out.position_covariance = {c[0], c[3], c[4], c[3], c[1], c[5], c[4], c[5], c[2]};
    out.position_covariance_type = NavSatFix::COVARIANCE_TYPE_KNOWN;
  } else {
    out.position_covariance.fill(0.0);
    out.position_covariance_type = NavSatFix::COVARIANCE_TYPE_UNKNOWN;
  }
}

bool convert(const rkp_gnss_pvt_t & in, geometry_msgs::msg::TwistStamped & out)
{
  if (!(in.flags & RKP_PVT_FLAGS_VELOCITY_VALID) || !finite(in.velocity, 3)) {
    return false;
  }
  out.twist.linear.x = in.velocity[0];
  out.twist.linear.y = in.velocity[1];
  out.twist.linear.z = in.velocity[2];
  return true;
}

void convert(const rkp_gnss_pvt_t & in, rk1_msgs::msg::GnssStatus & out)
{
  out.fix = in.fix;
  out.satellites = in.satellites;
  out.corrections_used = (in.flags & RKP_PVT_FLAGS_CORRECTIONS_USED) != 0;
  out.correction_age = in.correction_age == 0xffffu ? kNaN : scaled(in.correction_age, 0.01f);
  out.latency = scaled(in.latency, 0.001f);
}

void convert(const rkp_gnss_heading_t & in, rk1_msgs::msg::GnssStatus & out)
{
  const bool valid = in.mode != RKP_HEADING_MODE_NO_HEADING;
  out.heading_mode = in.mode;
  out.heading_satellites = in.satellites;
  out.heading = valid ? in.heading : kNaN;
  out.heading_error = valid ? in.heading_sd : kNaN;
  out.pitch = valid ? in.pitch : kNaN;
  out.baseline = valid ? in.baseline : kNaN;
}

bool convert(const rkp_gnss_heading_t & in, double mount_yaw, sensor_msgs::msg::Imu & out)
{
  if (in.mode == RKP_HEADING_MODE_NO_HEADING || !std::isfinite(in.heading)) {
    return false;
  }
  // North is 0 and clockwise is positive on the receiver. ROS: east is 0, counterclockwise is positive, nose down is positive pitch.
  const double yaw = M_PI / 2 - in.heading - mount_yaw;
  const bool pitch_known = std::isfinite(in.pitch) && std::fabs(mount_yaw) < 0.01;
  const double pitch = pitch_known ? -in.pitch : 0.0;
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2), cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  out.orientation.w = cy * cp;
  out.orientation.x = -sy * sp;
  out.orientation.y = cy * sp;
  out.orientation.z = sy * cp;
  out.orientation_covariance.fill(0.0);
  out.orientation_covariance[0] = kUnknownVariance;
  out.orientation_covariance[4] = pitch_known && std::isfinite(in.pitch_sd) ? in.pitch_sd * in.pitch_sd : kUnknownVariance;
  out.orientation_covariance[8] = std::isfinite(in.heading_sd) ? in.heading_sd * in.heading_sd : kUnknownVariance;
  out.angular_velocity_covariance.fill(0.0);
  out.linear_acceleration_covariance.fill(0.0);
  out.angular_velocity_covariance[0] = -1.0;
  out.linear_acceleration_covariance[0] = -1.0;
  return true;
}

void convert(const rkp_nav_health_t & in, rk1_msgs::msg::NavHealth & out)
{
  out.input_voltage = scaled(in.input, 0.001f);
  out.board_temperature = centi(in.board_temperature);
  out.imu_temperature = centi(in.imu_temperature);
  out.chip_temperature = centi(in.chip_temperature);
  out.receiver_temperature = centi(in.receiver_temperature);
  out.cn0_main = in.cn0_main;
  out.cn0_heading = in.cn0_heading;
  out.interference = (in.rf_flags & 1u) != 0;
  out.spoofing = (in.rf_flags & 2u) != 0;
  out.gnss_configured = (in.status & RKP_NAV_STATUS_GNSS_CONFIGURED) != 0;
  out.imu_running = (in.status & RKP_NAV_STATUS_IMU_RUNNING) != 0;
  out.trigger_on = (in.status & RKP_NAV_STATUS_TRIGGER_ON) != 0;
  out.corrections_flowing = (in.status & RKP_NAV_STATUS_CORRECTIONS_FLOWING) != 0;
  out.gnss_crc_errors = in.gnss_crc_errors;
  out.pps_rejected = in.pps_rejected;
  out.gnss_resets = in.gnss_resets;
  out.receiver_cpu = in.receiver_cpu;
  out.receiver_error = in.receiver_error;
}

void convert(const rkp_time_status_t & in, rk1_msgs::msg::TimeStatus & out)
{
  out.state = in.state;
  out.state_name = names::time_state(in.state);
  out.leap_known = (in.flags & RKP_TIME_FLAGS_LEAP_KNOWN) != 0;
  out.tai_minus_utc = in.tai_minus_utc;
  out.leap_pending = in.leap_pending;
  out.pps_count = in.pps_count;
  out.pps_error = in.pps_error * 1e-9f;
  out.oscillator_offset = in.oscillator_offset;
  out.holdover = static_cast<float>(in.holdover_s);
  out.trigger_error = in.flags & RKP_TIME_FLAGS_EVENT_CHECK_VALID ? static_cast<float>(in.phase_error) * 1e-9f : kNaN;
}

void convert(const rkp_cam_trig_t & in, rk1_msgs::msg::CameraTrigger & out)
{
  out.frame = in.frame;
  out.measured = trigger_time(in, 0).measured;
  out.late = (in.flags & RKP_TRIG_FLAGS_LATE) != 0;
  out.holdover = (in.flags & RKP_TRIG_FLAGS_HOLDOVER) != 0;
  out.edge_skipped = (in.flags & RKP_TRIG_FLAGS_EDGE_SKIPPED) != 0;
  out.width = scaled(in.width, 1e-6f);
}

TriggerTime trigger_time(const rkp_cam_trig_t & in, uint64_t header_time)
{
  if ((in.flags & RKP_TRIG_FLAGS_EVENT_TIME_VALID) && in.event_time != 0) {
    return {in.event_time, true};
  }
  return {header_time, false};
}

}  // namespace rk1_hw
