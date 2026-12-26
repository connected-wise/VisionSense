// SPDX-License-Identifier: Apache-2.0
// Node of the navigation board RK-NAV: IMU, position, heading, velocity, time status, camera trigger, corrections, heartbeat.
#include <cmath>

#include <rclcpp_components/register_node_macro.hpp>
#include <rk1_msgs/msg/recording_status.hpp>
#include <rk1_msgs/msg/serial_data.hpp>
#include <rk1_msgs/srv/set_trigger.hpp>

#include "rk1_hw/board_node.hpp"
#include "rk1_hw/rmc.hpp"
#include "rk_names.hpp"

namespace rk1_hw
{

class NavNode : public BoardNode
{
public:
  explicit NavNode(const rclcpp::NodeOptions & options)
  : BoardNode("rk_nav", "nav", RKP_BOARD_NAV, "/dev/rk_nav", options)
  {
    imu_frame_ = declare_parameter("imu_frame", std::string("imu_link"));
    gps_frame_ = declare_parameter("gps_frame", std::string("gps_link"));
    kit_frame_ = declare_parameter("kit_frame", std::string("rk1_kit_link"));
    mount_yaw_ = declare_parameter("heading_offset_deg", 0.0) * M_PI / 180.0;
    const double gyro = declare_parameter("gyro_stddev", 0.0), accel = declare_parameter("accel_stddev", 0.0);
    noise_ = {gyro * gyro, accel * accel};
    const std::string address = declare_parameter("rmc_address", std::string("127.0.0.1"));
    const int64_t port = declare_parameter<int64_t>("rmc_port", 10110);
    host_offset_limit_ = declare_parameter("host_offset_limit", 0.001);
    set_host_offset_limit(host_offset_limit_);

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("nav/imu/data_raw", 50);
    fix_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>("nav/fix", 10);
    velocity_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("nav/velocity", 10);
    heading_pub_ = create_publisher<sensor_msgs::msg::Imu>("nav/heading", 10);
    status_pub_ = create_publisher<rk1_msgs::msg::GnssStatus>("nav/status", 10);
    health_pub_ = create_publisher<rk1_msgs::msg::NavHealth>("nav/health", 10);
    raw_pub_ = create_publisher<rk1_msgs::msg::SerialData>("nav/gnss_raw", 100);
    time_pub_ = create_publisher<rk1_msgs::msg::TimeStatus>("time/status", 10);
    trigger_pub_ = create_publisher<rk1_msgs::msg::CameraTrigger>("camera/trigger", 60);

    corrections_sub_ = create_subscription<rk1_msgs::msg::SerialData>(
      "nav/corrections", 50, [this](rk1_msgs::msg::SerialData::ConstSharedPtr m) {on_corrections(*m);});
    recording_sub_ = create_subscription<rk1_msgs::msg::RecordingStatus>(
      "recording/status", rclcpp::QoS(1).transient_local(), [this](rk1_msgs::msg::RecordingStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        recording_ = m->active;
        recording_at_ = monotonic_ns();
      });
    trigger_srv_ = command_service<rk1_msgs::srv::SetTrigger>(
      "nav/set_trigger", [this](const rk1_msgs::srv::SetTrigger::Request & q, BoardLink::CommandHandler done) {
        const double width = q.width * 1e6, phase = q.phase * 1e9;
        if (!(width >= 100.0 && width <= 5000.0) || !(phase >= 0.0 && phase < 1e9)) {
          return done(RKP_RESULT_BAD_VALUE);
        }
        rkp_trig_set_t m{};
        m.enable = q.enable;
        m.rate = q.rate;
        m.width = static_cast<uint16_t>(std::lround(width));
        m.phase = static_cast<int32_t>(std::lround(phase));
        command(RKP_ID_TRIG_SET, m, rkp_trig_set_encode, std::move(done));
      });

    if (port >= 0) {
      const std::string why = server_.open(address, static_cast<uint16_t>(port));
      if (!why.empty()) {
        // Without this port ts2phc cannot set the clocks of the lidar and the module.
        RCLCPP_ERROR(get_logger(), "RMC server on %s:%d: %s", address.c_str(), static_cast<int>(port), why.c_str());
      }
    }
    diagnostics_.add("RK-NAV time", this, &NavNode::diagnose_time);
    diagnostics_.add("RK-NAV GNSS", this, &NavNode::diagnose_gnss);
    diagnostics_.add("RK-NAV IMU", this, &NavNode::diagnose_imu);
    host_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {send_host_state();});
    start_link();
  }

  ~NavNode() override {stop_link();}

private:
  void on_connected() override {send_host_state();}

  void on_disconnected() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    have_time_ = have_pvt_ = have_imu_ = false;
  }

  // Without it the board reports HOST_SILENT, does not confirm a new firmware, and makes a time step in the middle of a recording.
  void send_host_state()
  {
    rkp_host_state_t m{};
    m.fan_request = 255;                // the rest is for RK-PWR and stays unknown here
    m.module_temperature = 0x7fff;
    m.module_power = 0xffff;
    m.vehicle_speed = 0xffff;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool recording = recording_ && monotonic_ns() - recording_at_ < 3000000000;
      m.state = recording ? RKP_HOST_STATE_RECORDING : RKP_HOST_STATE_READY;
    }
    if (link_->connected()) {
      send(RKP_ID_HOST_STATE, m, rkp_host_state_encode);
    }
  }

  void on_corrections(const rk1_msgs::msg::SerialData & m)
  {
    // One RTCM message may be longer than one frame. The receiver sees a plain byte stream.
    for (size_t i = 0; i < m.data.size(); i += RKP_PAYLOAD_MAX) {
      const size_t n = std::min<size_t>(RKP_PAYLOAD_MAX, m.data.size() - i);
      if (!link_->send(RKP_ID_RTCM, m.data.data() + i, n)) {
        corrections_dropped_ += n;
      } else {
        corrections_sent_ += n;
      }
    }
  }

  void handle(const rkp_frame_t & f, HostNow now) override
  {
    switch (f.type) {
      case RKP_ID_IMU: {
          rkp_imu_t m;
          if (rkp_imu_decode(&m, f.payload, f.len) == RKP_OK) {
            on_imu(m, f, now);
          }
          break;
        }
      case RKP_ID_GNSS_PVT: {
          rkp_gnss_pvt_t m;
          if (rkp_gnss_pvt_decode(&m, f.payload, f.len) == RKP_OK) {
            on_pvt(m, f, now);
          }
          break;
        }
      case RKP_ID_GNSS_HEADING: {
          rkp_gnss_heading_t m;
          if (rkp_gnss_heading_decode(&m, f.payload, f.len) == RKP_OK) {
            on_heading(m, f, now);
          }
          break;
        }
      case RKP_ID_TIME_STATUS: {
          rkp_time_status_t m;
          if (rkp_time_status_decode(&m, f.payload, f.len) == RKP_OK) {
            on_time(m, f, now);
          }
          break;
        }
      case RKP_ID_CAM_TRIG: {
          rkp_cam_trig_t m;
          if (rkp_cam_trig_decode(&m, f.payload, f.len) == RKP_OK) {
            rk1_msgs::msg::CameraTrigger out;
            convert(m, out);
            // The receiver measures in TAI. Without GNSS time in the header only the plan can be moved to the host clock.
            const bool tai = is_tai(f);
            const TriggerTime t = tai ? trigger_time(m, f.time_ns) : TriggerTime{f.time_ns, false};
            const Stamp s = stamp(t.tai_ns, tai, now);
            out.measured = t.measured;
            out.time_base = s.source == StampSource::kGnss ? rk1_msgs::msg::CameraTrigger::TIME_GNSS :
              s.source == StampSource::kHostClock ? rk1_msgs::msg::CameraTrigger::TIME_HOST : rk1_msgs::msg::CameraTrigger::TIME_ARRIVAL;
            out.header.stamp = to_time(s.utc_ns);
            trigger_pub_->publish(out);
          }
          break;
        }
      case RKP_ID_NAV_HEALTH: {
          rkp_nav_health_t m;
          if (rkp_nav_health_decode(&m, f.payload, f.len) == RKP_OK) {
            rk1_msgs::msg::NavHealth out;
            out.header.stamp = to_time(stamp(f, now).utc_ns);
            convert(m, out);
            health_pub_->publish(out);
            std::lock_guard<std::mutex> lock(mutex_);
            health_ = out;
          }
          break;
        }
      case RKP_ID_GNSS_RAW: {
          rkp_gnss_raw_t m;
          if (rkp_gnss_raw_decode(&m, f.payload, f.len) == RKP_OK) {
            rk1_msgs::msg::SerialData out;
            out.header.stamp = to_time(stamp(f, now).utc_ns);
            out.data.assign(m.data, m.data + m.data_len);
            raw_pub_->publish(out);
          }
          break;
        }
      default:
        break;
    }
  }

  void on_imu(const rkp_imu_t & m, const rkp_frame_t & f, HostNow now)
  {
    sensor_msgs::msg::Imu out;
    out.header.stamp = to_time(stamp(f, now).utc_ns);
    out.header.frame_id = imu_frame_;
    convert(m, noise_, out);
    imu_pub_->publish(out);
    std::lock_guard<std::mutex> lock(mutex_);
    // At rates below the data ready rate the counter steps by more than one, always by the same number.
    if (have_imu_) {
      const uint32_t step = m.sample - last_sample_;
      if (imu_step_ == 0 || step < imu_step_) {
        imu_step_ = step;
      } else if (step > imu_step_ && step < 100000) {
        imu_lost_ += step / imu_step_ - 1;
      }
    }
    imu_range_ += (m.status & (RKP_IMU_STATUS_RANGE_ACCEL | RKP_IMU_STATUS_RANGE_GYRO)) != 0;
    last_sample_ = m.sample;
    imu_temperature_ = m.temperature * 0.01;
    have_imu_ = true;
    imu_count_++;
  }

  void on_pvt(const rkp_gnss_pvt_t & m, const rkp_frame_t & f, HostNow now)
  {
    std_msgs::msg::Header header;
    header.stamp = to_time(stamp(f, now).utc_ns);
    header.frame_id = gps_frame_;
    sensor_msgs::msg::NavSatFix fix;
    fix.header = header;
    convert(m, fix);
    fix_pub_->publish(fix);
    geometry_msgs::msg::TwistStamped v;
    v.header = header;
    if (convert(m, v)) {
      velocity_pub_->publish(v);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    status_.header = header;
    convert(m, status_);
    status_pub_->publish(status_);
    pvt_ = m;
    have_pvt_ = true;
  }

  void on_heading(const rkp_gnss_heading_t & m, const rkp_frame_t & f, HostNow now)
  {
    sensor_msgs::msg::Imu out;
    out.header.stamp = to_time(stamp(f, now).utc_ns);
    out.header.frame_id = kit_frame_;
    if (convert(m, mount_yaw_, out)) {
      heading_pub_->publish(out);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    convert(m, status_);
  }

  void on_time(const rkp_time_status_t & m, const rkp_frame_t & f, HostNow now)
  {
    rk1_msgs::msg::TimeStatus out;
    convert(m, out);
    if (out.leap_known) {
      set_tai_minus_utc(m.tai_minus_utc);
    } else {
      out.tai_minus_utc = static_cast<int16_t>(tai_minus_utc());
    }
    out.utc_valid = is_tai(f);
    out.header.stamp = to_time(stamp(f, now).utc_ns);
    out.stamps_are_gnss = out.utc_valid && stamps_are_gnss();
    out.host_offset = std::nan("");
    out.host_offset_error = std::nanf("");
    const auto offset = link_->clock_offset();
    if (const auto difference = host_minus_gnss(now); difference && out.utc_valid) {
      out.host_offset = *difference * 1e-9;
      out.host_offset_error = offset->error_ns * 1e-9f;
    }
    time_pub_->publish(out);
    if (out.utc_valid) {
      RmcData r{};
      r.utc_ns = static_cast<int64_t>(f.time_ns) - int64_t{tai_minus_utc()} * 1000000000;
      // Without the leap offset from the receiver the second itself may be wrong.
      r.valid = out.leap_known;
      std::lock_guard<std::mutex> lock(mutex_);
      if (have_pvt_ && pvt_.fix != RKP_FIX_NO_FIX) {
        r.has_position = true;
        r.latitude = pvt_.latitude;
        r.longitude = pvt_.longitude;
        if (pvt_.flags & RKP_PVT_FLAGS_VELOCITY_VALID) {
          r.speed = std::hypot(pvt_.velocity[0], pvt_.velocity[1]);
          r.course = std::atan2(pvt_.velocity[0], pvt_.velocity[1]);
        }
      }
      // After the time, because that one is needed soon after the edge.
      server_.send(
        rmc_sentence(r) +
        leap_sentence(tai_minus_utc(), out.leap_known, m.leap_pending, out.state == rk1_msgs::msg::TimeStatus::HOLDOVER));
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_time_ || time_.state != out.state) {
      RCLCPP_INFO(get_logger(), "time base: %s", out.state_name.c_str());
    }
    time_ = out;
    have_time_ = true;
  }

  void diagnose_time(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_time_) {
      s.summary(DiagnosticStatus::STALE, "unknown");
      return;
    }
    if (!time_.utc_valid) {
      s.summary(DiagnosticStatus::ERROR, "no GNSS time (" + time_.state_name + "), stamps follow the host clock");
    } else if (time_.state == rk1_msgs::msg::TimeStatus::HOLDOVER) {
      s.summaryf(DiagnosticStatus::WARN, "holdover for %.0f s", time_.holdover);
    } else {
      s.summary(DiagnosticStatus::OK, "locked to GNSS");
    }
    if (time_.utc_valid && !time_.leap_known) {
      s.mergeSummary(DiagnosticStatus::WARN, "leap second offset is assumed");
    }
    // The serial line cannot measure better than its own delay.
    if (time_.utc_valid && std::fabs(time_.host_offset) > host_offset_limit_ + time_.host_offset_error) {
      s.mergeSummaryf(
        DiagnosticStatus::ERROR, "host clock is off by %.6f s%s", time_.host_offset,
        time_.stamps_are_gnss ? "" : ", stamps follow the host clock");
    }
    s.add("time of the stamps", std::string(time_.stamps_are_gnss ? "GNSS" : "host clock"));
    s.addf("host clock minus GNSS", "%.6f s, error up to %.6f s", time_.host_offset, time_.host_offset_error);
    s.addf("PPS error", "%.0f ns", time_.pps_error * 1e9);
    s.addf("oscillator", "%.1f ppb", time_.oscillator_offset);
    s.addf("trigger error", "%.0f ns", time_.trigger_error * 1e9);
    s.add("TAI minus UTC", time_.tai_minus_utc);
    s.add("clients of the RMC server", server_.clients());
  }

  void diagnose_gnss(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    using rk1_msgs::msg::GnssStatus;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_pvt_) {
      s.summary(DiagnosticStatus::STALE, "unknown");
      return;
    }
    static const char * const fixes[] = {"no fix", "2D fix", "single", "DGNSS", "SBAS", "RTK float", "RTK fixed"};
    s.summary(
      status_.fix == GnssStatus::NO_FIX ? DiagnosticStatus::ERROR :
      status_.fix == GnssStatus::FIX_2D ? DiagnosticStatus::WARN : DiagnosticStatus::OK,
      status_.fix < 7 ? fixes[status_.fix] : "unknown fix");
    if (status_.heading_mode == GnssStatus::NO_HEADING) {
      s.mergeSummary(DiagnosticStatus::WARN, "no heading");
    }
    if (health_.interference || health_.spoofing) {
      s.mergeSummary(DiagnosticStatus::WARN, health_.spoofing ? "spoofing reported" : "interference reported");
    }
    s.add("satellites", int{status_.satellites});
    s.addf("signal", "%.0f and %.0f dBHz", health_.cn0_main, health_.cn0_heading);
    s.addf("age of corrections", "%.1f s", status_.correction_age);
    s.add("corrections sent in byte", corrections_sent_.load());
    s.add("corrections dropped in byte", corrections_dropped_.load());
    s.add("damaged blocks from the receiver", health_.gnss_crc_errors);
  }

  void diagnose_imu(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_imu_) {
      s.summary(DiagnosticStatus::STALE, "unknown");
    } else if (imu_count_ == last_imu_count_) {
      s.summary(DiagnosticStatus::ERROR, "no samples");
    } else if (imu_lost_ != last_imu_lost_) {
      s.summary(DiagnosticStatus::WARN, "samples lost in the last second");
    } else {
      s.summary(DiagnosticStatus::OK, "running");
    }
    last_imu_count_ = imu_count_;
    last_imu_lost_ = imu_lost_;
    s.add("samples", imu_count_);
    s.add("samples lost", imu_lost_);
    s.add("samples out of range", imu_range_);
    s.addf("temperature", "%.1f degC", imu_temperature_);
  }

  std::string imu_frame_, gps_frame_, kit_frame_;
  double mount_yaw_, host_offset_limit_;
  ImuNoise noise_{};
  std::atomic<uint64_t> corrections_sent_{0}, corrections_dropped_{0};

  std::mutex mutex_;   // everything below, except the publishers and services
  LineServer server_;
  bool have_time_ = false, have_pvt_ = false, have_imu_ = false, recording_ = false;
  int64_t recording_at_ = 0;            // monotonic time in ns
  rk1_msgs::msg::TimeStatus time_;
  rk1_msgs::msg::GnssStatus status_;
  rk1_msgs::msg::NavHealth health_;
  rkp_gnss_pvt_t pvt_{};
  uint32_t last_sample_ = 0, imu_step_ = 0;
  uint64_t imu_count_ = 0, imu_lost_ = 0, imu_range_ = 0, last_imu_count_ = 0, last_imu_lost_ = 0;
  double imu_temperature_ = 0.0;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_, heading_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_pub_;
  rclcpp::Publisher<rk1_msgs::msg::GnssStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<rk1_msgs::msg::NavHealth>::SharedPtr health_pub_;
  rclcpp::Publisher<rk1_msgs::msg::SerialData>::SharedPtr raw_pub_;
  rclcpp::Publisher<rk1_msgs::msg::TimeStatus>::SharedPtr time_pub_;
  rclcpp::Publisher<rk1_msgs::msg::CameraTrigger>::SharedPtr trigger_pub_;
  rclcpp::Subscription<rk1_msgs::msg::SerialData>::SharedPtr corrections_sub_;
  rclcpp::Subscription<rk1_msgs::msg::RecordingStatus>::SharedPtr recording_sub_;
  rclcpp::TimerBase::SharedPtr host_timer_;
  rclcpp::Service<rk1_msgs::srv::SetTrigger>::SharedPtr trigger_srv_;
};

}  // namespace rk1_hw

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_hw::NavNode)
