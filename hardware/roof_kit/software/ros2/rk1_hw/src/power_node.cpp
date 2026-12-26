// SPDX-License-Identifier: Apache-2.0
// Node of the power board RK-PWR: telemetry, outputs, heartbeat, orderly stop, power limit.
#include <dirent.h>
#include <unistd.h>

#include <cmath>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <sstream>
#include <thread>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rk1_msgs/msg/kit_health.hpp>
#include <rk1_msgs/msg/recording_status.hpp>
#include <rk1_msgs/msg/shutdown_request.hpp>
#include <rk1_msgs/srv/clear_faults.hpp>
#include <rk1_msgs/srv/set_output.hpp>
#include <rk1_msgs/srv/shutdown.hpp>

#include "rk1_hw/board_node.hpp"
#include "rk1_hw/shutdown.hpp"
#include "rk_names.hpp"

namespace rk1_hw
{

namespace
{

double seconds() {return monotonic_ns() * 1e-9;}

bool read_number(const std::string & path, double & out)
{
  std::ifstream f(path);
  return static_cast<bool>(f >> out);
}

// Path of the temperature file of the thermal zone with this type, empty if there is none.
// The folders of sysfs have numbers that can change. Their kind stands in a file.
std::string find_sysfs(const std::string & root, const std::string & key, const std::string & want, const std::string & file)
{
  std::string found;
  if (DIR * d = opendir(root.c_str())) {
    while (const dirent * e = readdir(d)) {
      const std::string dir = root + "/" + e->d_name;
      std::string t;
      if (std::ifstream(dir + "/" + key) >> t && t == want) {
        found = dir + "/" + file;
      }
    }
    closedir(d);
  }
  return found;
}

// Slow work, one after the other, away from the executor and the link.
class Worker
{
public:
  Worker()
  : thread_([this] {run();}) {}
  ~Worker()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    cv_.notify_one();
    thread_.join();
  }
  void add(std::function<void()> job)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      jobs_.push_back(std::move(job));
    }
    cv_.notify_one();
  }

private:
  void run()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    while (true) {
      cv_.wait(lock, [this] {return stop_ || !jobs_.empty();});
      if (jobs_.empty()) {
        return;
      }
      const auto job = std::move(jobs_.front());
      jobs_.pop_front();
      lock.unlock();
      job();
      lock.lock();
    }
  }
  std::mutex mutex_;
  std::condition_variable cv_;
  std::deque<std::function<void()>> jobs_;
  bool stop_ = false;
  std::thread thread_;
};

}  // namespace

class PowerNode : public BoardNode
{
public:
  explicit PowerNode(const rclcpp::NodeOptions & options)
  : BoardNode("rk_pwr", "power", RKP_BOARD_PWR, "/dev/rk_pwr", options), stop_(read_shutdown_options())
  {
    const std::string module = declare_parameter("module", std::string("unknown"));
    module_type_ = module == "T4000" ? RKP_MODULE_TYPE_T4000 : module == "T5000" ? RKP_MODULE_TYPE_T5000 : RKP_MODULE_TYPE_UNKNOWN;
    if (module_type_ == RKP_MODULE_TYPE_UNKNOWN) {
      RCLCPP_WARN(get_logger(), "parameter module is \"%s\", not T4000 or T5000. RK-PWR has to use the lower limit", module.c_str());
    }
    thermal_root_ = declare_parameter("thermal_root", std::string("/sys/class/thermal"));
    thermal_type_ = declare_parameter("thermal_zone_type", std::string("tj-thermal"));
    fan_root_ = declare_parameter("inside_fan_root", std::string(""));
    power_inputs_ = declare_parameter("module_power_inputs", std::vector<std::string>{});
    fan_request_ = declare_parameter("fan_request", -1.0);
    host_flag_time_error_ = declare_parameter("time_locked_limit", 0.001);
    shutdown_timeout_ = static_cast<uint16_t>(declare_parameter<int64_t>("shutdown_timeout", 60));
    poweroff_command_ = declare_parameter("poweroff_command", std::vector<std::string>{});
    limit_command_ = declare_parameter("limit_command", std::vector<std::string>{});
    const auto watts = declare_parameter("limit_mode_watts", std::vector<double>{});
    const auto ids = declare_parameter("limit_mode_ids", std::vector<int64_t>{});
    if (watts.size() != ids.size()) {
      throw std::invalid_argument("limit_mode_watts and limit_mode_ids need the same length");
    }
    for (size_t i = 0; i < watts.size(); i++) {
      modes_.push_back({watts[i], ids[i]});
    }
    normal_limit_ = declare_parameter("normal_watt", std::nan(""));

    state_pub_ = create_publisher<rk1_msgs::msg::PowerState>("power/state", rclcpp::QoS(10).transient_local());
    rails_pub_ = create_publisher<rk1_msgs::msg::PowerRails>("power/rails", 10);
    channels_pub_ = create_publisher<rk1_msgs::msg::PowerChannels>("power/channels", rclcpp::QoS(1).transient_local());
    limit_pub_ = create_publisher<rk1_msgs::msg::PowerLimit>("power/limit", rclcpp::QoS(1).transient_local());
    thermal_pub_ = create_publisher<rk1_msgs::msg::ThermalStatus>("thermal", 10);
    request_pub_ = create_publisher<rk1_msgs::msg::ShutdownRequest>("power/shutdown_request", rclcpp::QoS(1).transient_local());

    recording_sub_ = create_subscription<rk1_msgs::msg::RecordingStatus>(
      "recording/status", rclcpp::QoS(1).transient_local(), [this](rk1_msgs::msg::RecordingStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        recording_ = m->active;
        recording_at_ = seconds();
      });
    time_sub_ = create_subscription<rk1_msgs::msg::TimeStatus>(
      "time/status", 10, [this](rk1_msgs::msg::TimeStatus::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        time_ok_at_ = m->utc_valid && std::fabs(m->host_offset) < host_flag_time_error_ ? seconds() : -1e9;
      });
    health_sub_ = create_subscription<rk1_msgs::msg::KitHealth>(
      "health", 10, [this](rk1_msgs::msg::KitHealth::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        health_ = m->level;
        health_at_ = seconds();
      });
    speed_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "nav/velocity", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        speed_ = std::hypot(m->twist.linear.x, m->twist.linear.y);
        speed_at_ = seconds();
      });

    output_srv_ = command_service<rk1_msgs::srv::SetOutput>(
      "power/set_output", [this](const rk1_msgs::srv::SetOutput::Request & q, BoardLink::CommandHandler done) {
        rkp_channel_set_t m{};
        m.channel = 255;
        // The carrier and the fans are not for the host. The board refuses them as well.
        for (uint8_t n = RKP_CHANNEL_LIDAR_A; n <= RKP_CHANNEL_CAMERA_B; n++) {
          if (q.channel == names::channel(n)) {
            m.channel = n;
          }
        }
        if (m.channel == 255 || q.action > rk1_msgs::srv::SetOutput::Request::CLEAR_TRIP) {
          return done(RKP_RESULT_BAD_VALUE);
        }
        m.action = q.action;
        command(RKP_ID_CHANNEL_SET, m, rkp_channel_set_encode, std::move(done));
      });
    clear_srv_ = command_service<rk1_msgs::srv::ClearFaults>(
      "power/clear_faults", [this](const rk1_msgs::srv::ClearFaults::Request & q, BoardLink::CommandHandler done) {
        rkp_fault_clear_t m{};
        m.mask = q.mask == 0 ? 0xffffffffu : q.mask;
        command(RKP_ID_FAULT_CLEAR, m, rkp_fault_clear_encode, std::move(done));
      });
    shutdown_srv_ = create_service<rk1_msgs::srv::Shutdown>(
      "power/shutdown", [this](
        const rk1_msgs::srv::Shutdown::Request::SharedPtr q, rk1_msgs::srv::Shutdown::Response::SharedPtr r) {
        if (q->action == rk1_msgs::srv::Shutdown::Request::CANCEL) {
          r->success = cancel_stop("cancelled by a service call");
          r->message = r->success ? "stop cancelled" : "no stop that can be cancelled";
        } else if (q->action == rk1_msgs::srv::Shutdown::Request::POWER_OFF ||
        q->action == rk1_msgs::srv::Shutdown::Request::POWER_CYCLE)
        {
          r->success = begin_stop(q->action, q->reason.empty() ? "service call" : q->reason);
          r->message = r->success ? "stop has begun" : "a stop is running already";
        } else {
          r->message = "unknown action";
        }
      });
    permit_srv_ = create_service<std_srvs::srv::SetBool>(
      "power/permit_motion", [this](
        const std_srvs::srv::SetBool::Request::SharedPtr q, std_srvs::srv::SetBool::Response::SharedPtr r) {
        permit_motion_ = q->data;
        r->success = true;
        r->message = q->data ? "request set. The contact closes only if RK-PWR agrees" : "request taken back";
        send_host_state();
      });

    diagnostics_.add("RK-PWR power", this, &PowerNode::diagnose_power);
    diagnostics_.add("RK-PWR outputs", this, &PowerNode::diagnose_outputs);
    diagnostics_.add("RK-PWR temperature", this, &PowerNode::diagnose_thermal);
    if (!fan_root_.empty()) {
      diagnostics_.add("inside fan", this, &PowerNode::diagnose_inside_fan);
    }
    host_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {send_host_state();});
    stop_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] {step_stop();});
    start_link();
  }

  ~PowerNode() override {stop_link();}

private:
  ShutdownSequence::Options read_shutdown_options()
  {
    ShutdownSequence::Options o;
    o.grace = declare_parameter("shutdown_grace", o.grace);
    return o;
  }

  // The cameras get their supply from RK-PWR only after the first READY. So READY must not wait for the cameras.
  void on_connected() override {send_host_state();}

  void on_disconnected() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    have_state_ = have_channels_ = have_thermal_ = false;
  }

  void send_host_state()
  {
    rkp_host_state_t m{};
    const double now = seconds();
    m.module_temperature = 0x7fff;
    std::unique_lock<std::mutex> io(io_mutex_);
    const double t = module_temperature();
    if (std::isfinite(t)) {
      m.module_temperature = static_cast<int16_t>(std::lround(std::min(std::max(t, -300.0), 300.0) * 100.0));
    }
    const double p = module_power();
    io.unlock();
    m.module_power = std::isfinite(p) && p >= 0.0 && p < 6553.0 ? static_cast<uint16_t>(std::lround(p * 10.0)) : 0xffffu;
    m.module_type = static_cast<uint8_t>(module_type_);
    m.fan_request = fan_request_ >= 0.0 ? static_cast<uint8_t>(std::lround(std::min(fan_request_, 1.0) * 100.0)) : 255;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      module_temperature_ = static_cast<float>(t);
      m.vehicle_speed = now - speed_at_ < 1.0 ? static_cast<uint16_t>(std::min(std::lround(speed_ * 100.0), 65534L)) : 0xffffu;
      const bool recording = recording_ && now - recording_at_ < 3.0;
      m.state = stop_.active() ? RKP_HOST_STATE_STOPPING : recording ? RKP_HOST_STATE_RECORDING : RKP_HOST_STATE_READY;
      const bool healthy = now - health_at_ < 3.0 && health_ != rk1_msgs::msg::KitHealth::ERROR;
      m.flags |= now - time_ok_at_ < 3.0 ? RKP_HOST_FLAGS_TIME_LOCKED : 0;
      m.flags |= now - health_at_ < 3.0 && !healthy ? RKP_HOST_FLAGS_HOST_FAULT : 0;
      m.flags |= permit_motion_ && healthy && !stop_.active() ? RKP_HOST_FLAGS_PERMIT_MOTION : 0;
    }
    if (link_->connected()) {
      send(RKP_ID_HOST_STATE, m, rkp_host_state_encode);
    }
  }

  double module_temperature()
  {
    double milli;
    if (thermal_path_.empty()) {
      thermal_path_ = find_sysfs(thermal_root_, "type", thermal_type_, "temp");
    }
    if (thermal_path_.empty() || !read_number(thermal_path_, milli)) {
      thermal_path_.clear();
      return std::nan("");
    }
    return milli * 1e-3;
  }

  // Every entry is one hwmon power file in microwatt, or a voltage file in mV and a current file in mA.
  double module_power()
  {
    if (power_inputs_.empty()) {
      return std::nan("");
    }
    double sum = 0.0;
    for (const auto & entry : power_inputs_) {
      std::istringstream s(entry);
      std::string a, b;
      double x, y;
      s >> a >> b;
      if (!read_number(a, x) || (!b.empty() && !read_number(b, y))) {
        return std::nan("");
      }
      sum += b.empty() ? x * 1e-6 : x * y * 1e-6;
    }
    return sum;
  }

  void handle(const rkp_frame_t & f, HostNow now) override
  {
    const auto t = to_time(stamp(f, now).utc_ns);
    switch (f.type) {
      case RKP_ID_PWR_STATE: {
          rkp_pwr_state_t m;
          if (rkp_pwr_state_decode(&m, f.payload, f.len) == RKP_OK) {
            on_power_state(m, t);
          }
          break;
        }
      case RKP_ID_PWR_RAILS: {
          rkp_pwr_rails_t m;
          if (rkp_pwr_rails_decode(&m, f.payload, f.len) == RKP_OK) {
            rk1_msgs::msg::PowerRails out;
            out.header.stamp = t;
            convert(m, out);
            rails_pub_->publish(out);
            std::lock_guard<std::mutex> lock(mutex_);
            rails_ = out;
          }
          break;
        }
      case RKP_ID_PWR_CHANNELS: {
          rkp_pwr_channels_t m;
          if (rkp_pwr_channels_decode(&m, f.payload, f.len) == RKP_OK) {
            rk1_msgs::msg::PowerChannels out;
            out.header.stamp = t;
            convert(m, out);
            channels_pub_->publish(out);
            std::lock_guard<std::mutex> lock(mutex_);
            channels_ = out;
            have_channels_ = true;
          }
          break;
        }
      case RKP_ID_PWR_THERMAL: {
          rkp_pwr_thermal_t m;
          if (rkp_pwr_thermal_decode(&m, f.payload, f.len) == RKP_OK) {
            rk1_msgs::msg::ThermalStatus out;
            out.header.stamp = t;
            convert(m, out);
            std::lock_guard<std::mutex> lock(mutex_);
            out.module = module_temperature_;
            thermal_pub_->publish(out);
            thermal_ = out;
            have_thermal_ = true;
          }
          break;
        }
      case RKP_ID_PWR_LIMIT: {
          rkp_pwr_limit_t m;
          if (rkp_pwr_limit_decode(&m, f.payload, f.len) == RKP_OK) {
            on_limit(m, t);
          }
          break;
        }
      default:
        break;
    }
  }

  void on_power_state(const rkp_pwr_state_t & m, const builtin_interfaces::msg::Time & t)
  {
    rk1_msgs::msg::PowerState out;
    out.header.stamp = t;
    convert(m, out);
    state_pub_->publish(out);
    set_faults(m.faults, m.faults_latched, t);
    bool changed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      changed = !have_state_ || state_.state != out.state;
      state_ = out;
      have_state_ = true;
    }
    if (changed) {
      RCLCPP_INFO(get_logger(), "power state %s, reason %s", out.state_name.c_str(), out.reason_name.c_str());
    }
    if (m.state == RKP_POWER_STATE_STOPPING && m.timer != 0xffffu) {
      board_asks(kAskedByState, "RK-PWR: " + out.reason_name);
    } else if (m.state == RKP_POWER_STATE_RUNNING || m.state == RKP_POWER_STATE_SERVICE_HOLD) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        // Only a bench or a simulation gets here, because the kit has lost its power by now.
        if (changed && stop_.step() == ShutdownSequence::Step::kDone && poweroff_command_.empty()) {
          stop_.reset();
        }
      }
      board_takes_back(kAskedByState, "RK-PWR runs again");   // the ignition is back before the stop went too far
    }
  }

  void on_limit(const rkp_pwr_limit_t & m, const builtin_interfaces::msg::Time & t)
  {
    rk1_msgs::msg::PowerLimit out;
    out.header.stamp = t;
    convert(m, out);
    limit_pub_->publish(out);
    if (m.request == RKP_LIMIT_REQUEST_SHUT_DOWN) {
      board_asks(kAskedByLimit, "RK-PWR limit: " + out.reason_name);
      return;
    }
    board_takes_back(kAskedByLimit, "RK-PWR limit: the module may run");
    const double watt = m.request == RKP_LIMIT_REQUEST_REDUCE ? out.module_power : normal_limit_;
    PowerMode mode;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool same = limit_ && limit_->request == out.request &&
        (limit_->module_power == out.module_power || (std::isnan(limit_->module_power) && std::isnan(out.module_power)));
      const bool first_normal = !limit_ && m.request == RKP_LIMIT_REQUEST_NORMAL;
      limit_ = out;
      if (same || first_normal || limit_command_.empty()) {
        return;
      }
    }
    if (!choose_power_mode(modes_, watt, mode)) {
      mode = {watt, 0};
    }
    char text[32];
    snprintf(text, sizeof text, "%.0f", mode.watt);
    const auto words = fill_command(limit_command_, {{"watt", text}, {"mode", std::to_string(mode.id)}});
    RCLCPP_WARN(get_logger(), "module power: %.0f W asked, mode %s", watt, text);
    worker_.add([this, words] {
        const int r = run_command(words);
        if (r != 0) {
          RCLCPP_ERROR(get_logger(), "limit_command ended with %d", r);
        }
      });
  }

  // RK-PWR asks in two messages. With PWR_LIMIT it stays in RUNNING for another 30 s, so PWR_STATE says nothing about
  // that request. Only the message that asked can take its request back.
  void board_asks(uint8_t source, const std::string & reason)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      board_asks_ |= source;
    }
    begin_stop(RKP_SHUTDOWN_ACTION_POWER_OFF, reason, true);
  }

  void board_takes_back(uint8_t source, const std::string & why)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      board_asks_ &= static_cast<uint8_t>(~source);
      if (board_asks_ != 0 || !stop_by_board_ || !stop_.active()) {
        return;
      }
    }
    cancel_stop(why);
  }

  bool begin_stop(uint8_t action, const std::string & reason, bool by_board = false)
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!stop_.begin(action, reason, seconds())) {
        return false;
      }
      stop_by_board_ = by_board;
      sync_done_ = told_ = false;
      stop_id_++;
    }
    RCLCPP_WARN(get_logger(), "stopping: %s", reason.c_str());
    send_host_state();
    return true;
  }

  bool cancel_stop(const std::string & why)
  {
    std::vector<ShutdownSequence::Action> actions;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      actions = stop_.cancel();
    }
    for (const auto a : actions) {
      act(a);
    }
    if (!actions.empty()) {
      RCLCPP_WARN(get_logger(), "stop cancelled: %s", why.c_str());
      send_host_state();
    }
    return !actions.empty();
  }

  void step_stop()
  {
    ShutdownSequence::Action a;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const double now = seconds();
      ShutdownSequence::Inputs in;
      in.recording = recording_ && now - recording_at_ < 3.0;
      in.sync_done = sync_done_;
      in.told = told_;
      a = stop_.update(in, now);
    }
    act(a);
  }

  void act(ShutdownSequence::Action a)
  {
    using Action = ShutdownSequence::Action;
    if (a == Action::kNone) {
      return;
    }
    std::string reason;
    uint8_t action;
    double left;
    uint32_t id;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      reason = stop_.reason();
      action = stop_.action();
      left = stop_.seconds_left(seconds());
      id = stop_id_;
    }
    switch (a) {
      case Action::kPublishRequest:
      case Action::kPublishCancel: {
          rk1_msgs::msg::ShutdownRequest m;
          m.header.stamp = now();
          m.active = a == Action::kPublishRequest;
          m.reason = reason;
          m.seconds = static_cast<float>(left);
          request_pub_->publish(m);
          break;
        }
      case Action::kStartSync:
        worker_.add([this, id] {
            ::sync();
            std::lock_guard<std::mutex> lock(mutex_);
            sync_done_ = id == stop_id_;
          });
        break;
      case Action::kSendShutdown:
      case Action::kSendCancel: {
          rkp_shutdown_t m{};
          m.action = a == Action::kSendCancel ? static_cast<uint8_t>(RKP_SHUTDOWN_ACTION_CANCEL) : action;
          m.timeout = shutdown_timeout_;
          command(
            RKP_ID_SHUTDOWN, m, rkp_shutdown_encode, [this, id](int result) {
              if (result != RKP_RESULT_OK) {
                RCLCPP_ERROR(get_logger(), "SHUTDOWN: %s", BoardLink::result_text(result));
              }
              std::lock_guard<std::mutex> lock(mutex_);
              told_ = told_ || id == stop_id_;
            });
          break;
        }
      case Action::kRunCommand:
        if (poweroff_command_.empty()) {
          RCLCPP_WARN(get_logger(), "poweroff_command is empty, the operating system keeps running");
          break;
        }
        worker_.add([this] {
            const int r = run_command(poweroff_command_);
            if (r != 0) {
              RCLCPP_ERROR(get_logger(), "poweroff_command ended with %d", r);
            }
          });
        break;
      default:
        break;
    }
  }

  void diagnose_power(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_state_) {
      s.summary(DiagnosticStatus::STALE, "unknown");
      return;
    }
    const bool good = state_.state == rk1_msgs::msg::PowerState::RUNNING;
    const bool bad = state_.state == rk1_msgs::msg::PowerState::FAULT;
    s.summary(good ? DiagnosticStatus::OK : bad ? DiagnosticStatus::ERROR : DiagnosticStatus::WARN, state_.state_name);
    if (limit_ && limit_->request != rk1_msgs::msg::PowerLimit::NORMAL) {
      s.mergeSummaryf(DiagnosticStatus::WARN, "module limited to %.0f W", limit_->module_power);
    }
    s.add("reason", state_.reason_name);
    s.add("orderly stop", ShutdownSequence::name(stop_.step()));
    s.addf("battery", "%.2f V, %.2f A", rails_.battery_voltage, rails_.battery_current);
    s.addf("main bus", "%.2f V", rails_.bus_voltage);
    s.addf("camera bus", "%.2f V", rails_.camera_bus_voltage);
    s.addf("energy", "%.1f Wh", rails_.energy);
    s.add("stop loop", (state_.inputs & RKP_POWER_INPUTS_LOOP_CLOSED) != 0 ? "closed" :
      (state_.inputs & RKP_POWER_INPUTS_LOOP_SEEN) != 0 ? "open" : "open, never seen closed");
    s.add("motion contact closed", (state_.inputs & RKP_POWER_INPUTS_MOTION_PERMITTED) != 0);
  }

  void diagnose_outputs(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    using rk1_msgs::msg::PowerChannel;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_channels_) {
      s.summary(DiagnosticStatus::STALE, "unknown");
      return;
    }
    s.summary(DiagnosticStatus::OK, "no output has tripped");
    std::string bad;
    for (const auto & c : channels_.channels) {
      s.addf(c.name, "%s, %.2f A", c.status_name.c_str(), c.current);
      if (c.status == PowerChannel::TRIPPED || c.status == PowerChannel::RETRY || c.status == PowerChannel::LOCKED_OFF) {
        bad += (bad.empty() ? "" : ", ") + c.name + " " + c.status_name;
      }
    }
    if (!bad.empty()) {
      s.summary(DiagnosticStatus::ERROR, bad);
    }
  }

  // The fan on J15 of RK-CAR. The device tree runs it, RK-PWR knows nothing of it.
  // pwm_tach and rpm are the names in pwm-tegra-tachometer.c of the vendor kernel.
  void diagnose_inside_fan(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    double rpm = 0.0;
    if (fan_path_.empty()) {
      fan_path_ = find_sysfs(fan_root_, "name", "pwm_tach", "rpm");
    }
    if (fan_path_.empty() || !read_number(fan_path_, rpm)) {
      fan_path_.clear();
      s.summary(DiagnosticStatus::WARN, "no tachometer driver");
      return;
    }
    if (rpm < 300.0) {
      s.summary(DiagnosticStatus::WARN, "the fan stands still, service needed");
    } else {
      s.summary(DiagnosticStatus::OK, "running");
    }
    s.addf("speed", "%.0f rpm", rpm);
  }

  void diagnose_thermal(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    using rk1_msgs::msg::ThermalStatus;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_thermal_) {
      s.summary(DiagnosticStatus::STALE, "unknown");
      return;
    }
    const uint16_t f = thermal_.flags;
    const bool one = (f & ThermalStatus::FAN_0_STOPPED) != 0, two = (f & ThermalStatus::FAN_1_STOPPED) != 0;
    if (one || two) {
      s.summary(DiagnosticStatus::ERROR, one && two ? "both fans stand still" : one ? "fan 0 stands still" : "fan 1 stands still");
    } else if (f & (ThermalStatus::SENSOR_A_BAD | ThermalStatus::SENSOR_B_BAD | ThermalStatus::SENSOR_FRONT_END_BAD)) {
      s.summary(DiagnosticStatus::WARN, "a temperature sensor of RK-PWR is bad");
    } else if (std::isnan(module_temperature_)) {
      s.summary(DiagnosticStatus::WARN, "module temperature unknown, RK-PWR runs the fans without it");
    } else {
      s.summary(DiagnosticStatus::OK, "normal");
    }
    s.addf("module", "%.1f degC", module_temperature_);
    s.addf("converter phases", "%.1f and %.1f degC", thermal_.phase_a, thermal_.phase_b);
    s.addf("front end", "%.1f degC", thermal_.front_end);
    s.addf("fans", "%.0f and %.0f rpm", thermal_.fan_speed[0], thermal_.fan_speed[1]);
  }

  int module_type_;
  std::string thermal_root_, thermal_type_, thermal_path_, fan_root_, fan_path_;
  std::vector<std::string> power_inputs_, poweroff_command_, limit_command_;
  std::vector<PowerMode> modes_;
  double fan_request_, normal_limit_, host_flag_time_error_;
  uint16_t shutdown_timeout_;
  std::mutex io_mutex_;   // the files in /sys and thermal_path_

  std::mutex mutex_;   // everything below, except the publishers and services
  ShutdownSequence stop_;
  static constexpr uint8_t kAskedByState = 1, kAskedByLimit = 2;
  uint8_t board_asks_ = 0;
  bool stop_by_board_ = false, sync_done_ = false, told_ = false;
  uint32_t stop_id_ = 0;
  bool recording_ = false;
  double recording_at_ = -1e9, time_ok_at_ = -1e9, health_at_ = -1e9, speed_at_ = -1e9, speed_ = 0.0;
  uint8_t health_ = 0;
  std::atomic<bool> permit_motion_{false};
  float module_temperature_ = std::nanf("");
  bool have_state_ = false, have_channels_ = false, have_thermal_ = false;
  rk1_msgs::msg::PowerState state_;
  rk1_msgs::msg::PowerRails rails_;
  rk1_msgs::msg::PowerChannels channels_;
  rk1_msgs::msg::ThermalStatus thermal_;
  std::optional<rk1_msgs::msg::PowerLimit> limit_;

  rclcpp::Publisher<rk1_msgs::msg::PowerState>::SharedPtr state_pub_;
  rclcpp::Publisher<rk1_msgs::msg::PowerRails>::SharedPtr rails_pub_;
  rclcpp::Publisher<rk1_msgs::msg::PowerChannels>::SharedPtr channels_pub_;
  rclcpp::Publisher<rk1_msgs::msg::PowerLimit>::SharedPtr limit_pub_;
  rclcpp::Publisher<rk1_msgs::msg::ThermalStatus>::SharedPtr thermal_pub_;
  rclcpp::Publisher<rk1_msgs::msg::ShutdownRequest>::SharedPtr request_pub_;
  rclcpp::Subscription<rk1_msgs::msg::RecordingStatus>::SharedPtr recording_sub_;
  rclcpp::Subscription<rk1_msgs::msg::TimeStatus>::SharedPtr time_sub_;
  rclcpp::Subscription<rk1_msgs::msg::KitHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr speed_sub_;
  rclcpp::Service<rk1_msgs::srv::SetOutput>::SharedPtr output_srv_;
  rclcpp::Service<rk1_msgs::srv::ClearFaults>::SharedPtr clear_srv_;
  rclcpp::Service<rk1_msgs::srv::Shutdown>::SharedPtr shutdown_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr permit_srv_;
  rclcpp::TimerBase::SharedPtr host_timer_, stop_timer_;
  Worker worker_;   // last, so that its jobs end before the members they use
};

}  // namespace rk1_hw

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_hw::PowerNode)
