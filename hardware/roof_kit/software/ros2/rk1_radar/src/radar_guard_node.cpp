// SPDX-License-Identifier: Apache-2.0
// Stands behind the driver of the radar maker: checks every target list, sets frame and stamp, watches the CAN interfaces.
// It decodes no CAN frame. The layout of the radar messages is known to the library of the maker only.
#include <memory>
#include <string>
#include <vector>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "rk1_radar/can_link.hpp"
#include "rk1_radar/target_cloud.hpp"

namespace rk1_radar
{

using sensor_msgs::msg::PointCloud2;

class RadarGuardNode : public rclcpp::Node
{
public:
  explicit RadarGuardNode(const rclcpp::NodeOptions & options)
  : Node("radar_guard", options), diagnostics_(this)
  {
    const auto names = declare_parameter("names", std::vector<std::string>{});
    const auto inputs = declare_parameter("driver_topics", std::vector<std::string>{});
    const auto frames = declare_parameter("frame_ids", std::vector<std::string>{});
    const auto interfaces = declare_parameter("can_interfaces", std::vector<std::string>{});
    const auto delays = declare_parameter("delays", std::vector<double>(names.size(), 0.0));
    if (names.empty() || inputs.size() != names.size() || frames.size() != names.size() || interfaces.size() != names.size() ||
      delays.size() != names.size())
    {
      throw std::invalid_argument("names, driver_topics, frame_ids, can_interfaces and delays need the same length");
    }
    rule_.max_age = static_cast<int64_t>(declare_parameter("max_stamp_age", 0.2) * 1e9);
    rule_.always_arrival = declare_parameter("stamp_with_arrival", false);
    min_rate_ = declare_parameter("min_rate", 10.0);
    check_can_ = declare_parameter("check_can", true);
    want_fd_ = declare_parameter("can_fd", true);
    sysfs_ = declare_parameter("sysfs_net", std::string("/sys/class/net"));

    diagnostics_.setHardwareID("radars");
    for (size_t i = 0; i < names.size(); i++) {
      radars_.push_back(std::make_unique<Radar>());
      Radar & r = *radars_.back();
      r.name = names[i];
      r.frame = frames[i];
      r.interface = interfaces[i];
      r.rule = rule_;
      r.rule.delay = static_cast<int64_t>(delays[i] * 1e9);
      r.pub = create_publisher<PointCloud2>("radar/" + r.name + "/targets", 10);
      r.sub = create_subscription<PointCloud2>(
        inputs[i], 10, [this, &r](PointCloud2::UniquePtr m) {on_cloud(r, std::move(m));});
      diagnostics_.add("radar " + r.name, [this, &r](diagnostic_updater::DiagnosticStatusWrapper & s) {diagnose(r, s);});
    }
    if (check_can_) {
      timer_ = create_wall_timer(std::chrono::milliseconds(500), [this] {watch_can();});
      watch_can();
    }
  }

private:
  struct Radar
  {
    std::string name, frame, interface, problem, socket_error;
    StampRule rule;
    uint64_t lists = 0, bad = 0, restamped = 0, targets = 0, last_lists = 0, last_bad = 0, last_errors = 0;
    int64_t last_stamp = 0;
    double age = 0.0;
    rclcpp::Time reported;
    CanInterface can;
    CanErrors errors;
    CanErrorSocket socket;
    rclcpp::Publisher<PointCloud2>::SharedPtr pub;
    rclcpp::Subscription<PointCloud2>::SharedPtr sub;
  };

  void on_cloud(Radar & r, PointCloud2::UniquePtr m)
  {
    const std::string why = check_cloud(*m);
    if (!why.empty()) {
      r.bad++;
      r.problem = why;
      return;
    }
    const int64_t arrival = now().nanoseconds();
    const int64_t given = rclcpp::Time(m->header.stamp).nanoseconds();
    bool replaced;
    int64_t t = choose_stamp(given, arrival, r.rule, replaced);
    r.age = (arrival - given) * 1e-9;
    r.restamped += replaced;
    // Two lists must never have the same or a falling time, or a tracker behind it drops one.
    t = std::max(t, r.last_stamp + 1);
    if (t - arrival > 1000000000) {
      t = arrival;    // the clock of the module was set back
    }
    r.last_stamp = t;
    m->header.stamp = rclcpp::Time(t);
    m->header.frame_id = r.frame;
    r.targets = uint64_t{m->width} * m->height;
    r.lists++;
    r.pub->publish(std::move(m));
  }

  void watch_can()
  {
    for (auto & p : radars_) {
      Radar & r = *p;
      r.can = read_can_interface(r.interface, sysfs_);
      if (r.can.exists && !r.socket.is_open()) {
        r.socket_error = r.socket.open(r.interface);
      }
      r.socket.read(r.errors);
    }
  }

  void diagnose(Radar & r, diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const rclcpp::Time t = get_clock()->now();
    const double dt = r.reported.nanoseconds() ? (t - r.reported).seconds() : 0.0;
    const double rate = dt > 0.0 ? static_cast<double>(r.lists - r.last_lists) / dt : 0.0;
    if (rate >= min_rate_) {
      s.summary(DiagnosticStatus::OK, "running");
    } else if (rate > 0.0) {
      s.summaryf(DiagnosticStatus::WARN, "only %.1f target lists per second", rate);
    } else {
      s.summary(DiagnosticStatus::ERROR, "no target lists");
    }
    if (r.bad != r.last_bad) {
      s.mergeSummary(DiagnosticStatus::ERROR, "target list refused: " + r.problem);
    }
    if (check_can_) {
      if (!r.can.exists) {
        s.mergeSummary(DiagnosticStatus::ERROR, "no CAN interface " + r.interface);
      } else if (!r.can.up) {
        s.mergeSummary(DiagnosticStatus::ERROR, r.interface + " is down");
      } else if (r.errors.off_now) {
        s.mergeSummary(DiagnosticStatus::ERROR, r.interface + " is bus off");
      } else if (want_fd_ && !r.can.fd) {
        s.mergeSummary(DiagnosticStatus::WARN, r.interface + " runs without CAN FD");
      } else if (r.errors.total() != r.last_errors) {
        s.mergeSummary(DiagnosticStatus::WARN, "errors on " + r.interface);
      }
      s.add("CAN frames received", r.can.rx_packets);
      s.add("CAN frames dropped", r.can.rx_dropped);
      s.add("CAN FD", r.can.fd);
      s.add("bus off", r.errors.bus_off);
      s.add("error passive", r.errors.error_passive);
      s.add("overflows", r.errors.overflow);
      s.add("protocol errors", r.errors.protocol);
      s.add("restarts of the interface", r.errors.restarts);
      if (!r.socket_error.empty()) {
        s.add("error counters not available", r.socket_error);
      }
    }
    s.addf("target lists per second", "%.1f", rate);
    s.add("targets in the last list", r.targets);
    s.add("stamps replaced", r.restamped);
    s.addf("age of the driver stamp", "%.4f s", r.age);
    r.last_lists = r.lists;
    r.last_bad = r.bad;
    r.last_errors = r.errors.total();
    r.reported = t;
  }

  diagnostic_updater::Updater diagnostics_;
  StampRule rule_;
  double min_rate_;
  bool check_can_, want_fd_;
  std::string sysfs_;
  std::vector<std::unique_ptr<Radar>> radars_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rk1_radar

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_radar::RadarGuardNode)
