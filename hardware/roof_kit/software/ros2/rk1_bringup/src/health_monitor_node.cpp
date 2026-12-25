// SPDX-License-Identifier: Apache-2.0
// Watches topics and /diagnostics and says once per second how the kit is.
#include <algorithm>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rk1_msgs/msg/kit_health.hpp>

#include "health.hpp"

namespace rk1_bringup
{

using rk1_msgs::msg::KitHealth;

class HealthMonitorNode : public rclcpp::Node
{
public:
  explicit HealthMonitorNode(const rclcpp::NodeOptions & options)
  : Node("health_monitor", options)
  {
    const auto topics = declare_parameter("topics", std::vector<std::string>{});
    const auto types = declare_parameter("types", std::vector<std::string>{});
    const auto rates = declare_parameter("rates", std::vector<double>{});
    const auto ages = declare_parameter("max_ages", std::vector<double>{});
    const auto required = declare_parameter("required", std::vector<bool>{});
    if (types.size() != topics.size() || rates.size() != topics.size() || ages.size() != topics.size() ||
      required.size() != topics.size())
    {
      throw std::invalid_argument("topics, types, rates, max_ages and required need the same length");
    }
    // Faults of these names in /diagnostics are shown as warnings only.
    optional_ = declare_parameter("optional_diagnostics", std::vector<std::string>{});
    // Best effort takes from every publisher. A lost message shows as a lower rate, which is what is wanted.
    const auto qos = rclcpp::SensorDataQoS();
    for (size_t i = 0; i < topics.size(); i++) {
      if (rates[i] <= 0.0) {
        throw std::invalid_argument("rate of " + topics[i]);
      }
      watched_.push_back({topics[i], TopicWatch({rates[i], ages[i], required[i]}), nullptr});
    }
    for (size_t i = 0; i < watched_.size(); i++) {
      Watched & w = watched_[i];
      w.sub = create_generic_subscription(
        w.name, types[i], qos, [this, &w](std::shared_ptr<rclcpp::SerializedMessage> m) {
          const auto & r = m->get_rcl_serialized_message();
          std::optional<double> age;
          if (const auto t = header_time(r.buffer, r.buffer_length)) {
            age = static_cast<double>(system_.now().nanoseconds() - *t) * 1e-9;
          }
          w.watch.message(seconds(), age);
        });
    }
    diagnostics_ = create_subscription<diagnostic_msgs::msg::DiagnosticArray>(
      "/diagnostics", 100, [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m) {
        for (const auto & s : m->status) {
          status_[s.name] = {seconds(), s.level, s.message};
        }
      });
    pub_ = create_publisher<KitHealth>("health", 10);
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {report();});
  }

private:
  struct Watched
  {
    std::string name;
    TopicWatch watch;
    rclcpp::GenericSubscription::SharedPtr sub;
  };
  struct Status
  {
    double at;
    uint8_t level;
    std::string message;
  };
  double seconds() {return steady_.now().seconds();}

  void report()
  {
    const double now = seconds();
    KitHealth m;
    m.header.stamp = system_.now();
    std::vector<std::pair<int, std::string>> bad;
    for (auto & w : watched_) {
      const auto r = w.watch.check(now);
      rk1_msgs::msg::TopicHealth t;
      t.name = w.name;
      t.level = static_cast<uint8_t>(r.level);
      t.message = r.message;
      t.rate = static_cast<float>(r.rate);
      t.expected_rate = static_cast<float>(w.watch.rule().rate);
      t.age = static_cast<float>(r.age);
      t.silence = static_cast<float>(r.silence);
      t.count = w.watch.count();
      m.topics.push_back(t);
      if (r.level) {
        bad.emplace_back(r.level, w.name + ": " + r.message);
      }
    }
    for (const auto & [name, s] : status_) {
      int level = std::min<int>(s.level, 2);
      std::string text = s.message;
      if (now - s.at > 5.0) {
        level = 2;
        text = "no diagnostics for " + std::to_string(static_cast<int>(now - s.at)) + " s";
      }
      const bool only_warn = std::any_of(optional_.begin(), optional_.end(), [&n = name](const std::string & o) {
          return n.find(o) != std::string::npos;
        });
      level = only_warn ? std::min(level, 1) : level;
      if (level) {
        bad.emplace_back(level, name + ": " + text);
      }
    }
    std::stable_sort(bad.begin(), bad.end(), [](const auto & a, const auto & b) {return a.first > b.first;});
    m.level = static_cast<uint8_t>(bad.empty() ? 0 : bad.front().first);
    for (const auto & b : bad) {
      m.messages.push_back(b.second);
    }
    if (m.level != last_level_) {
      const std::string first = m.messages.empty() ? "" : ", " + m.messages.front();
      if (m.level == KitHealth::ERROR) {
        RCLCPP_ERROR(get_logger(), "kit has a fault%s (%zu messages)", first.c_str(), m.messages.size());
      } else {
        RCLCPP_INFO(get_logger(), m.level ? "kit works with warnings%s" : "kit is well%s", first.c_str());
      }
      last_level_ = m.level;
    }
    pub_->publish(m);
  }

  rclcpp::Clock steady_{RCL_STEADY_TIME}, system_{RCL_SYSTEM_TIME};
  std::vector<Watched> watched_;
  std::vector<std::string> optional_;
  std::map<std::string, Status> status_;
  uint8_t last_level_ = 255;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Publisher<KitHealth>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rk1_bringup

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_bringup::HealthMonitorNode)
