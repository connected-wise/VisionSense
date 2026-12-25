// SPDX-License-Identifier: Apache-2.0
// Brings a lifecycle node to the state active and holds it there, also after the node has died and was started again.
// The events of launch_ros cannot do this: after a crash they wait for the answer of the dead process.
#include <chrono>
#include <optional>
#include <string>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <lifecycle_msgs/msg/state.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <lifecycle_msgs/srv/change_state.hpp>
#include <lifecycle_msgs/srv/get_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

namespace rk1_bringup
{

using lifecycle_msgs::msg::State;
using lifecycle_msgs::msg::Transition;
using lifecycle_msgs::srv::ChangeState;
using lifecycle_msgs::srv::GetState;

class LifecycleKeeperNode : public rclcpp::Node
{
public:
  explicit LifecycleKeeperNode(const rclcpp::NodeOptions & options)
  : Node("lifecycle_keeper", options)
  {
    target_ = declare_parameter("node", std::string(""));
    // A transition of the lidar driver talks to the sensor and can take long.
    patience_ = declare_parameter("transition_timeout", 60.0);
    if (target_.empty()) {
      throw std::invalid_argument("parameter node is empty");
    }
    get_ = create_client<GetState>(target_ + "/get_state");
    change_ = create_client<ChangeState>(target_ + "/change_state");
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {step();});
  }

private:
  double seconds() {return steady_.now().seconds();}

  void step()
  {
    const double now = seconds();
    if (asked_at_ && now - *asked_at_ > 3.0) {
      get_->prune_pending_requests();      // the node that got the question is gone
      asked_at_.reset();
    }
    if (changed_at_ && now - *changed_at_ > patience_) {
      RCLCPP_WARN(get_logger(), "%s does not finish a transition", target_.c_str());
      change_->prune_pending_requests();
      changed_at_.reset();
    }
    if (!asked_at_ && get_->service_is_ready()) {
      asked_at_ = now;
      get_->async_send_request(std::make_shared<GetState::Request>(), [this](rclcpp::Client<GetState>::SharedFuture f) {
          asked_at_.reset();
          answered_at_ = seconds();
          on_state(f.get()->current_state);
        });
    }
    if (now - answered_at_ > 5.0) {
      state_ = "no answer";
      active_ = false;
    }
    diagnostic_msgs::msg::DiagnosticArray a;
    a.header.stamp = this->now();
    a.status.resize(1);
    a.status[0].name = target_ + ": lifecycle";
    a.status[0].message = state_;
    a.status[0].level = active_ ? diagnostic_msgs::msg::DiagnosticStatus::OK : diagnostic_msgs::msg::DiagnosticStatus::ERROR;
    diagnostics_->publish(a);
  }

  void on_state(const State & s)
  {
    if (s.label != state_) {
      RCLCPP_INFO(get_logger(), "%s is %s", target_.c_str(), s.label.c_str());
    }
    state_ = s.label;
    active_ = s.id == State::PRIMARY_STATE_ACTIVE;
    // A node that answers with a primary state does not work on a transition. An older request went to a process that died.
    if (s.id == State::PRIMARY_STATE_UNCONFIGURED) {
      change(Transition::TRANSITION_CONFIGURE);
    } else if (s.id == State::PRIMARY_STATE_INACTIVE) {
      change(Transition::TRANSITION_ACTIVATE);
    }
  }

  void change(uint8_t transition)
  {
    if (!change_->service_is_ready() || (changed_at_ && seconds() - *changed_at_ < 3.0)) {
      return;
    }
    change_->prune_pending_requests();
    changed_at_ = seconds();
    auto q = std::make_shared<ChangeState::Request>();
    q->transition.id = transition;
    change_->async_send_request(q, [this](rclcpp::Client<ChangeState>::SharedFuture f) {
        changed_at_.reset();
        if (!f.get()->success) {
          RCLCPP_WARN(get_logger(), "%s refused a transition, next try follows", target_.c_str());
        }
      });
  }

  std::string target_, state_ = "no answer";
  double patience_, answered_at_ = 0.0;
  bool active_ = false;
  std::optional<double> asked_at_, changed_at_;
  rclcpp::Clock steady_{RCL_STEADY_TIME};
  rclcpp::Client<GetState>::SharedPtr get_;
  rclcpp::Client<ChangeState>::SharedPtr change_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rk1_bringup

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_bringup::LifecycleKeeperNode)
