// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rk1_msgs/msg/board_status.hpp>
#include <rk1_msgs/msg/fault_status.hpp>
#include <rk1_msgs/msg/kit_event.hpp>
#include <rk1_msgs/srv/board_parameter.hpp>
#include <rk1_msgs/srv/read_event_log.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "rk1_hw/board_link.hpp"
#include "rk1_hw/convert.hpp"

namespace rk1_hw
{

// What both boards have in common: link, identity, faults, events, parameters, log lines, diagnostics.
class BoardNode : public rclcpp::Node
{
public:
  ~BoardNode() override;

protected:
  BoardNode(const std::string & node, const std::string & prefix, uint8_t board, const std::string & default_device,
    const rclcpp::NodeOptions & options);

  // Called on the thread of the link.
  virtual void handle(const rkp_frame_t & f, HostNow now) = 0;
  virtual void on_connected() {}
  virtual void on_disconnected() {}

  void start_link() {link_->start();}
  // Derived classes call this first in their destructor, because handle() uses their members.
  void stop_link() {link_->stop();}
  Stamp stamp(const rkp_frame_t & f, HostNow now) const;
  Stamp stamp(uint64_t board_time, bool tai, HostNow now) const;
  void set_faults(uint32_t active, uint32_t latched, const builtin_interfaces::msg::Time & t);
  int tai_minus_utc() const {return tai_minus_utc_;}
  void set_tai_minus_utc(int s);
  void set_host_offset_limit(double s) {time_base_.set_limit(static_cast<int64_t>(s * 1e9));}
  // False: the host clock is not on GNSS time, and all stamps follow the host clock. Thread of the link.
  bool stamps_are_gnss() const {return time_base_.gnss() && !prefer_host_;}
  // Host clock minus GNSS in ns, nothing if unknown.
  std::optional<int64_t> host_minus_gnss(HostNow now) const;
  static bool is_tai(const rkp_frame_t & f) {return (f.flags & (RKP_FLAG_TIME_LOCKED | RKP_FLAG_TIME_HOLDOVER)) != 0;}

  // Encodes a message and sends it as a command.
  template<typename M, typename Encode>
  void command(uint8_t id, const M & m, Encode encode, BoardLink::CommandHandler done)
  {
    uint8_t buf[RKP_PAYLOAD_MAX];
    const int n = encode(&m, buf, sizeof buf);
    if (n < 0) {
      done(RKP_RESULT_BAD_VALUE);
      return;
    }
    link_->command(id, buf, static_cast<size_t>(n), std::move(done));
  }
  template<typename M, typename Encode>
  bool send(uint8_t id, const M & m, Encode encode)
  {
    uint8_t buf[RKP_PAYLOAD_MAX];
    const int n = encode(&m, buf, sizeof buf);
    return n >= 0 && link_->send(id, buf, static_cast<size_t>(n));
  }
  // Service that answers when the board has answered.
  template<typename S>
  typename rclcpp::Service<S>::SharedPtr command_service(
    const std::string & name,
    std::function<void(const typename S::Request &, BoardLink::CommandHandler)> run)
  {
    return create_service<S>(
      name, [run](std::shared_ptr<rclcpp::Service<S>> service, const std::shared_ptr<rmw_request_id_t> id,
      const std::shared_ptr<typename S::Request> request) {
        run(
          *request, [service, id](int result) {
            typename S::Response r;
            r.success = result == RKP_RESULT_OK;
            r.message = BoardLink::result_text(result);
            service->send_response(*id, r);
          });
      });
  }

  std::unique_ptr<BoardLink> link_;
  diagnostic_updater::Updater diagnostics_;
  const std::string board_name_;
  const bool nav_;

private:
  void on_frame(const rkp_frame_t & f, HostNow now);
  void on_state(bool connected, const std::string & why);
  void publish_board(const rkp_heartbeat_t & h, bool connected, const builtin_interfaces::msg::Time & t);
  void diagnose_link(diagnostic_updater::DiagnosticStatusWrapper & s);
  void diagnose_faults(diagnostic_updater::DiagnosticStatusWrapper & s);
  void board_parameter(
    std::shared_ptr<rclcpp::Service<rk1_msgs::srv::BoardParameter>> service, std::shared_ptr<rmw_request_id_t> id,
    std::shared_ptr<rk1_msgs::srv::BoardParameter::Request> request);
  void finish_parameter(const rkp_param_value_t * value, int result);

  struct ParameterCall
  {
    std::shared_ptr<rclcpp::Service<rk1_msgs::srv::BoardParameter>> service;
    std::shared_ptr<rmw_request_id_t> id;
    uint16_t param;
    int64_t since;
  };

  bool prefer_host_;
  TimeBase time_base_;   // thread of the link
  std::atomic<int> tai_minus_utc_;
  mutable std::mutex state_mutex_;
  rkp_info_t info_{};
  rkp_heartbeat_t heartbeat_{};
  bool have_info_ = false, have_heartbeat_ = false;
  std::string identity_problem_;
  uint32_t restarts_ = 0;
  uint32_t faults_ = 0, latched_ = 0;
  bool faults_known_ = false;
  int64_t faults_at_ = 0;
  uint64_t last_damaged_ = 0, last_lost_ = 0;
  std::string down_reason_ = "not opened yet";
  std::vector<ParameterCall> parameter_calls_;

  rclcpp::Publisher<rk1_msgs::msg::BoardStatus>::SharedPtr board_pub_;
  rclcpp::Publisher<rk1_msgs::msg::FaultStatus>::SharedPtr fault_pub_;
  rclcpp::Publisher<rk1_msgs::msg::KitEvent>::SharedPtr event_pub_;
  rclcpp::Service<rk1_msgs::srv::BoardParameter>::SharedPtr parameter_srv_;
  rclcpp::Service<rk1_msgs::srv::ReadEventLog>::SharedPtr log_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr service_mode_srv_;
  rclcpp::TimerBase::SharedPtr parameter_timer_;
};

}  // namespace rk1_hw
