// SPDX-License-Identifier: Apache-2.0
#include "rk1_hw/board_node.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "rk_names.hpp"

namespace rk1_hw
{

namespace
{
constexpr uint32_t kServiceKey = 0x4B523153u;   // PROTOCOL.md, message SERVICE
}

BoardNode::BoardNode(
  const std::string & node, const std::string & prefix, uint8_t board, const std::string & default_device,
  const rclcpp::NodeOptions & options)
: Node(node, "rk1", options), diagnostics_(this), board_name_(board == RKP_BOARD_NAV ? "RK-NAV" : "RK-PWR"), nav_(board == RKP_BOARD_NAV)
{
  BoardLink::Options o;
  o.device = declare_parameter("device", default_device);
  o.baud = static_cast<unsigned>(declare_parameter<int64_t>("baud", RKP_BAUD));
  o.silence_timeout = declare_parameter("silence_timeout", o.silence_timeout);
  o.reopen_after = declare_parameter("reopen_after", o.reopen_after);
  prefer_host_ = declare_parameter("stamp_with_host_clock", false);
  tai_minus_utc_ = static_cast<int>(declare_parameter<int64_t>("tai_minus_utc", 37));

  board_pub_ = create_publisher<rk1_msgs::msg::BoardStatus>(prefix + "/board", 10);
  fault_pub_ = create_publisher<rk1_msgs::msg::FaultStatus>("faults", rclcpp::QoS(10).transient_local());
  event_pub_ = create_publisher<rk1_msgs::msg::KitEvent>("events", 100);

  link_ = std::make_unique<BoardLink>(
    o, [this](const rkp_frame_t & f, HostNow now) {on_frame(f, now);},
    [this](bool on, const std::string & why) {on_state(on, why);});
  link_->set_tai_minus_utc(tai_minus_utc_);

  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  parameter_srv_ = create_service<rk1_msgs::srv::BoardParameter>(
    prefix + "/parameter", std::bind(&BoardNode::board_parameter, this, _1, _2, _3));
  parameter_timer_ = create_wall_timer(std::chrono::milliseconds(200), [this] {finish_parameter(nullptr, 0);});
  log_srv_ = command_service<rk1_msgs::srv::ReadEventLog>(
    prefix + "/read_event_log", [this](const rk1_msgs::srv::ReadEventLog::Request & q, BoardLink::CommandHandler done) {
      rkp_event_log_req_t m{};
      m.first = q.first;
      m.count = q.count;
      m.action = RKP_LOG_ACTION_READ;
      command(RKP_ID_EVENT_LOG_REQ, m, rkp_event_log_req_encode, std::move(done));
    });
  service_mode_srv_ = command_service<std_srvs::srv::SetBool>(
    prefix + "/service_mode", [this](const std_srvs::srv::SetBool::Request & q, BoardLink::CommandHandler done) {
      rkp_service_t m{};
      m.mode = q.data ? 1 : 0;
      m.timeout_s = 600;
      m.key = kServiceKey;
      command(RKP_ID_SERVICE, m, rkp_service_encode, std::move(done));
    });

  diagnostics_.setHardwareID(board_name_);
  diagnostics_.add(board_name_ + " link", this, &BoardNode::diagnose_link);
  diagnostics_.add(board_name_ + " faults", this, &BoardNode::diagnose_faults);
}

BoardNode::~BoardNode() {stop_link();}

void BoardNode::set_tai_minus_utc(int s)
{
  tai_minus_utc_ = s;
  link_->set_tai_minus_utc(s);
}

Stamp BoardNode::stamp(uint64_t board_time, bool tai, HostNow now) const
{
  return make_stamp(board_time, tai, tai_minus_utc_, link_->clock_offset(), now, !stamps_are_gnss());
}

std::optional<int64_t> BoardNode::host_minus_gnss(HostNow now) const
{
  const auto offset = link_->clock_offset();   // board minus host monotonic
  if (!offset || !offset->tai) {
    return std::nullopt;
  }
  return now.real - (now.mono + offset->offset_ns - int64_t{tai_minus_utc_} * 1000000000);
}

Stamp BoardNode::stamp(const rkp_frame_t & f, HostNow now) const {return stamp(f.time_ns, is_tai(f), now);}

void BoardNode::on_state(bool connected, const std::string & why)
{
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    down_reason_ = why;
    if (!connected) {
      have_info_ = have_heartbeat_ = faults_known_ = false;
    }
  }
  if (connected) {
    RCLCPP_INFO(get_logger(), "%s is connected", board_name_.c_str());
    on_connected();
  } else {
    RCLCPP_WARN(get_logger(), "%s is not connected: %s", board_name_.c_str(), why.c_str());
    publish_board({}, false, this->now());
    on_disconnected();
  }
}

void BoardNode::on_frame(const rkp_frame_t & f, HostNow now)
{
  if (is_tai(f)) {
    const bool before = time_base_.gnss();
    const auto offset = link_->clock_offset();
    const auto difference = host_minus_gnss(now);
    if (time_base_.update(difference, offset ? offset->error_ns : 0, now.mono) != before) {
      if (before) {
        RCLCPP_WARN(
          get_logger(), "the host clock is off by %.6f s from GNSS, stamps follow the host clock now",
          difference.value_or(0) * 1e-9);
      } else {
        RCLCPP_INFO(get_logger(), "the host clock follows GNSS, stamps are GNSS time now");
      }
    }
  }
  switch (f.type) {
    case RKP_ID_INFO: {
        rkp_info_t m;
        if (rkp_info_decode(&m, f.payload, f.len) != RKP_OK) {
          break;
        }
        const bool right_board = m.board == (nav_ ? RKP_BOARD_NAV : RKP_BOARD_PWR);
        std::lock_guard<std::mutex> lock(state_mutex_);
        char text[96] = "";
        if (!right_board) {
          snprintf(text, sizeof text, "board %u answers on this port", m.board);
        } else if (m.schema != RKP_SCHEMA) {
          snprintf(text, sizeof text, "firmware uses another protocol.yaml: %08x there, %08x here", m.schema, RKP_SCHEMA);
        }
        if (identity_problem_ != text && text[0] != 0) {
          RCLCPP_ERROR(get_logger(), "%s: %s", board_name_.c_str(), text);
        }
        identity_problem_ = text;
        info_ = m;
        have_info_ = true;
        break;
      }
    case RKP_ID_HEARTBEAT: {
        rkp_heartbeat_t m;
        if (rkp_heartbeat_decode(&m, f.payload, f.len) != RKP_OK) {
          break;
        }
        bool restarted = false;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          // The counter also wraps after 49.7 days. That looks like a restart once and costs nothing but a new clock offset.
          restarted = heartbeat_.uptime_ms > m.uptime_ms;
          restarts_ += restarted;
          heartbeat_ = m;
          have_heartbeat_ = true;
        }
        if (restarted) {
          RCLCPP_WARN(get_logger(), "%s has started again", board_name_.c_str());
          link_->reset_clock();
          rkp_get_t get{};
          get.type = RKP_ID_INFO;
          send(RKP_ID_GET, get, rkp_get_encode);
        }
        publish_board(m, true, to_time(stamp(f, now).utc_ns));
        if (nav_) {
          set_faults(m.faults, m.faults, to_time(stamp(f, now).utc_ns));
        }
        break;
      }
    case RKP_ID_LOG: {
        rkp_log_t m;
        if (rkp_log_decode(&m, f.payload, f.len) != RKP_OK) {
          break;
        }
        const std::string text(reinterpret_cast<const char *>(m.text), m.text_len);
        if (m.level >= RKP_LEVEL_ERROR) {
          RCLCPP_ERROR(get_logger(), "%s: %s", board_name_.c_str(), text.c_str());
        } else if (m.level == RKP_LEVEL_WARN) {
          RCLCPP_WARN(get_logger(), "%s: %s", board_name_.c_str(), text.c_str());
        } else {
          RCLCPP_INFO(get_logger(), "%s: %s", board_name_.c_str(), text.c_str());
        }
        break;
      }
    case RKP_ID_PARAM_VALUE: {
        rkp_param_value_t m;
        if (rkp_param_value_decode(&m, f.payload, f.len) == RKP_OK) {
          finish_parameter(&m, RKP_RESULT_OK);
        }
        break;
      }
    case RKP_ID_EVENT: {
        rkp_event_t m;
        if (rkp_event_decode(&m, f.payload, f.len) != RKP_OK) {
          break;
        }
        rk1_msgs::msg::KitEvent e;
        const bool replay = (m.flags & RKP_EVENT_FLAGS_REPLAY) != 0;
        const bool tai = (m.flags & RKP_EVENT_FLAGS_TIME_IS_TAI) != 0;
        // A stored event with the uptime of an older start has no known relation to any clock of today.
        const bool known = tai || !replay;
        e.header.stamp = to_time(known ? stamp(f.time_ns, tai, now).utc_ns : now.real);
        e.stamp_known = known;
        e.board = board_name_;
        e.index = m.index;
        e.start = m.start;
        e.code = m.code;
        e.name = event_name(nav_, m.code);
        e.source = m.source == 255 ? -1 : m.source;
        e.severity = m.severity;
        e.value = m.value;
        e.replay = replay;
        e.uptime = m.uptime_ms * 1e-3;
        event_pub_->publish(e);
        break;
      }
    default:
      break;
  }
  handle(f, now);
}

void BoardNode::publish_board(const rkp_heartbeat_t & h, bool connected, const builtin_interfaces::msg::Time & t)
{
  rk1_msgs::msg::BoardStatus m;
  const auto st = link_->stats();
  m.header.stamp = t;
  m.board = board_name_;
  m.connected = connected;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    m.schema_matches = identity_problem_.empty();
    m.board_restarts = restarts_;
    if (have_info_) {
      char buf[40];
      snprintf(buf, sizeof buf, "%u.%u.%u+%08x", info_.fw_major, info_.fw_minor, info_.fw_patch, info_.build_id);
      m.firmware = buf;
      m.hardware_revision = std::string(1, static_cast<char>(info_.hw_rev));
      for (const uint8_t b : info_.uid) {
        snprintf(buf, sizeof buf, "%02x", b);
        m.unique_id += buf;
      }
      m.reset_cause = names::reset_cause(info_.reset_cause);
    }
  }
  m.uptime = h.uptime_ms * 1e-3f;
  m.cpu_load = h.cpu_load;
  m.faults = h.faults;
  m.fault_names = nav_ ? nav_fault_names(h.faults) : power_fault_names(h.faults);
  m.rx_frames = st.rx_frames;
  m.rx_damaged = st.rx_damaged;
  m.rx_lost = st.rx_lost;
  m.rx_other_version = st.rx_other_version;
  m.tx_frames = st.tx_frames;
  m.tx_dropped = st.tx_dropped;
  m.board_rx_damaged = h.rx_damaged;
  m.board_rx_lost = h.rx_lost;
  m.board_tx_dropped = h.tx_dropped;
  m.reconnects = st.reconnects;
  board_pub_->publish(m);
}

void BoardNode::set_faults(uint32_t active, uint32_t latched, const builtin_interfaces::msg::Time & t)
{
  const int64_t now = monotonic_ns();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (faults_known_ && active == faults_ && latched == latched_ && now - faults_at_ < 1000000000) {
      return;
    }
    if (faults_known_ && (active & ~faults_) != 0) {
      for (const auto & n : nav_ ? nav_fault_names(active & ~faults_) : power_fault_names(active & ~faults_)) {
        RCLCPP_WARN(get_logger(), "%s fault: %s", board_name_.c_str(), n.c_str());
      }
    }
    faults_ = active;
    latched_ = latched;
    faults_known_ = true;
    faults_at_ = now;
  }
  rk1_msgs::msg::FaultStatus m;
  m.header.stamp = t;
  m.board = board_name_;
  m.active_bits = active;
  m.latched_bits = latched;
  m.active = nav_ ? nav_fault_names(active) : power_fault_names(active);
  m.latched = nav_ ? nav_fault_names(latched) : power_fault_names(latched);
  fault_pub_->publish(m);
}

void BoardNode::board_parameter(
  std::shared_ptr<rclcpp::Service<rk1_msgs::srv::BoardParameter>> service, std::shared_ptr<rmw_request_id_t> id,
  std::shared_ptr<rk1_msgs::srv::BoardParameter::Request> request)
{
  using Response = rk1_msgs::srv::BoardParameter::Response;
  const auto refuse = [service, id](const std::string & text) {
      Response r;
      r.message = text;
      service->send_response(*id, r);
    };
  uint8_t type = 0;
  bool found = false;
#define RK1_FIND(name, number, kind, def, low, high) if (request->id == number) {type = kind; found = true;}
  if (nav_) {
    RKP_NAV_PARAM_TABLE(RK1_FIND)
  } else {
    RKP_PWR_PARAM_TABLE(RK1_FIND)
  }
#undef RK1_FIND
  if (!found) {
    return refuse("this board has no such parameter");
  }
  const auto ask = [this, service, id, param = request->id]() {
      {
        std::lock_guard<std::mutex> lock(state_mutex_);
        parameter_calls_.push_back({service, id, param, monotonic_ns()});
      }
      rkp_get_t get{};
      get.type = RKP_ID_PARAM_VALUE;
      get.param_id = param;
      send(RKP_ID_GET, get, rkp_get_encode);
    };
  if (!link_->connected()) {
    return refuse(BoardLink::result_text(BoardLink::kNotConnected));
  }
  if (!request->write) {
    return ask();
  }
  rkp_param_set_t m{};
  m.param_id = request->id;
  m.value_type = type;
  m.store = request->store ? 1 : 0;
  const double v = request->value;
  if (type == RKP_VALUE_TYPE_F32) {
    const float x = static_cast<float>(v);
    std::memcpy(&m.value, &x, 4);
  } else if (std::floor(v) != v || v < (type == RKP_VALUE_TYPE_I32 ? -2147483648.0 : 0.0) ||
    v > (type == RKP_VALUE_TYPE_I32 ? 2147483647.0 : 4294967295.0))
  {
    return refuse("this parameter needs a whole number in range");
  } else {
    m.value = type == RKP_VALUE_TYPE_I32 ? static_cast<uint32_t>(static_cast<int32_t>(v)) : static_cast<uint32_t>(v);
  }
  // The value is read back, so the answer shows what the board really holds.
  command(
    RKP_ID_PARAM_SET, m, rkp_param_set_encode, [refuse, ask](int result) {
      if (result == RKP_RESULT_OK) {
        ask();
      } else {
        refuse(BoardLink::result_text(result));
      }
    });
}

void BoardNode::finish_parameter(const rkp_param_value_t * value, int result)
{
  std::vector<ParameterCall> done;
  const int64_t now = monotonic_ns();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    std::vector<ParameterCall> keep;
    for (auto & c : parameter_calls_) {
      const bool hit = value ? c.param == value->param_id : now - c.since > 1000000000;
      (hit ? done : keep).push_back(std::move(c));
    }
    parameter_calls_.swap(keep);
  }
  for (auto & c : done) {
    rk1_msgs::srv::BoardParameter::Response r;
    r.success = value != nullptr;
    r.message = BoardLink::result_text(value ? result : BoardLink::kNoAnswer);
    if (value) {
      float f;
      std::memcpy(&f, &value->value, 4);
      r.value = value->value_type == RKP_VALUE_TYPE_F32 ? f :
        value->value_type == RKP_VALUE_TYPE_I32 ? static_cast<double>(static_cast<int32_t>(value->value)) : value->value;
      r.stored = value->stored != 0;
    }
    c.service->send_response(*c.id, r);
  }
}

void BoardNode::diagnose_link(diagnostic_updater::DiagnosticStatusWrapper & s)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  const auto st = link_->stats();
  const auto offset = link_->clock_offset();
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!link_->connected()) {
    s.summary(DiagnosticStatus::ERROR, "not connected: " + down_reason_);
  } else if (!identity_problem_.empty()) {
    s.summary(DiagnosticStatus::ERROR, identity_problem_);
  } else if (st.rx_damaged != last_damaged_ || st.rx_lost != last_lost_) {
    s.summary(DiagnosticStatus::WARN, "frames damaged or lost in the last second");
  } else {
    s.summary(DiagnosticStatus::OK, "connected");
  }
  last_damaged_ = st.rx_damaged;
  last_lost_ = st.rx_lost;
  s.add("frames received", st.rx_frames);
  s.add("frames damaged", st.rx_damaged);
  s.add("frames lost", st.rx_lost);
  s.add("frames of another protocol version", st.rx_other_version);
  s.add("frames sent", st.tx_frames);
  s.add("frames not sent", st.tx_dropped);
  s.add("commands repeated", st.commands_repeated);
  s.add("commands without answer", st.commands_failed);
  s.add("device opened again", st.reconnects);
  s.add("board restarts", restarts_);
  if (offset) {
    s.addf("round trip", "%.3f ms", offset->error_ns * 2e-6);
  }
  if (have_heartbeat_) {
    s.add("board: processor load in percent", int{heartbeat_.cpu_load});
    s.add("board: frames damaged", heartbeat_.rx_damaged);
    s.add("board: frames lost", heartbeat_.rx_lost);
    s.add("board: free stack in byte", heartbeat_.stack_free);
  }
  if (have_info_) {
    s.addf("firmware", "%u.%u.%u+%08x", info_.fw_major, info_.fw_minor, info_.fw_patch, info_.build_id);
  }
}

void BoardNode::diagnose_faults(diagnostic_updater::DiagnosticStatusWrapper & s)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!faults_known_) {
    s.summary(DiagnosticStatus::STALE, "unknown");
    return;
  }
  const auto join = [this](uint32_t bits) {
      std::string out;
      for (const auto & n : nav_ ? nav_fault_names(bits) : power_fault_names(bits)) {
        out += (out.empty() ? "" : ", ") + n;
      }
      return out;
    };
  if (faults_ != 0) {
    s.summary(DiagnosticStatus::ERROR, join(faults_));
  } else if (latched_ != 0) {
    s.summary(DiagnosticStatus::WARN, "earlier: " + join(latched_));
  } else {
    s.summary(DiagnosticStatus::OK, "no fault");
  }
}

}  // namespace rk1_hw
