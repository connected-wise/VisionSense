// SPDX-License-Identifier: Apache-2.0
#include "rk1_hw/board_link.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <utility>

namespace rk1_hw
{

namespace
{
constexpr int64_t kSecond = 1000000000;
int64_t to_ns(double s) {return static_cast<int64_t>(s * 1e9);}

speed_t speed_of(unsigned baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B0;
  }
}
}  // namespace

const char * BoardLink::result_text(int result)
{
  switch (result) {
    case RKP_RESULT_OK: return "done";
    case RKP_RESULT_UNKNOWN: return "the board does not know this command";
    case RKP_RESULT_BAD_VALUE: return "value out of range";
    case RKP_RESULT_NOT_NOW: return "not possible in this state";
    case RKP_RESULT_BUSY: return "board is busy";
    case RKP_RESULT_FAILED: return "failed on the board";
    case RKP_RESULT_NOT_ALLOWED: return "not allowed";
    case kNoAnswer: return "no answer from the board";
    case kNotConnected: return "board is not connected";
    default: return "unknown result";
  }
}

BoardLink::BoardLink(Options options, FrameHandler on_frame, StateHandler on_state)
: opt_(std::move(options)), frame_handler_(std::move(on_frame)), state_handler_(std::move(on_state))
{
  wake_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
}

BoardLink::~BoardLink()
{
  stop();
  if (wake_fd_ >= 0) {
    ::close(wake_fd_);
  }
}

void BoardLink::start()
{
  if (!thread_.joinable()) {
    stop_ = false;
    thread_ = std::thread([this] {run();});
  }
}

void BoardLink::stop()
{
  stop_ = true;
  wake();
  if (thread_.joinable()) {
    thread_.join();
  }
}

void BoardLink::wake()
{
  const uint64_t one = 1;
  if (::write(wake_fd_, &one, sizeof one) < 0) {
    // The counter is full, so the thread is awake already.
  }
}

int64_t BoardLink::wire_time(size_t payload) const
{
  if (opt_.baud == 0) {
    return 0;
  }
  // 12 bytes header, 4 bytes CRC, 1 byte COBS, 1 closing zero, 10 bits per byte.
  return static_cast<int64_t>(payload + 18) * 10 * kSecond / opt_.baud;
}

std::vector<uint8_t> BoardLink::encode(uint8_t type, const uint8_t * payload, size_t len, uint16_t & seq)
{
  rkp_frame_t f{};
  if (len > RKP_PAYLOAD_MAX) {
    return {};
  }
  f.type = type;
  f.len = static_cast<uint8_t>(len);
  seq = seq_++;
  f.seq = seq;
  f.time_ns = static_cast<uint64_t>(realtime_ns() + int64_t{tai_minus_utc_} * kSecond);
  if (len > 0) {
    memcpy(f.payload, payload, len);
  }
  std::vector<uint8_t> wire(RKP_WIRE_MAX);
  const int n = rkp_frame_encode(&f, wire.data(), wire.size());
  wire.resize(n > 0 ? static_cast<size_t>(n) : 0);
  return wire;
}

bool BoardLink::queue(const std::vector<uint8_t> & wire)
{
  if (wire.empty() || fd_ < 0 || tx_.size() + wire.size() > opt_.tx_limit) {
    stats_.tx_dropped++;
    return false;
  }
  tx_.insert(tx_.end(), wire.begin(), wire.end());
  stats_.tx_frames++;
  return true;
}

bool BoardLink::send(uint8_t type, const uint8_t * payload, size_t len)
{
  bool ok;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    uint16_t seq;
    ok = queue(encode(type, payload, len, seq));
  }
  wake();
  return ok;
}

void BoardLink::command(uint8_t type, const uint8_t * payload, size_t len, CommandHandler done)
{
  bool ok = false;
  if (connected_) {
    std::lock_guard<std::mutex> lock(mutex_);
    Pending p;
    p.wire = encode(type, payload, len, p.seq);
    p.type = type;
    p.repeats = 0;
    p.repeat_at = monotonic_ns() + to_ns(opt_.command_timeout);
    p.done = done;
    ok = queue(p.wire);
    if (ok) {
      pending_.push_back(std::move(p));
    }
  }
  wake();
  if (!ok && done) {
    done(kNotConnected);
  }
}

BoardLink::Stats BoardLink::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

std::optional<ClockOffset::Estimate> BoardLink::clock_offset() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return clock_.best();
}

void BoardLink::reset_clock()
{
  std::lock_guard<std::mutex> lock(mutex_);
  clock_.reset();
}

bool BoardLink::open_device(std::string & why)
{
  const int fd = ::open(opt_.device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) {
    why = opt_.device + ": " + strerror(errno);
    return false;
  }
  const auto fail = [&](const std::string & text) {
      why = opt_.device + ": " + text;
      ::close(fd);
      return false;
    };
  // Two programs on one port would each see half of the frames.
  if (::flock(fd, LOCK_EX | LOCK_NB) != 0) {
    return fail("in use by another program");
  }
  termios t{};
  if (tcgetattr(fd, &t) != 0) {
    return fail(std::string("not a serial port, ") + strerror(errno));
  }
  cfmakeraw(&t);
  t.c_cflag |= CLOCAL | CREAD;
  t.c_cflag &= ~static_cast<tcflag_t>(CRTSCTS | CSTOPB | PARENB);
  t.c_cc[VMIN] = 1;    // with 0 an empty read looks like a device that is gone
  t.c_cc[VTIME] = 0;
  if (opt_.baud != 0) {
    const speed_t speed = speed_of(opt_.baud);
    if (speed == B0 || cfsetispeed(&t, speed) != 0 || cfsetospeed(&t, speed) != 0) {
      return fail("speed not supported");
    }
  }
  if (tcsetattr(fd, TCSANOW, &t) != 0) {
    return fail(std::string("settings refused, ") + strerror(errno));
  }
  tcflush(fd, TCIOFLUSH);
  std::lock_guard<std::mutex> lock(mutex_);
  fd_ = fd;
  tx_.assign(1, 0);   // an extra zero ends whatever the board saw before
  clock_.reset();
  rkp_rx_init(&rx_);
  base_damaged_ = stats_.rx_damaged;
  base_lost_ = stats_.rx_lost;
  base_version_ = stats_.rx_other_version;
  return true;
}

void BoardLink::close_device(const std::string & why)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ >= 0) {
      ::close(fd_);
    }
    fd_ = -1;
    tx_.clear();
    clock_.reset();
  }
  set_connected(false, why);
  fail_pending(kNotConnected);
}

void BoardLink::set_connected(bool on, const std::string & why)
{
  if (connected_ == on && (on || why == last_error_)) {
    return;
  }
  connected_ = on;
  last_error_ = on ? "" : why;
  if (state_handler_) {
    state_handler_(on, why);
  }
}

void BoardLink::fail_pending(int result)
{
  std::vector<Pending> old;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    old.swap(pending_);
    stats_.commands_failed += static_cast<uint32_t>(old.size());
  }
  for (auto & p : old) {
    if (p.done) {
      p.done(result);
    }
  }
}

void BoardLink::flush()
{
  std::lock_guard<std::mutex> lock(mutex_);
  while (!tx_.empty() && fd_ >= 0) {
    const ssize_t n = ::write(fd_, tx_.data(), tx_.size());
    if (n <= 0) {
      break;    // full, or gone: the read side finds out
    }
    tx_.erase(tx_.begin(), tx_.begin() + n);
  }
}

void BoardLink::on_frame(const rkp_frame_t & f, HostNow now)
{
  if (f.type == RKP_ID_ACK) {
    rkp_ack_t ack;
    CommandHandler done;
    if (rkp_ack_decode(&ack, f.payload, f.len) == RKP_OK) {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = std::find_if(pending_.begin(), pending_.end(), [&](const Pending & p) {
            return p.type == ack.acked_type && p.seq == ack.acked_seq;
          });
      if (it != pending_.end()) {
        done = std::move(it->done);
        pending_.erase(it);
      }
    }
    if (done) {
      done(ack.result);
    }
  } else if (f.type == RKP_ID_TIME_RESP) {
    rkp_time_resp_t m;
    if (rkp_time_resp_decode(&m, f.payload, f.len) == RKP_OK && m.t1 == req_id_ && req_id_ != 0) {
      const bool tai = (f.flags & (RKP_FLAG_TIME_LOCKED | RKP_FLAG_TIME_HOLDOVER)) != 0;
      // t2 is taken when the request is complete, t3 before the answer goes out. The bytes on the wire do not belong to the offset.
      const int64_t t1 = req_t1_ + wire_time(8), t4 = now.mono - wire_time(24);
      std::lock_guard<std::mutex> lock(mutex_);
      const auto t2 = static_cast<int64_t>(m.t2), t3 = static_cast<int64_t>(m.t3);
      if (!clock_.add(t1, t2, t3, t4, tai)) {
        clock_.add(req_t1_, t2, t3, now.mono, tai);
      }
      req_id_ = 0;
    }
  } else if (f.type != RKP_ID_EVENT) {    // a stored event can carry an old kind of time
    // The board has changed from its uptime to TAI or back. Until the next offset its times say nothing, so ask at once.
    const bool tai = (f.flags & (RKP_FLAG_TIME_LOCKED | RKP_FLAG_TIME_HOLDOVER)) != 0;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto known = clock_.best();
    if (known && known->tai != tai && now.mono - req_t1_ > 50000000) {
      next_time_req_ = 0;
    }
  }
  if (frame_handler_) {
    frame_handler_(f, now);
  }
}

void BoardLink::on_bytes(const uint8_t * data, size_t n, HostNow now)
{
  rkp_frame_t f;
  for (size_t i = 0; i < n; i++) {
    const int r = rkp_rx_byte(&rx_, data[i], &f);
    if (r == 0) {
      continue;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stats_.rx_damaged = base_damaged_ + rx_.damaged;
      stats_.rx_lost = base_lost_ + rx_.lost;
      stats_.rx_other_version = base_version_ + rx_.version;
      stats_.rx_frames += r == 1;
    }
    if (r == 1) {
      last_good_ = now.mono;
      set_connected(true, "");
      on_frame(f, now);
    }
  }
}

// An answer that waited on a busy computer moves the offset by half of the wait, and with 10 ms the images miss their triggers.
// So a new offset must not rest on one answer until the next period.
bool BoardLink::quick() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !clock_.settled();
}

void BoardLink::service_timers(int64_t now)
{
  std::vector<CommandHandler> failed;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (auto it = pending_.begin(); it != pending_.end(); ) {
      if (now < it->repeat_at) {
        ++it;
      } else if (it->repeats < opt_.command_repeats) {
        queue(it->wire);
        it->repeats++;
        it->repeat_at = now + to_ns(opt_.command_timeout);
        stats_.commands_repeated++;
        ++it;
      } else {
        stats_.commands_failed++;
        failed.push_back(std::move(it->done));
        it = pending_.erase(it);
      }
    }
  }
  for (auto & done : failed) {
    if (done) {
      done(kNoAnswer);
    }
  }
  // A question that is still open keeps its full period, else a slow answer would never be the right one.
  if (now >= next_time_req_ ||
    (req_id_ == 0 && now - req_t1_ >= to_ns(opt_.time_request_quick) && quick()))
  {
    next_time_req_ = now + to_ns(opt_.time_request_period);
    rkp_time_req_t q{};
    const int64_t real = realtime_ns();
    q.t1 = static_cast<uint64_t>(real + int64_t{tai_minus_utc_} * kSecond);
    uint8_t buf[RKP_PAYLOAD_MAX];
    const int n = rkp_time_req_encode(&q, buf, sizeof buf);
    if (n > 0 && send(RKP_ID_TIME_REQ, buf, static_cast<size_t>(n))) {
      req_id_ = q.t1;
      req_t1_ = monotonic_ns();
      flush();
    }
  }
}

void BoardLink::run()
{
  int64_t retry_at = 0;
  uint8_t buf[4096];
  bool opened_before = false;
  while (!stop_) {
    int64_t now = monotonic_ns();
    if (fd_ < 0 && now >= retry_at) {
      retry_at = now + to_ns(opt_.retry_period);
      std::string why;
      if (open_device(why)) {
        if (opened_before) {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.reconnects++;
        }
        opened_before = true;
        last_good_ = now;
        next_time_req_ = now;
        rkp_get_t get{};
        get.type = RKP_ID_INFO;
        const int n = rkp_get_encode(&get, buf, sizeof buf);
        send(RKP_ID_GET, buf, static_cast<size_t>(n));
      } else {
        set_connected(false, why);
      }
    }
    pollfd p[2] = {{wake_fd_, POLLIN, 0}, {fd_, POLLIN, 0}};
    if (fd_ >= 0) {
      service_timers(now);
      flush();
      std::lock_guard<std::mutex> lock(mutex_);
      if (!tx_.empty()) {
        p[1].events |= POLLOUT;
      }
    }
    if (::poll(p, fd_ >= 0 ? 2 : 1, 20) < 0 && errno != EINTR) {
      break;
    }
    const HostNow at{monotonic_ns(), realtime_ns()};
    if (p[0].revents & POLLIN) {
      uint64_t n;
      if (::read(wake_fd_, &n, sizeof n) < 0) {
        // Another wake up has emptied it.
      }
    }
    if (fd_ < 0) {
      continue;
    }
    if (p[1].revents & (POLLIN | POLLHUP | POLLERR | POLLNVAL)) {
      const ssize_t n = ::read(fd_, buf, sizeof buf);
      if (n > 0) {
        on_bytes(buf, static_cast<size_t>(n), at);
      } else if (n == 0 || (errno != EAGAIN && errno != EINTR)) {
        close_device(opt_.device + ": " + (n == 0 ? "closed" : strerror(errno)));
        retry_at = at.mono + to_ns(opt_.retry_period);
        continue;
      }
    }
    now = at.mono;
    if (now - last_good_ > to_ns(opt_.silence_timeout)) {
      set_connected(false, "no frames");
    }
    if (now - last_good_ > to_ns(opt_.reopen_after)) {
      close_device("no frames");
      retry_at = now;
    }
  }
  if (fd_ >= 0) {
    flush();
    tcdrain(fd_);
    close_device("stopped");
  }
}

}  // namespace rk1_hw
