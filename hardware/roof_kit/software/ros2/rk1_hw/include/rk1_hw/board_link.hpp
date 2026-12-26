// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

extern "C" {
#include "rk_link.h"
}
#include "rk1_hw/clock.hpp"

namespace rk1_hw
{

// Serial link to one board: frames, commands with answer and repeat, clock offset, reconnect.
// All handlers run on the thread of the link.
class BoardLink
{
public:
  static constexpr int kNoAnswer = -1;
  static constexpr int kNotConnected = -2;
  static const char * result_text(int result);

  struct Options
  {
    std::string device;
    unsigned baud = RKP_BAUD;            // 0 leaves the speed of the device alone and takes the time on the wire as zero
    double silence_timeout = 3.0;        // s without a good frame until the board counts as lost
    double reopen_after = 5.0;           // s without a good frame until the device is opened again
    double retry_period = 0.5;           // s between attempts to open the device
    double time_request_period = 1.0;    // s
    double time_request_quick = 0.02;    // s, until there are enough answers. One answer alone can be late by many ms
    unsigned command_repeats = 3;        // PROTOCOL.md: at most three times
    double command_timeout = 0.2;        // s until a repeat
    size_t tx_limit = 16384;             // bytes waiting. A frame that does not fit is dropped as a whole
  };
  struct Stats
  {
    uint64_t rx_frames = 0, rx_damaged = 0, rx_lost = 0, rx_other_version = 0, tx_frames = 0, tx_dropped = 0;
    uint32_t reconnects = 0, commands_repeated = 0, commands_failed = 0;
  };
  using FrameHandler = std::function<void (const rkp_frame_t &, HostNow)>;
  using StateHandler = std::function<void (bool connected, const std::string & why)>;
  using CommandHandler = std::function<void (int result)>;   // RKP_RESULT_x or kNoAnswer, kNotConnected

  BoardLink(Options options, FrameHandler on_frame, StateHandler on_state);
  ~BoardLink();
  void start();
  void stop();

  bool send(uint8_t type, const uint8_t * payload, size_t len);
  void command(uint8_t type, const uint8_t * payload, size_t len, CommandHandler done);
  bool connected() const {return connected_;}
  Stats stats() const;
  std::optional<ClockOffset::Estimate> clock_offset() const;
  // Leap offset for the host time in TIME_REQ. The estimate itself does not use it.
  void set_tai_minus_utc(int s) {tai_minus_utc_ = s;}
  // The board started again, its clock is a new one.
  void reset_clock();

private:
  struct Pending
  {
    uint16_t seq;
    uint8_t type;
    std::vector<uint8_t> wire;
    int64_t repeat_at;
    unsigned repeats;
    CommandHandler done;
  };

  void run();
  bool open_device(std::string & why);
  void close_device(const std::string & why);
  void on_bytes(const uint8_t * data, size_t n, HostNow now);
  void on_frame(const rkp_frame_t & f, HostNow now);
  void service_timers(int64_t now);
  void fail_pending(int result);
  void set_connected(bool on, const std::string & why);
  std::vector<uint8_t> encode(uint8_t type, const uint8_t * payload, size_t len, uint16_t & seq);
  bool queue(const std::vector<uint8_t> & wire);
  void flush();
  void wake();
  int64_t wire_time(size_t payload) const;

  Options opt_;
  FrameHandler frame_handler_;
  StateHandler state_handler_;
  std::thread thread_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> connected_{false};
  std::atomic<int> tai_minus_utc_{37};
  int fd_ = -1;
  int wake_fd_ = -1;
  rkp_rx_t rx_{};
  int64_t last_good_ = 0, next_time_req_ = 0;
  int64_t req_t1_ = 0;
  bool quick() const;
  uint64_t req_id_ = 0;
  std::string last_error_;

  mutable std::mutex mutex_;   // everything below
  std::vector<uint8_t> tx_;
  uint16_t seq_ = 0;
  std::vector<Pending> pending_;
  ClockOffset clock_;
  Stats stats_;
  uint64_t base_damaged_ = 0, base_lost_ = 0, base_version_ = 0;
};

}  // namespace rk1_hw
