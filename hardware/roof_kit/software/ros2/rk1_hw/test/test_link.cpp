// SPDX-License-Identifier: Apache-2.0
// The link against a board on a pseudo terminal. The board side here uses the same C code, the launch tests use the Python code.
#include <gtest/gtest.h>

#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <map>
#include <thread>

#include "rk1_hw/board_link.hpp"

using rk1_hw::BoardLink;
using rk1_hw::HostNow;
using rk1_hw::monotonic_ns;

namespace
{

class FakeBoard
{
public:
  explicit FakeBoard(const std::string & link)
  : link_(link) {plug(); thread_ = std::thread([this] {run();});}
  ~FakeBoard() {stop_ = true; thread_.join(); unplug();}

  void plug()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    char name[64];
    ASSERT_EQ(openpty(&master_, &slave_, name, nullptr, nullptr), 0);
    termios t;
    tcgetattr(slave_, &t);
    cfmakeraw(&t);
    tcsetattr(slave_, TCSANOW, &t);
    fcntl(master_, F_SETFL, O_NONBLOCK);
    ::unlink(link_.c_str());
    ASSERT_EQ(symlink(name, link_.c_str()), 0);
  }
  void unplug()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ::unlink(link_.c_str());
    if (master_ >= 0) {
      ::close(slave_);
      ::close(master_);
    }
    master_ = slave_ = -1;
  }
  std::vector<uint8_t> frame(uint8_t type, const std::vector<uint8_t> & payload, uint16_t seq)
  {
    rkp_frame_t f{};
    f.type = type;
    f.seq = seq;
    f.time_ns = static_cast<uint64_t>(board_time());
    f.len = static_cast<uint8_t>(payload.size());
    std::copy(payload.begin(), payload.end(), f.payload);
    std::vector<uint8_t> w(RKP_WIRE_MAX);
    w.resize(static_cast<size_t>(rkp_frame_encode(&f, w.data(), w.size())));
    return w;
  }
  void raw(const std::vector<uint8_t> & w)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (master_ >= 0) {
      ASSERT_EQ(::write(master_, w.data(), w.size()), static_cast<ssize_t>(w.size()));
    }
  }
  void send(uint8_t type, const std::vector<uint8_t> & payload) {raw(frame(type, payload, seq_++));}
  void heartbeat() {send(RKP_ID_HEARTBEAT, std::vector<uint8_t>(28, 0));}
  int64_t board_time() const {return monotonic_ns() + offset;}

  int64_t offset = -3000000000;
  std::atomic<int> drop_acks{0};
  std::atomic<int> late_answers{0};     // so many TIME_REQ wait 24 ms before the board looks at them
  std::atomic<bool> beat{true}, answer_time{true};
  std::atomic<uint16_t> seq_{0};
  std::mutex seen_mutex;
  std::vector<rkp_frame_t> seen;

  size_t count(uint8_t type)
  {
    std::lock_guard<std::mutex> lock(seen_mutex);
    return static_cast<size_t>(std::count_if(seen.begin(), seen.end(), [&](const rkp_frame_t & f) {return f.type == type;}));
  }

private:
  void run()
  {
    rkp_rx_t rx;
    rkp_rx_init(&rx);
    int64_t next = 0;
    while (!stop_) {
      if (beat && monotonic_ns() > next) {
        next = monotonic_ns() + 100000000;
        heartbeat();
      }
      uint8_t buf[512];
      ssize_t n = -1;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (master_ >= 0) {
          n = ::read(master_, buf, sizeof buf);
        }
      }
      if (n <= 0) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
      }
      for (ssize_t i = 0; i < n; i++) {
        rkp_frame_t f;
        if (rkp_rx_byte(&rx, buf[i], &f) == 1) {
          answer(f);
        }
      }
    }
  }
  void answer(const rkp_frame_t & f)
  {
    {
      std::lock_guard<std::mutex> lock(seen_mutex);
      seen.push_back(f);
    }
    uint8_t out[RKP_PAYLOAD_MAX];
    rkp_msg_info_t info;
    if (f.type == RKP_ID_TIME_REQ) {
      if (!answer_time) {
        return;
      }
      rkp_time_req_t q{};
      rkp_time_req_decode(&q, f.payload, f.len);
      if (late_answers > 0) {
        late_answers--;
        std::this_thread::sleep_for(std::chrono::milliseconds(24));
      }
      const auto t = static_cast<uint64_t>(board_time());
      const rkp_time_resp_t r{q.t1, t, static_cast<uint64_t>(board_time())};
      const int n = rkp_time_resp_encode(&r, out, sizeof out);
      send(RKP_ID_TIME_RESP, {out, out + n});
    } else if (rkp_msg_info(f.type, &info) && info.ack) {
      if (drop_acks > 0) {
        drop_acks--;
        return;
      }
      const rkp_ack_t a{f.type, RKP_RESULT_OK, f.seq};
      const int n = rkp_ack_encode(&a, out, sizeof out);
      send(RKP_ID_ACK, {out, out + n});
    }
  }
  std::string link_;
  int master_ = -1, slave_ = -1;
  std::mutex mutex_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

class Link : public ::testing::Test
{
protected:
  Link()
  : path_("/tmp/rk1_test_link_" + std::to_string(getpid())), board_(path_) {}

  void open(double silence = 0.5, double reopen = 1.0, double period = 0.05)
  {
    BoardLink::Options o;
    o.device = path_;
    o.baud = 0;
    o.silence_timeout = silence;
    o.reopen_after = reopen;
    o.retry_period = 0.05;
    o.time_request_period = period;
    link_ = std::make_unique<BoardLink>(
      o, [this](const rkp_frame_t & f, HostNow) {
        std::lock_guard<std::mutex> lock(mutex_);
        frames_.push_back(f);
      },
      [this](bool on, const std::string & why) {
        std::lock_guard<std::mutex> lock(mutex_);
        states_.emplace_back(on, why);
      });
    link_->start();
  }
  template<typename F>
  bool wait(F f, double limit = 5.0)
  {
    for (const int64_t end = monotonic_ns() + static_cast<int64_t>(limit * 1e9); monotonic_ns() < end; ) {
      if (f()) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return f();
  }
  bool up() {return wait([this] {return link_->connected();});}
  size_t got(uint8_t type)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<size_t>(std::count_if(frames_.begin(), frames_.end(), [&](const rkp_frame_t & f) {return f.type == type;}));
  }
  int run_command()
  {
    std::atomic<int> result{99};
    const uint8_t mask[4] = {1, 2, 3, 4};
    link_->command(RKP_ID_FAULT_CLEAR, mask, 4, [&](int r) {result = r;});
    wait([&] {return result != 99;});
    return result;
  }

  std::string path_;
  FakeBoard board_;
  std::mutex mutex_;
  std::vector<rkp_frame_t> frames_;
  std::vector<std::pair<bool, std::string>> states_;
  std::unique_ptr<BoardLink> link_;
};

TEST_F(Link, AsksForInfoAndReadsFrames)
{
  open();
  ASSERT_TRUE(up());
  EXPECT_TRUE(wait([this] {return board_.count(RKP_ID_GET) == 1;}));
  EXPECT_TRUE(wait([this] {return got(RKP_ID_HEARTBEAT) >= 3;}));
  EXPECT_EQ(link_->stats().rx_damaged, 0u);
  EXPECT_EQ(link_->stats().rx_lost, 0u);
}

TEST_F(Link, CountsDamagedAndLostFrames)
{
  open();
  ASSERT_TRUE(up());
  board_.beat = board_.answer_time = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const size_t before = got(RKP_ID_LOG);
  for (int i = 0; i < 100; i++) {
    auto w = board_.frame(RKP_ID_LOG, {1, 'a', static_cast<uint8_t>(i)}, board_.seq_++);
    if (i % 10 == 3) {
      w[w.size() / 2] = w[w.size() / 2] == 0x55 ? 0x56 : 0x55;   // damaged on the line
    } else if (i % 10 == 7) {
      w.pop_back();                                              // the closing zero is missing, so two frames are gone
    } else if (i % 25 == 24) {
      continue;                                                  // never sent
    }
    board_.raw(w);
  }
  const size_t beats = got(RKP_ID_HEARTBEAT);
  board_.heartbeat();   // a gap shows with the next good frame
  ASSERT_TRUE(wait([&] {return got(RKP_ID_HEARTBEAT) > beats;}));
  // 10 are damaged, 10 are joined with the frame behind them, 4 are not sent.
  const auto s = link_->stats();
  const size_t good = got(RKP_ID_LOG) - before;
  EXPECT_EQ(s.rx_damaged, 20u);
  EXPECT_EQ(good, 100u - 10u - 20u - 4u);
  EXPECT_EQ(s.rx_lost, 100u - good);
}

TEST_F(Link, NoiseDoesNotStopTheLink)
{
  open();
  ASSERT_TRUE(up());
  std::vector<uint8_t> noise(3000);
  unsigned x = 1;
  for (auto & b : noise) {
    x = x * 1103515245u + 12345u;
    b = static_cast<uint8_t>(x >> 16);
  }
  board_.raw(noise);
  const size_t before = got(RKP_ID_HEARTBEAT);
  EXPECT_TRUE(wait([&] {return got(RKP_ID_HEARTBEAT) > before + 2;}));
  EXPECT_GT(link_->stats().rx_damaged, 0u);
}

TEST_F(Link, RepeatsACommandWithTheSameNumber)
{
  open();
  ASSERT_TRUE(up());
  EXPECT_EQ(run_command(), RKP_RESULT_OK);
  board_.drop_acks = 2;
  EXPECT_EQ(run_command(), RKP_RESULT_OK);
  EXPECT_EQ(link_->stats().commands_repeated, 2u);
  std::lock_guard<std::mutex> lock(board_.seen_mutex);
  std::map<uint16_t, int> numbers;
  for (const auto & f : board_.seen) {
    numbers[f.seq] += f.type == RKP_ID_FAULT_CLEAR;
  }
  int three = 0;
  for (const auto & n : numbers) {
    three += n.second == 3;
  }
  EXPECT_EQ(three, 1);
}

TEST_F(Link, GivesUpWithoutAnAnswer)
{
  open();
  ASSERT_TRUE(up());
  board_.drop_acks = 100;
  const int64_t t = monotonic_ns();
  EXPECT_EQ(run_command(), BoardLink::kNoAnswer);
  EXPECT_NEAR((monotonic_ns() - t) * 1e-9, 0.8, 0.15);
  EXPECT_EQ(board_.count(RKP_ID_FAULT_CLEAR), 4u);
}

TEST_F(Link, CommandWithoutBoardFailsAtOnce)
{
  board_.unplug();
  open();
  EXPECT_EQ(run_command(), BoardLink::kNotConnected);
}

TEST_F(Link, FindsTheClockOffset)
{
  open();
  ASSERT_TRUE(up());
  ASSERT_TRUE(wait([this] {return board_.count(RKP_ID_TIME_REQ) >= 12;}));
  const auto e = link_->clock_offset();
  ASSERT_TRUE(e);
  EXPECT_FALSE(e->tai);
  EXPECT_NEAR(e->offset_ns, board_.offset, 1000000);
  EXPECT_LE(std::llabs(e->offset_ns - board_.offset), e->error_ns + 1000);
}

// The camera drivers match an image to a trigger within 5 ms. Half of 24 ms is outside of that.
TEST_F(Link, OneLateAnswerDoesNotCostASecond)
{
  board_.late_answers = 1;
  open(0.5, 1.0, 1.0);
  ASSERT_TRUE(up());
  ASSERT_TRUE(wait([this] {return link_->clock_offset().has_value();}, 0.4));
  EXPECT_EQ(board_.late_answers, 0);
  EXPECT_NEAR(link_->clock_offset()->offset_ns, board_.offset, 2500000);
  // Eight answers, then one question per second again.
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  const size_t n = board_.count(RKP_ID_TIME_REQ);
  EXPECT_GE(n, 8u);
  EXPECT_LE(n, 10u);
}

TEST_F(Link, BoardWithoutAnswerIsNotFlooded)
{
  board_.answer_time = false;
  open(0.5, 1.0, 1.0);
  ASSERT_TRUE(up());
  std::this_thread::sleep_for(std::chrono::milliseconds(700));
  EXPECT_LE(board_.count(RKP_ID_TIME_REQ), 2u);
}

TEST_F(Link, ComesBackAfterTheDeviceWasGone)
{
  open();
  ASSERT_TRUE(up());
  ASSERT_EQ(run_command(), RKP_RESULT_OK);
  board_.unplug();
  ASSERT_TRUE(wait([this] {return !link_->connected();}));
  EXPECT_EQ(run_command(), BoardLink::kNotConnected);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  board_.plug();
  ASSERT_TRUE(up());
  EXPECT_EQ(run_command(), RKP_RESULT_OK);
  EXPECT_GE(link_->stats().reconnects, 1u);
  EXPECT_TRUE(wait([this] {return board_.count(RKP_ID_GET) == 2;}));   // asks again who is there
}

TEST_F(Link, SilentBoardCountsAsLost)
{
  open(0.3, 0.6);
  ASSERT_TRUE(up());
  board_.beat = board_.answer_time = false;
  ASSERT_TRUE(wait([this] {return !link_->connected();}));
  {
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_EQ(states_.back().second, "no frames");
  }
  EXPECT_TRUE(wait([this] {return link_->stats().reconnects >= 1;}));   // the device is opened again
  board_.beat = true;
  EXPECT_TRUE(up());
}

TEST_F(Link, SecondProgramOnTheSameDeviceIsRefused)
{
  open();
  ASSERT_TRUE(up());
  BoardLink::Options o;
  o.device = path_;
  o.baud = 0;
  std::string why;
  std::mutex m;
  BoardLink second(o, nullptr, [&](bool, const std::string & w) {
      std::lock_guard<std::mutex> lock(m);
      why = w;
    });
  second.start();
  EXPECT_TRUE(wait([&] {
      std::lock_guard<std::mutex> lock(m);
      return why.find("in use") != std::string::npos;
    }));
}

}  // namespace
