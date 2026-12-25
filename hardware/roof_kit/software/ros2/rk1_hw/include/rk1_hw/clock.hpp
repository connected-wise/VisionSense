// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <deque>
#include <optional>

namespace rk1_hw
{

int64_t monotonic_ns();
int64_t realtime_ns();

// Offset between the clock of a board and the monotonic clock of the host, from question and answer pairs.
// The pair with the shortest round trip in the window wins, because delay on the serial line is always added, never taken away.
class ClockOffset
{
public:
  struct Estimate
  {
    int64_t offset_ns;  // board minus host
    int64_t error_ns;   // half of the round trip
    bool tai;           // the board clock is TAI, else time since the start of the board
  };

  explicit ClockOffset(size_t window = 8) : window_(window) {}
  void reset() {samples_.clear();}
  // t1 and t4 host monotonic, t2 and t3 board. False if the four times make no sense.
  bool add(int64_t t1, int64_t t2, int64_t t3, int64_t t4, bool tai);
  std::optional<Estimate> best() const;

private:
  struct Sample {int64_t offset, delay; bool tai;};
  size_t window_;
  std::deque<Sample> samples_;
};

struct HostNow {int64_t mono, real;};

enum class StampSource {kGnss, kHostClock, kArrival};

struct Stamp
{
  int64_t utc_ns;
  StampSource source;
};

// Time stamping rule of the kit:
// 1. The header time is TAI (locked or holdover): stamp = TAI - leap offset. The host clock plays no part.
// 2. The header time is the uptime of the board: stamp = uptime moved to the host clock with ClockOffset.
// 3. No offset yet: stamp = arrival.
// With prefer_host rule 2 is also used for TAI times. That is for a bench where the host clock is not on GNSS time.
Stamp make_stamp(
  uint64_t board_time, bool board_time_is_tai, int tai_minus_utc, const std::optional<ClockOffset::Estimate> & offset,
  HostNow now, bool prefer_host = false);

}  // namespace rk1_hw
