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

  explicit ClockOffset(size_t window = 8, int64_t coarse = 2500000) : window_(window), coarse_(coarse) {}
  void reset() {samples_.clear();}
  // t1 and t4 host monotonic, t2 and t3 board. False if the four times make no sense.
  bool add(int64_t t1, int64_t t2, int64_t t3, int64_t t4, bool tai);
  // Until the window is full only a pair with an error below "coarse" counts. The first pair after a change of the board clock can be
  // late by one or two periods of the camera trigger, and then every image would silently get the wrong edge. 2.5 ms is half of the
  // window in which the camera nodes match.
  std::optional<Estimate> best() const;
  // False after a start, a step or a change of the board clock, until the window is full again.
  bool settled() const {return samples_.size() >= window_;}

private:
  struct Sample {int64_t offset, delay; bool tai;};
  size_t window_;
  int64_t coarse_;
  std::deque<Sample> samples_;
};

struct HostNow {int64_t mono, real;};

// Decides if GNSS times go out as they are.
// Every other sensor of the kit carries the time of the host clock: lidar and radars follow it over PTP, the cameras are stamped with it.
// So a GNSS time belongs to the same time base only while the host clock follows GNSS. After a late fix, or with no service that
// sets the host clock, the two differ. Then the times of RK-NAV are moved to the host clock, and everything still fits together.
class TimeBase
{
public:
  explicit TimeBase(int64_t limit = 1000000, int64_t settle = 2000000000)
  : limit_(limit), settle_(settle) {}
  void set_limit(int64_t limit) {limit_ = limit;}
  // Difference: host clock minus GNSS, nothing if unknown. Error: how wrong it can be. All in ns.
  // GNSS times are used after the difference was within the limit for the settle time, and until it is above twice the limit.
  bool update(const std::optional<int64_t> & difference, int64_t error, int64_t mono);
  bool gnss() const {return gnss_;}

private:
  int64_t limit_, settle_;
  bool gnss_ = false;
  std::optional<int64_t> good_since_;
};

enum class StampSource {kGnss, kHostClock, kArrival};

struct Stamp
{
  int64_t utc_ns;
  StampSource source;
};

// Time stamping rule of the kit:
// 1. The header time is TAI (locked or holdover) and the host clock follows GNSS: stamp = TAI - leap offset.
// 2. The header time is the uptime of the board, or the host clock does not follow GNSS (prefer_host): stamp = board time moved
//    to the host clock with ClockOffset.
// 3. No offset yet: stamp = arrival. That is not good enough to match an image to its trigger.
Stamp make_stamp(
  uint64_t board_time, bool board_time_is_tai, int tai_minus_utc, const std::optional<ClockOffset::Estimate> & offset,
  HostNow now, bool prefer_host = false);

}  // namespace rk1_hw
