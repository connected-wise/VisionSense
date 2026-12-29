// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <optional>
#include <string>

namespace rk1_camera
{

struct Clocks
{
  int64_t mono = 0;
  int64_t real = 0;
  int64_t tsc = 0;         // system counter of the processor in ns, 0 where user programs cannot read it
};
// All clocks at one moment. The best of a few tries counts.
Clocks read_clocks();

// Clock of the time in a V4L2 buffer.
enum class BufferClock {kMonotonic, kTsc, kRealtime, kArrival};
const char * clock_name(BufferClock c);
std::optional<BufferClock> clock_from_name(const std::string & name);

// Time of the buffer as host time (UTC). arrival is the moment the frame was read, arrival_delay the time a frame needs until then.
int64_t to_realtime(int64_t buffer_time, BufferClock clock, const Clocks & arrival, int64_t arrival_delay);

// Finds out which clock the driver uses. vi5_fops.c of the Tegra capture driver hands out the start of frame time of the
// capture hardware but announces CLOCK_MONOTONIC. Which one it is was never seen on a module, so the data has to show it:
// a frame is always a little older than the moment it is read.
class ClockFinder
{
public:
  explicit ClockFinder(int64_t oldest = 200000000, int frames = 10) : oldest_(oldest), frames_(frames) {}
  void add(int64_t buffer_time, const Clocks & arrival);
  bool done() const {return seen_ >= frames_;}
  // Empty if no clock fits or if two different clocks fit.
  std::optional<BufferClock> result() const;
  std::string report() const;

private:
  int64_t oldest_;
  int frames_, seen_ = 0;
  bool fits_[3] = {true, true, true};
  int64_t last_[3] = {0, 0, 0};
};

}  // namespace rk1_camera
