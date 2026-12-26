// SPDX-License-Identifier: Apache-2.0
#include "rk1_camera/clocks.hpp"

#include <time.h>

#include <cstdlib>

namespace rk1_camera
{

namespace
{
int64_t read(clockid_t id)
{
  timespec t{};
  clock_gettime(id, &t);
  return int64_t{t.tv_sec} * 1000000000 + t.tv_nsec;
}

int64_t read_tsc()
{
#if defined(__aarch64__)
  uint64_t count, rate;
  __asm__ volatile ("isb; mrs %0, cntvct_el0" : "=r" (count));
  __asm__ volatile ("mrs %0, cntfrq_el0" : "=r" (rate));
  return static_cast<int64_t>(count / rate * 1000000000u + count % rate * 1000000000u / rate);
#else
  return 0;
#endif
}
}  // namespace

Clocks read_clocks()
{
  Clocks best;
  int64_t spread = INT64_MAX;
  for (int i = 0; i < 3; i++) {
    const int64_t a = read(CLOCK_MONOTONIC);
    const int64_t real = read(CLOCK_REALTIME), tsc = read_tsc();
    const int64_t b = read(CLOCK_MONOTONIC);
    if (b - a < spread) {
      spread = b - a;
      best = {a + (b - a) / 2, real, tsc};
    }
  }
  return best;
}

const char * clock_name(BufferClock c)
{
  switch (c) {
    case BufferClock::kMonotonic: return "monotonic";
    case BufferClock::kTsc: return "tsc";
    case BufferClock::kRealtime: return "realtime";
    case BufferClock::kArrival: return "arrival";
  }
  return "";
}

std::optional<BufferClock> clock_from_name(const std::string & name)
{
  for (const auto c : {BufferClock::kMonotonic, BufferClock::kTsc, BufferClock::kRealtime, BufferClock::kArrival}) {
    if (name == clock_name(c)) {
      return c;
    }
  }
  return std::nullopt;
}

int64_t to_realtime(int64_t buffer_time, BufferClock clock, const Clocks & arrival, int64_t arrival_delay)
{
  switch (clock) {
    case BufferClock::kMonotonic: return buffer_time + arrival.real - arrival.mono;
    case BufferClock::kTsc: return buffer_time + arrival.real - arrival.tsc;
    case BufferClock::kRealtime: return buffer_time;
    case BufferClock::kArrival: break;
  }
  return arrival.real - arrival_delay;
}

void ClockFinder::add(int64_t buffer_time, const Clocks & arrival)
{
  const int64_t now[3] = {arrival.mono, arrival.tsc, arrival.real};
  for (int i = 0; i < 3; i++) {
    last_[i] = now[i] - buffer_time;
    fits_[i] = fits_[i] && now[i] != 0 && last_[i] >= 0 && last_[i] <= oldest_;
  }
  seen_++;
}

std::optional<BufferClock> ClockFinder::result() const
{
  // Right after a start the counter and the monotonic clock can be equal. Then it does not matter which one is used.
  if (fits_[0] && fits_[1] && std::llabs(last_[0] - last_[1]) > 1000000) {
    return std::nullopt;
  }
  if (fits_[2]) {
    return fits_[0] || fits_[1] ? std::nullopt : std::optional<BufferClock>(BufferClock::kRealtime);
  }
  if (fits_[0]) {
    return BufferClock::kMonotonic;
  }
  return fits_[1] ? std::optional<BufferClock>(BufferClock::kTsc) : std::nullopt;
}

std::string ClockFinder::report() const
{
  return "age of the last frame in ms: monotonic " + std::to_string(last_[0] / 1000000) + ", tsc " + std::to_string(last_[1] / 1000000) +
         ", realtime " + std::to_string(last_[2] / 1000000);
}

}  // namespace rk1_camera
