// SPDX-License-Identifier: Apache-2.0
#include "rk1_hw/clock.hpp"

#include <time.h>

namespace rk1_hw
{

static int64_t read_clock(clockid_t id)
{
  timespec t{};
  clock_gettime(id, &t);
  return int64_t{t.tv_sec} * 1000000000 + t.tv_nsec;
}

int64_t monotonic_ns() {return read_clock(CLOCK_MONOTONIC);}
int64_t realtime_ns() {return read_clock(CLOCK_REALTIME);}

bool ClockOffset::add(int64_t t1, int64_t t2, int64_t t3, int64_t t4, bool tai)
{
  const int64_t delay = (t4 - t1) - (t3 - t2);
  if (t4 < t1 || t3 < t2 || delay < 0) {
    return false;
  }
  if (!samples_.empty() && samples_.back().tai != tai) {
    samples_.clear();
  }
  const int64_t offset = (t2 - t1) + ((t3 - t4) - (t2 - t1)) / 2;
  // A step of the board clock, for example at the first lock to GNSS, makes all older samples wrong.
  if (!samples_.empty()) {
    const int64_t step = offset - samples_.back().offset;
    const int64_t noise = (delay + samples_.back().delay) / 2 + 1000000;
    if (step > noise || step < -noise) {
      samples_.clear();
    }
  }
  samples_.push_back({offset, delay, tai});
  while (samples_.size() > window_) {
    samples_.pop_front();
  }
  return true;
}

std::optional<ClockOffset::Estimate> ClockOffset::best() const
{
  if (samples_.empty()) {
    return std::nullopt;
  }
  const Sample * b = &samples_.front();
  for (const auto & s : samples_) {
    if (s.delay <= b->delay) {
      b = &s;
    }
  }
  if (!settled() && b->delay / 2 > coarse_) {
    return std::nullopt;
  }
  return Estimate{b->offset, b->delay / 2, b->tai};
}

bool TimeBase::update(const std::optional<int64_t> & difference, int64_t error, int64_t mono)
{
  if (!difference) {
    gnss_ = false;
    good_since_.reset();
    return gnss_;
  }
  const int64_t d = *difference < 0 ? -*difference : *difference;
  // A slow serial line must not widen the limit without end.
  const int64_t e = error < limit_ ? error : limit_;
  if (d > 2 * limit_ + e) {
    gnss_ = false;
  }
  if (d > limit_ + e) {
    good_since_.reset();
  } else if (!good_since_) {
    good_since_ = mono;
  } else if (mono - *good_since_ >= settle_) {
    gnss_ = true;
  }
  return gnss_;
}

Stamp make_stamp(
  uint64_t board_time, bool board_time_is_tai, int tai_minus_utc, const std::optional<ClockOffset::Estimate> & offset,
  HostNow now, bool prefer_host)
{
  if (board_time_is_tai && !prefer_host) {
    return {static_cast<int64_t>(board_time) - int64_t{tai_minus_utc} * 1000000000, StampSource::kGnss};
  }
  if (offset && offset->tai == board_time_is_tai) {
    return {static_cast<int64_t>(board_time) - offset->offset_ns + (now.real - now.mono), StampSource::kHostClock};
  }
  return {now.real, StampSource::kArrival};
}

}  // namespace rk1_hw
