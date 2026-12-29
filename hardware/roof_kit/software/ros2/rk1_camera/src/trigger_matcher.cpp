// SPDX-License-Identifier: Apache-2.0
#include "rk1_camera/trigger_matcher.hpp"

#include <cstdlib>

namespace rk1_camera
{

namespace
{
constexpr uint32_t kRestart = 10000;   // a larger step is a new start of the counter, not a gap
}

void TriggerMatcher::add(const Trigger & t)
{
  // The clock went back or the trigger was started again.
  if (!triggers_.empty() && (t.time_ns <= triggers_.back().time_ns || t.frame <= triggers_.back().frame)) {
    triggers_.clear();
  }
  triggers_.push_back(t);
  while (triggers_.size() > keep_) {
    triggers_.pop_front();
  }
}

TriggerMatcher::Result TriggerMatcher::match(int64_t frame_time, Trigger & out)
{
  size_t best = triggers_.size();
  for (size_t i = 0; i < triggers_.size(); i++) {
    const int64_t d = std::llabs(triggers_[i].time_ns - frame_time);
    if (d <= window_ && (best == triggers_.size() || d < std::llabs(triggers_[best].time_ns - frame_time))) {
      best = i;
    }
  }
  if (best < triggers_.size()) {
    out = triggers_[best];
    triggers_.erase(triggers_.begin(), triggers_.begin() + static_cast<std::ptrdiff_t>(best) + 1);
    return Result::kMatched;
  }
  if (triggers_.empty() || triggers_.back().time_ns < frame_time - window_) {
    return Result::kNotYet;
  }
  return Result::kNone;
}

std::optional<int64_t> TriggerMatcher::distance(int64_t frame_time) const
{
  std::optional<int64_t> best;
  for (const auto & t : triggers_) {
    const int64_t d = frame_time - t.time_ns;
    if (!best || std::llabs(d) < std::llabs(*best)) {
      best = d;
    }
  }
  return best;
}

void SequenceCheck::captured(uint32_t sequence, FrameCounters & c)
{
  const uint32_t step = sequence - last_sequence_;
  if (have_sequence_ && step > 1 && step < kRestart) {
    c.lost_capture += step - 1;
  } else if (have_sequence_ && step >= kRestart) {
    have_match_ = false;
  }
  last_sequence_ = sequence;
  have_sequence_ = true;
}

void SequenceCheck::matched(uint32_t trigger, uint32_t sequence, FrameCounters & c)
{
  const uint32_t edges = trigger - match_trigger_, frames = sequence - match_sequence_;
  if (have_match_ && edges < kRestart && frames < kRestart) {
    if (edges > frames) {
      c.lost_trigger += edges - frames;
    } else if (frames > edges) {
      c.order_errors++;    // more frames than edges: the camera runs on its own clock
    }
  }
  match_trigger_ = trigger;
  match_sequence_ = sequence;
  have_match_ = true;
}

}  // namespace rk1_camera
