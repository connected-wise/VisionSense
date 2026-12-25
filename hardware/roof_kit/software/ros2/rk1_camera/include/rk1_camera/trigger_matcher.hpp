// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <deque>
#include <optional>

namespace rk1_camera
{

struct Trigger
{
  uint32_t frame;
  int64_t time_ns;     // UTC
  bool measured;
  uint8_t time_base = 0;   // as in rk1_msgs/CameraTrigger
};

// Finds the trigger edge that belongs to a frame.
class TriggerMatcher
{
public:
  enum class Result {kMatched, kNotYet, kNone};
  explicit TriggerMatcher(int64_t window = 5000000, size_t keep = 30) : window_(window), keep_(keep) {}
  void add(const Trigger & t);
  // frame_time is the start of frame minus the delay of the sensor. Every edge is given out once.
  // kNotYet: the message of the edge may still be on its way.
  Result match(int64_t frame_time, Trigger & out);
  // Time from the nearest edge to the frame. For the report on a frame that found no edge.
  std::optional<int64_t> distance(int64_t frame_time) const;
  void clear() {triggers_.clear();}
  bool empty() const {return triggers_.empty();}

private:
  int64_t window_;
  size_t keep_;
  std::deque<Trigger> triggers_;
};

struct FrameCounters
{
  uint64_t published = 0, lost_capture = 0, lost_trigger = 0, damaged = 0, unmatched = 0, order_errors = 0;
};

// Compares the numbers of the capture driver with the numbers of the trigger.
class SequenceCheck
{
public:
  void captured(uint32_t sequence, FrameCounters & c);
  void matched(uint32_t trigger, uint32_t sequence, FrameCounters & c);
  void reset() {have_sequence_ = have_match_ = false;}

private:
  bool have_sequence_ = false, have_match_ = false;
  uint32_t last_sequence_ = 0, match_sequence_ = 0, match_trigger_ = 0;
};

}  // namespace rk1_camera
