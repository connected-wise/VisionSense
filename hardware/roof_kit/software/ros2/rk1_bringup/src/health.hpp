// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

namespace rk1_bringup
{

// Time of the header from the raw bytes of a message whose first field is std_msgs/Header. Saves the decoding of large messages.
std::optional<int64_t> header_time(const uint8_t * data, size_t size);

struct WatchRule
{
  double rate = 1.0;          // expected messages per second
  double max_age = 0.0;       // s from the stamp to the arrival, 0: not checked
  bool required = true;       // a fault of this topic is a fault of the kit
};

struct WatchResult
{
  int level = 0;              // 0 OK, 1 WARN, 2 ERROR
  std::string message;
  double rate = 0.0, age = std::nan(""), silence = std::nan("");
};

// Rate, age and silence of one topic. Times in s, from any clock that does not jump.
class TopicWatch
{
public:
  explicit TopicWatch(const WatchRule & rule = {}) : rule_(rule) {}
  void message(double now, std::optional<double> age);
  WatchResult check(double now);
  uint64_t count() const {return count_;}
  const WatchRule & rule() const {return rule_;}

private:
  double window() const {return std::max(2.0, 5.0 / rule_.rate);}
  WatchRule rule_;
  std::deque<double> times_;
  uint64_t count_ = 0;
  double first_ = 0.0, last_ = 0.0, age_ = std::nan(""), worst_age_ = std::nan("");
};

}  // namespace rk1_bringup
