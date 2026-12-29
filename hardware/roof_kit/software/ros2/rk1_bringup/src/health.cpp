// SPDX-License-Identifier: Apache-2.0
#include "health.hpp"

#include <cstdio>

namespace rk1_bringup
{

std::optional<int64_t> header_time(const uint8_t * d, size_t size)
{
  // CDR: 2 bytes of representation, 2 bytes of options, then int32 sec and uint32 nanosec.
  if (size < 12 || d[0] != 0) {
    return std::nullopt;
  }
  const bool little = d[1] & 1;
  uint32_t v[2] = {0, 0};
  for (int i = 0; i < 2; i++) {
    for (int k = 0; k < 4; k++) {
      v[i] |= uint32_t{d[4 + 4 * i + k]} << (little ? 8 * k : 24 - 8 * k);
    }
  }
  if (v[1] >= 1000000000u) {
    return std::nullopt;
  }
  return int64_t{static_cast<int32_t>(v[0])} * 1000000000 + v[1];
}

void TopicWatch::message(double now, std::optional<double> age)
{
  if (count_++ == 0) {
    first_ = now;
  }
  last_ = now;
  times_.push_back(now);
  if (age) {
    age_ = *age;
    if (std::isnan(worst_age_) || std::fabs(*age) > std::fabs(worst_age_)) {
      worst_age_ = *age;
    }
  }
}

WatchResult TopicWatch::check(double now)
{
  WatchResult r;
  if (count_ == 0) {
    r.level = rule_.required ? 2 : 1;
    r.message = "no message yet";
    return r;
  }
  while (!times_.empty() && times_.front() < now - window()) {
    times_.pop_front();
  }
  const double span = std::min(window(), std::max(now - first_, 1e-3));
  r.rate = static_cast<double>(times_.size()) / std::max(span, 1.0 / rule_.rate);
  r.age = age_;
  r.silence = now - last_;
  char text[120] = "";
  if (r.silence > std::max(1.0, 3.0 / rule_.rate)) {
    r.level = rule_.required ? 2 : 1;
    std::snprintf(text, sizeof text, "silent for %.1f s", r.silence);
  } else if (now - first_ > window() && static_cast<double>(times_.size() + 1) < 0.9 * rule_.rate * window()) {
    r.level = 1;
    std::snprintf(text, sizeof text, "%.1f Hz instead of %.1f Hz", r.rate, rule_.rate);
  } else if (rule_.max_age > 0.0 && worst_age_ > rule_.max_age) {
    r.level = 1;
    std::snprintf(text, sizeof text, "stamps are %.0f ms old", worst_age_ * 1e3);
  } else if (rule_.max_age > 0.0 && worst_age_ < -0.005) {
    r.level = 1;
    std::snprintf(text, sizeof text, "stamps lie %.0f ms in the future", -worst_age_ * 1e3);
  }
  r.message = text;
  worst_age_ = std::nan("");
  return r;
}

}  // namespace rk1_bringup
