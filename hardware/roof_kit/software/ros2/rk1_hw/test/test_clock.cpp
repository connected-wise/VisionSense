// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "rk1_hw/clock.hpp"

using rk1_hw::ClockOffset;
using rk1_hw::HostNow;
using rk1_hw::StampSource;
using rk1_hw::TimeBase;
constexpr int64_t kS = 1000000000, kMs = 1000000, kUs = 1000;

TEST(ClockOffset, SymmetricDelayGivesExactOffset)
{
  ClockOffset c;
  const int64_t off = -5 * kS + 123;
  ASSERT_TRUE(c.add(100 * kMs, 100 * kMs + 300 * kUs + off, 101 * kMs + off, 101 * kMs + 300 * kUs, false));
  EXPECT_EQ(c.best()->offset_ns, off);
  EXPECT_EQ(c.best()->error_ns, 300 * kUs);
}

TEST(ClockOffset, ShortestRoundTripWins)
{
  ClockOffset c;
  const int64_t off = 7 * kS;
  int64_t t = kS;
  for (int i = 0; i < 6; i++, t += kS) {
    const int64_t late = i == 3 ? 100 * kUs : (400 + 90 * i) * kUs;   // the answer waits in a buffer
    ASSERT_TRUE(c.add(t, t + 100 * kUs + off, t + 110 * kUs + off, t + 110 * kUs + late, false));
  }
  EXPECT_NEAR(c.best()->offset_ns, off, 1);
}

TEST(ClockOffset, TaiValuesDoNotOverflow)
{
  ClockOffset c;
  const int64_t tai = 1800000000 * kS;
  ASSERT_TRUE(c.add(5 * kS, tai + 200 * kUs, tai + 210 * kUs, 5 * kS + 410 * kUs, true));
  EXPECT_EQ(c.best()->offset_ns, tai - 5 * kS);
  EXPECT_TRUE(c.best()->tai);
}

TEST(ClockOffset, StepOfTheBoardClockDropsOldSamples)
{
  ClockOffset c;
  ASSERT_TRUE(c.add(1 * kS, 1 * kS + 50 * kUs, 1 * kS + 60 * kUs, 1 * kS + 110 * kUs, false));
  // The board started again, and this round trip is worse than the old one.
  ASSERT_TRUE(c.add(9 * kS, 100 * kMs, 100 * kMs + 10 * kUs, 9 * kS + 2 * kMs, false));
  EXPECT_LT(c.best()->offset_ns, -8 * kS);
  // Another clock: uptime to TAI.
  ASSERT_TRUE(c.add(10 * kS, 1000 * kS, 1000 * kS + 10 * kUs, 10 * kS + 3 * kMs, true));
  EXPECT_TRUE(c.best()->tai);
}

TEST(ClockOffset, CoarseUntilTheWindowIsFull)
{
  ClockOffset c(4);
  const int64_t off = -3 * kS;
  int64_t t = kS;
  const auto late = [&](int64_t ms) {      // the question waits, so half of it is an error of the offset
      ASSERT_TRUE(c.add(t, t + ms * kMs + off, t + ms * kMs + off, t + ms * kMs, false));
      t += 20 * kMs;
    };
  late(66);
  EXPECT_FALSE(c.best());                  // 33 ms, one period of the camera
  late(4);
  ASSERT_TRUE(c.best());
  EXPECT_NEAR(c.best()->offset_ns, off, 2 * kMs);
  c.reset();
  for (int i = 0; i < 3; i++) {
    late(12);
    EXPECT_FALSE(c.best());
  }
  late(12);                                // a line that is always slow. Better than no time at all
  ASSERT_TRUE(c.best());
  EXPECT_EQ(c.best()->error_ns, 6 * kMs);
}

TEST(ClockOffset, RefusesImpossibleTimes)
{
  ClockOffset c;
  EXPECT_FALSE(c.add(10, 20, 15, 30, false));
  EXPECT_FALSE(c.add(10, 20, 90, 30, false));
  EXPECT_FALSE(c.best());
}

TEST(TimeBase, GnssOnlyWhileTheHostFollows)
{
  TimeBase b(kMs, 2 * kS);
  int64_t t = 100 * kS;
  EXPECT_FALSE(b.update(100 * kUs, 200 * kUs, t));
  EXPECT_FALSE(b.update(-100 * kUs, 200 * kUs, t += kS));
  EXPECT_TRUE(b.update(100 * kUs, 200 * kUs, t += kS));     // good for 2 s
  EXPECT_TRUE(b.update(1900 * kUs, 0, t += kS));            // between the two limits nothing changes
  EXPECT_FALSE(b.update(-2100 * kUs, 0, t += kS));
  EXPECT_FALSE(b.update(1900 * kUs, 0, t += 9 * kS));
  EXPECT_FALSE(b.update(0, 0, t += kS));                    // the 2 s start again
  EXPECT_FALSE(b.update(0, 0, t += kS));
  EXPECT_TRUE(b.update(0, 0, t += kS));
  EXPECT_FALSE(b.update(std::nullopt, 0, t += kS));
  EXPECT_FALSE(b.update(0, 0, t += kS));
}

TEST(TimeBase, OnePeriodOfTheCameraIsNeverAccepted)
{
  // Also with a round trip that is much longer than the difference.
  TimeBase b;
  for (int64_t t = 0; t < 60 * kS; t += kS) {
    EXPECT_FALSE(b.update(kS / 30, 100 * kMs, t));
  }
}

TEST(Stamp, RuleOrder)
{
  const HostNow now{50 * kS, 1700000000 * kS};
  const uint64_t tai = static_cast<uint64_t>(1700000036 * kS + 5);
  // GNSS time does not use the host clock.
  auto s = rk1_hw::make_stamp(tai, true, 37, std::nullopt, now);
  EXPECT_EQ(s.source, StampSource::kGnss);
  EXPECT_EQ(s.utc_ns, 1699999999 * kS + 5);
  // Uptime of the board needs the offset.
  const ClockOffset::Estimate up{-40 * kS, kMs, false};
  s = rk1_hw::make_stamp(9 * kS, false, 37, up, now);
  EXPECT_EQ(s.source, StampSource::kHostClock);
  EXPECT_EQ(s.utc_ns, now.real - kS);
  // An offset of the other clock is not used.
  const ClockOffset::Estimate other{-40 * kS, kMs, true};
  s = rk1_hw::make_stamp(9 * kS, false, 37, other, now);
  EXPECT_EQ(s.source, StampSource::kArrival);
  EXPECT_EQ(s.utc_ns, now.real);
  // The bench rule moves TAI times to the host clock too.
  const ClockOffset::Estimate t{static_cast<int64_t>(tai) - now.mono, kMs, true};
  s = rk1_hw::make_stamp(tai - 2000, true, 37, t, now, true);
  EXPECT_EQ(s.source, StampSource::kHostClock);
  EXPECT_EQ(s.utc_ns, now.real - 2000);
}
