// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <vector>

#include "health.hpp"

using namespace rk1_bringup;   // NOLINT

TEST(Header, BothByteOrders)
{
  const std::vector<uint8_t> little{0, 1, 0, 0, 0x04, 0x03, 0x02, 0x01, 0x15, 0xcd, 0x5b, 0x07};
  const std::vector<uint8_t> big{0, 0, 0, 0, 0x01, 0x02, 0x03, 0x04, 0x07, 0x5b, 0xcd, 0x15};
  const int64_t want = int64_t{0x01020304} * 1000000000 + 123456789;
  EXPECT_EQ(header_time(little.data(), 12), want);
  EXPECT_EQ(header_time(big.data(), 12), want);
  EXPECT_EQ(header_time(little.data(), 11), std::nullopt);
}

TEST(Watch, RateSilenceAndReturn)
{
  TopicWatch w({30.0, 0.1, true});
  EXPECT_EQ(w.check(0.0).level, 2);
  double t = 10.0;
  for (int i = 0; i < 300; i++, t += 1.0 / 30) {
    w.message(t, 0.03);
  }
  auto r = w.check(t);
  EXPECT_EQ(r.level, 0) << r.message;
  EXPECT_NEAR(r.rate, 30.0, 0.6);
  for (int i = 0; i < 100; i++, t += 1.0 / 20) {
    w.message(t, 0.03);
  }
  r = w.check(t);
  EXPECT_EQ(r.level, 1);
  EXPECT_NEAR(r.rate, 20.0, 0.6);
  r = w.check(t + 1.5);
  EXPECT_EQ(r.level, 2);
  EXPECT_NEAR(r.silence, 1.55, 0.01);
}

TEST(Watch, SlowTopicAndOptionalTopic)
{
  TopicWatch w({1.0, 0.0, false});
  EXPECT_EQ(w.check(0.0).level, 1);
  for (int i = 0; i < 10; i++) {
    w.message(i, std::nullopt);
    EXPECT_EQ(w.check(i + 0.5).level, 0) << i << w.check(i + 0.5).message;
  }
  EXPECT_EQ(w.check(10.9).level, 0);          // one message more or less is no fault
  EXPECT_EQ(w.check(11.9).message, "0.6 Hz instead of 1.0 Hz");
  EXPECT_EQ(w.check(12.1).message, "silent for 3.1 s");
  EXPECT_EQ(w.check(12.1).level, 1);          // not required, so never an error
}

TEST(Watch, AgeOfTheStamps)
{
  TopicWatch w({10.0, 0.2, true});
  double t = 0.0;
  const auto run = [&](double age) {
      for (int i = 0; i < 40; i++, t += 0.1) {
        w.message(t, i == 20 ? age : 0.05);     // one bad stamp between two checks is enough
      }
      return w.check(t - 0.05);
    };
  EXPECT_EQ(run(0.05).level, 0);
  EXPECT_EQ(run(0.5).message, "stamps are 500 ms old");
  EXPECT_EQ(run(-0.1).message, "stamps lie 100 ms in the future");
  EXPECT_EQ(run(-0.002).level, 0);
}
