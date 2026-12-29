// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include <cmath>

#include "rk1_hw/shutdown.hpp"

using rk1_hw::PowerMode;
using rk1_hw::ShutdownSequence;
using A = ShutdownSequence::Action;
using S = ShutdownSequence::Step;

static ShutdownSequence make() {return ShutdownSequence({15.0, 1.0, 20.0, 1.5});}

TEST(Shutdown, NormalOrder)
{
  auto s = make();
  ShutdownSequence::Inputs in;
  EXPECT_EQ(s.update(in, 0.0), A::kNone);
  in.recording = true;
  ASSERT_TRUE(s.begin(1, "ignition", 10.0));
  EXPECT_FALSE(s.begin(1, "again", 10.0));
  EXPECT_EQ(s.update(in, 10.0), A::kPublishRequest);
  EXPECT_NEAR(s.seconds_left(12.0), 13.0, 1e-9);
  EXPECT_EQ(s.update(in, 12.0), A::kNone);
  in.recording = false;
  EXPECT_EQ(s.update(in, 13.0), A::kStartSync);
  EXPECT_EQ(s.update(in, 14.0), A::kNone);
  in.sync_done = true;
  EXPECT_EQ(s.update(in, 15.0), A::kSendShutdown);
  EXPECT_EQ(s.update(in, 15.1), A::kNone);
  in.told = true;
  EXPECT_EQ(s.update(in, 15.2), A::kRunCommand);
  EXPECT_EQ(s.update(in, 15.3), A::kNone);
  EXPECT_EQ(s.step(), S::kDone);
}

TEST(Shutdown, NothingBlocksItForEver)
{
  auto s = make();
  ShutdownSequence::Inputs in;
  in.recording = true;                       // the recorder hangs, the disk hangs, the board is mute
  ASSERT_TRUE(s.begin(1, "", 0.0));
  A last = A::kNone;
  double t = 0.0;
  for (; t < 60.0 && last != A::kRunCommand; t += 0.1) {
    const A a = s.update(in, t);
    last = a == A::kNone ? last : a;
  }
  EXPECT_EQ(last, A::kRunCommand);
  EXPECT_LT(t, 15.0 + 20.0 + 1.5 + 0.5);     // below the 60 s of RK-PWR
}

TEST(Shutdown, Cancel)
{
  auto s = make();
  ShutdownSequence::Inputs in;
  EXPECT_TRUE(s.cancel().empty());
  s.begin(1, "", 0.0);
  s.update(in, 0.0);
  EXPECT_EQ(s.cancel(), std::vector<A>{A::kPublishCancel});
  EXPECT_FALSE(s.active());
  s.begin(1, "", 5.0);
  s.update(in, 5.0);
  s.update(in, 6.1);
  in.sync_done = true;
  EXPECT_EQ(s.update(in, 6.2), A::kSendShutdown);
  EXPECT_EQ(s.cancel(), (std::vector<A>{A::kSendCancel, A::kPublishCancel}));
  s.begin(1, "", 7.0);
  in.told = true;
  for (double t = 7.0; t < 10.0; t += 0.1) {
    s.update(in, t);
  }
  EXPECT_EQ(s.step(), S::kDone);
  EXPECT_TRUE(s.cancel().empty());           // too late
}

TEST(PowerModes, StrongestWithinTheLimit)
{
  const std::vector<PowerMode> modes{{70, 0}, {40, 2}, {90, 1}};
  PowerMode m;
  ASSERT_TRUE(rk1_hw::choose_power_mode(modes, 86.0, m));
  EXPECT_EQ(m.id, 0);
  ASSERT_TRUE(rk1_hw::choose_power_mode(modes, 30.0, m));
  EXPECT_EQ(m.id, 2);
  ASSERT_TRUE(rk1_hw::choose_power_mode(modes, std::nan(""), m));
  EXPECT_EQ(m.id, 1);
  EXPECT_FALSE(rk1_hw::choose_power_mode({}, 10.0, m));
}

TEST(Command, WordsStayWords)
{
  const auto w = rk1_hw::fill_command({"nvpmodel", "-m", "{mode}", "{watt}W"}, {{"mode", "2; reboot"}, {"watt", "40"}});
  EXPECT_EQ(w, (std::vector<std::string>{"nvpmodel", "-m", "2; reboot", "40W"}));
  EXPECT_EQ(rk1_hw::run_command({"true"}), 0);
  EXPECT_EQ(rk1_hw::run_command({"sh", "-c", "exit 7"}), 7);
  EXPECT_EQ(rk1_hw::run_command({"/does/not/exist"}), 127);
  EXPECT_EQ(rk1_hw::run_command({}), 127);
}
