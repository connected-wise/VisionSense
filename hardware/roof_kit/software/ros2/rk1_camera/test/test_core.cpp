// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <random>
#include <vector>

#include "rk1_camera/camera_model.hpp"
#include "rk1_camera/clocks.hpp"
#include "rk1_camera/image_ops.hpp"
#include "rk1_camera/trigger_matcher.hpp"

using namespace rk1_camera;   // NOLINT
constexpr int64_t kMs = 1000000, kS = 1000 * kMs;

static FrameFormat format(PixelFormat p, uint32_t w, uint32_t h, uint32_t extra = 0)
{
  FrameFormat f;
  f.pixel = p;
  f.width = w;
  f.height = h;
  f.stride = f.line_bytes() + extra;
  return f;
}

// The same rule in floating point, pixel by pixel.
static std::vector<uint8_t> reference(const std::vector<uint8_t> & d, const FrameFormat & f)
{
  std::vector<uint8_t> out;
  for (uint32_t y = 0; y < f.height; y += 2) {
    for (uint32_t x = 0; x < f.width; x += 2) {
      double l = 0, u = 0, v = 0;
      for (uint32_t j = 0; j < 2; j++) {
        const uint8_t * line = &d[size_t{f.stride} * (y + j)];
        if (f.pixel == PixelFormat::kUyvy) {
          l += (line[2 * x + 1] + line[2 * x + 3]) / 4.0;
          u += line[2 * x] / 2.0;
          v += line[2 * x + 2] / 2.0;
        } else {
          l += (line[x] + line[x + 1]) / 4.0;
        }
      }
      if (f.pixel == PixelFormat::kNv12) {
        const uint8_t * c = &d[size_t{f.stride} * (f.height + y / 2)];
        u = c[x];
        v = c[x + 1];
      }
      const double yy = 1.164383 * (l - 16);
      for (const double c : {yy + 1.596027 * (v - 128), yy - 0.391762 * (u - 128) - 0.812968 * (v - 128), yy + 2.017232 * (u - 128)}) {
        out.push_back(static_cast<uint8_t>(std::min(255.0, std::max(0.0, c)) + 0.5));
      }
    }
  }
  return out;
}

TEST(ImageOps, HalfSizeMatchesTheFloatingPointRule)
{
  std::mt19937 rng(1);
  for (const auto p : {PixelFormat::kUyvy, PixelFormat::kNv12}) {
    const auto f = format(p, 130, 34, 62);    // lines with padding
    std::vector<uint8_t> d(f.size());
    for (auto & b : d) {
      b = static_cast<uint8_t>(rng());
    }
    std::vector<uint8_t> out(3 * 65 * 17);
    half_size_rgb(d.data(), f, out.data());
    const auto want = reference(d, f);
    ASSERT_EQ(want.size(), out.size());
    for (size_t i = 0; i < out.size(); i++) {
      ASSERT_NEAR(out[i], want[i], 1) << i;
    }
  }
}

TEST(ImageOps, Speed)
{
  const auto f = format(PixelFormat::kUyvy, 1920, 1536);
  std::vector<uint8_t> d(f.size(), 100), out(960 * 768 * 3);
  const auto t = std::chrono::steady_clock::now();
  for (int i = 0; i < 30; i++) {
    half_size_rgb(d.data(), f, out.data());
  }
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count() / 30;
  printf("half size of one 1920x1536 frame: %.2f ms on this machine\n", ms);
  EXPECT_LT(ms, 33.0);
}

TEST(CameraModel, HalfSize)
{
  sensor_msgs::msg::CameraInfo i;
  i.width = 1920;
  i.height = 1536;
  i.k = {932.3, 0, 959.5, 0, 932.3, 767.5, 0, 0, 1};
  i.p = {900, 0, 959.5, 0, 0, 900, 767.5, 0, 0, 0, 1, 0};
  const auto h = half_size(i);
  EXPECT_EQ(h.width, 960u);
  EXPECT_DOUBLE_EQ(h.k[0], 466.15);
  EXPECT_DOUBLE_EQ(h.k[2], 479.5);       // the middle stays the middle
  EXPECT_DOUBLE_EQ(h.k[5], 383.5);
  EXPECT_DOUBLE_EQ(h.k[8], 1.0);
  EXPECT_DOUBLE_EQ(h.p[0], 450);
  EXPECT_DOUBLE_EQ(h.p[6], 383.5);
  EXPECT_DOUBLE_EQ(h.p[10], 1.0);
  EXPECT_EQ(half_size(sensor_msgs::msg::CameraInfo{}).k[2], 0.0);   // not calibrated stays not calibrated
}

TEST(Matcher, TakesTheNearestEdgeOnce)
{
  TriggerMatcher m(5 * kMs);
  for (uint32_t i = 0; i < 5; i++) {
    m.add({i, 100 * kS + i * 33333333, true});
  }
  Trigger t{};
  EXPECT_EQ(m.match(100 * kS + 2 * 33333333 + 3 * kMs, t), TriggerMatcher::Result::kMatched);
  EXPECT_EQ(t.frame, 2u);
  EXPECT_EQ(m.match(100 * kS + 2 * 33333333 + 3 * kMs, t), TriggerMatcher::Result::kNone);     // given out already
  EXPECT_EQ(m.match(100 * kS + 3 * 33333333 + 10 * kMs, t), TriggerMatcher::Result::kNone);    // too far from both neighbours
  EXPECT_EQ(m.match(100 * kS + 5 * 33333333, t), TriggerMatcher::Result::kNotYet);
  m.add({5, 100 * kS + 5 * 33333333, true});
  EXPECT_EQ(m.match(100 * kS + 5 * 33333333, t), TriggerMatcher::Result::kMatched);
}

TEST(Matcher, DistanceToTheNearestEdge)
{
  TriggerMatcher m;
  EXPECT_FALSE(m.distance(100 * kS));
  m.add({1, 100 * kS, true});
  m.add({2, 100 * kS + 33 * kMs, true});
  EXPECT_EQ(m.distance(100 * kS + 41 * kMs), 8 * kMs);
  EXPECT_EQ(m.distance(100 * kS + 25 * kMs), -8 * kMs);
}

TEST(Matcher, NewStartOfTheTrigger)
{
  TriggerMatcher m;
  m.add({500, 100 * kS, true});
  m.add({1, 101 * kS, true});             // the count begins again
  Trigger t{};
  EXPECT_EQ(m.match(100 * kS, t), TriggerMatcher::Result::kNone);
  EXPECT_EQ(m.match(101 * kS, t), TriggerMatcher::Result::kMatched);
  EXPECT_EQ(t.frame, 1u);
}

TEST(Sequence, TellsTheKindsOfLossApart)
{
  SequenceCheck s;
  FrameCounters c;
  const auto frame = [&](uint32_t trigger, uint32_t sequence) {
      s.captured(sequence, c);
      s.matched(trigger, sequence, c);
    };
  frame(10, 0);
  frame(11, 1);
  frame(13, 3);                           // the driver has lost number 2
  EXPECT_EQ(c.lost_capture, 1u);
  EXPECT_EQ(c.lost_trigger, 0u);
  frame(15, 4);                           // the camera has missed edge 14
  EXPECT_EQ(c.lost_capture, 1u);
  EXPECT_EQ(c.lost_trigger, 1u);
  frame(16, 7);                           // two frames too many
  EXPECT_EQ(c.lost_capture, 3u);
  EXPECT_EQ(c.order_errors, 1u);
  frame(17, 0);                           // capture was started again
  EXPECT_EQ(c.lost_capture, 3u);
  EXPECT_EQ(c.lost_trigger, 1u);
  frame(18, 1);
  EXPECT_EQ(c.lost_trigger, 1u);
  EXPECT_EQ(c.order_errors, 1u);
}

TEST(Clocks, FinderNamesTheRightClock)
{
  const Clocks now{1000 * kS, 1798000000 * kS, 5000 * kS};
  const auto find = [&](int64_t base) {
      ClockFinder f(200 * kMs, 3);
      for (int i = 0; i < 3; i++) {
        const int64_t dt = i * 33 * kMs;
        f.add(base + dt, {now.mono + dt + 36 * kMs, now.real + dt + 36 * kMs, now.tsc + dt + 36 * kMs});
      }
      EXPECT_TRUE(f.done());
      return f.result();
    };
  EXPECT_EQ(find(now.mono), BufferClock::kMonotonic);
  EXPECT_EQ(find(now.tsc), BufferClock::kTsc);
  EXPECT_EQ(find(now.real), BufferClock::kRealtime);
  EXPECT_EQ(find(12345), std::nullopt);
  // The counter runs 50 ms beside the monotonic clock: both fit, so nobody can tell.
  ClockFinder f(200 * kMs, 1);
  f.add(1000 * kS, {1000 * kS + 36 * kMs, now.real, 1000 * kS + 86 * kMs});
  EXPECT_EQ(f.result(), std::nullopt);
}

TEST(Clocks, ToHostTime)
{
  const Clocks now{1000 * kS, 1798000000 * kS, 5000 * kS};
  const int64_t want = now.real - 36 * kMs;
  EXPECT_EQ(to_realtime(now.mono - 36 * kMs, BufferClock::kMonotonic, now, 0), want);
  EXPECT_EQ(to_realtime(now.tsc - 36 * kMs, BufferClock::kTsc, now, 0), want);
  EXPECT_EQ(to_realtime(now.real - 36 * kMs, BufferClock::kRealtime, now, 0), want);
  EXPECT_EQ(to_realtime(0, BufferClock::kArrival, now, 36 * kMs), want);
  const Clocks c = read_clocks();
  EXPECT_GT(c.mono, 0);
  EXPECT_GT(c.real, 1700000000 * kS);
}

TEST(SimSource, KeepsTheTriggerTimes)
{
  SimOptions o;
  o.latency = 0.01;
  o.drop_every = 5;
  auto s = make_sim_source(o);
  auto f = format(PixelFormat::kUyvy, 128, 32);
  ASSERT_EQ(s->open(f), "");
  Frame fr;
  uint32_t last = 0;
  int n = 0, gaps = 0;
  for (int i = 0; i < 40 && n < 12; i++) {
    if (s->wait(fr, 100) != FrameSource::Result::kFrame) {
      continue;
    }
    const Clocks c = read_clocks();
    const int64_t t = to_realtime(fr.buffer_time, BufferClock::kMonotonic, c, 0);
    const double edge = static_cast<double>(t % kS) * 30 / 1e9;
    EXPECT_NEAR(edge, std::round(edge), 0.001);
    EXPECT_GE(c.real - t, 10 * kMs - 100000);
    gaps += n && fr.sequence != last + 1;
    last = fr.sequence;
    n++;
  }
  EXPECT_EQ(n, 12);
  EXPECT_GE(gaps, 2);
}

TEST(SimSource, SlowReaderLosesFramesInsteadOfTime)
{
  SimOptions o;
  o.rate = 200.0;
  o.latency = 0.0;
  auto s = make_sim_source(o);
  auto f = format(PixelFormat::kUyvy, 128, 32);
  ASSERT_EQ(s->open(f), "");
  Frame a, b;
  ASSERT_EQ(s->wait(a, 1000), FrameSource::Result::kFrame);
  const uint32_t first = a.sequence;
  const int64_t time = a.buffer_time;
  usleep(300000);
  ASSERT_EQ(s->wait(b, 1000), FrameSource::Result::kFrame);
  EXPECT_LT(read_clocks().mono - b.buffer_time, 60 * kMs);
  EXPECT_GT(b.sequence, first + 40);
  // The number still belongs to the time.
  EXPECT_NEAR(static_cast<double>(b.buffer_time - time) / (5.0 * kMs), b.sequence - first, 0.1);
}

TEST(SimSource, FileWithRawFrames)
{
  const std::string path = ::testing::TempDir() + "rk1_frames.raw";
  auto f = format(PixelFormat::kNv12, 64, 16);
  std::vector<char> d(2 * f.size());
  std::fill(d.begin(), d.begin() + static_cast<std::ptrdiff_t>(f.size()), 'a');
  std::fill(d.begin() + static_cast<std::ptrdiff_t>(f.size()), d.end(), 'b');
  std::ofstream(path, std::ios::binary).write(d.data(), static_cast<std::streamsize>(d.size()));
  SimOptions o;
  o.file = path;
  o.latency = 0;
  auto s = make_sim_source(o);
  ASSERT_EQ(s->open(f), "");
  Frame a, b;
  ASSERT_EQ(s->wait(a, 1000), FrameSource::Result::kFrame);
  const uint8_t first = a.data[0];
  ASSERT_EQ(s->wait(b, 1000), FrameSource::Result::kFrame);
  EXPECT_NE(first, b.data[0]);
  f.width = 66;
  EXPECT_NE(s->open(f), "");
  std::remove(path.c_str());
}
