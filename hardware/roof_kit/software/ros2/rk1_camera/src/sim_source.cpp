// SPDX-License-Identifier: Apache-2.0
// Frames without a camera: moving colour bars or raw frames from a file.
#include <time.h>

#include <algorithm>
#include <array>
#include <fstream>
#include <utility>
#include <vector>

#include "rk1_camera/clocks.hpp"
#include "rk1_camera/frame_source.hpp"

namespace rk1_camera
{

namespace
{

// Colour bars of 75 %, BT.601: Y, U, V.
constexpr std::array<std::array<uint8_t, 3>, 8> kBars{{
  {180, 128, 128}, {162, 44, 142}, {131, 156, 44}, {112, 72, 58}, {84, 184, 198}, {65, 100, 212}, {35, 212, 114}, {16, 128, 128}}};

class SimSource : public FrameSource
{
public:
  explicit SimSource(SimOptions o)
  : opt_(std::move(o)) {}

  std::string open(FrameFormat & format) override
  {
    format.stride = format.line_bytes();
    format_ = format;
    if (opt_.rate <= 0.0 || format.width % 2 || format.height % 2) {
      return error_ = "bad format or rate of the simulated camera";
    }
    if (!opt_.file.empty()) {
      std::ifstream f(opt_.file, std::ios::binary);
      data_.assign(std::istreambuf_iterator<char>(f), {});
      if (data_.empty() || data_.size() % format.size() != 0) {
        return error_ = opt_.file + " does not hold whole frames of this format";
      }
      images_ = data_.size() / format.size();
    } else {
      images_ = 1;
      data_.resize(format.size());
      draw();
    }
    const int64_t now = read_clocks().real;
    count_ = static_cast<int64_t>(static_cast<double>(now % kSecond) * 1e-9 * opt_.rate) + 2;
    second_ = now / kSecond;
    sequence_ = 0;
    number_ = 0;
    error_.clear();
    open_ = true;
    return "";
  }
  void close() override {open_ = false;}

  Result wait(Frame & frame, int timeout_ms) override
  {
    if (!open_) {
      error_ = "simulated camera is not open";
      return Result::kError;
    }
    const Clocks c = read_clocks();
    // A real driver has a few buffers and loses the frames after that. Without this the lag of a slow reader has no limit.
    const auto lag = static_cast<int64_t>(static_cast<double>(c.real - start_of(count_) - ns(opt_.latency)) * 1e-9 * opt_.rate);
    if (lag > kBuffers) {
      count_ += lag - 1;
      number_ += lag - 1;
      sequence_ += static_cast<uint32_t>(lag - 1);
    }
    const int64_t start = start_of(count_);
    const int64_t ready = start + ns(opt_.latency);
    if (c.real + int64_t{timeout_ms} * 1000000 < ready) {
      sleep_ns(int64_t{timeout_ms} * 1000000);
      return Result::kTimeout;
    }
    sleep_ns(ready - c.real);
    count_++;
    number_++;
    const auto every = [this](int n) {return n > 0 && number_ % n == 0;};
    if (every(opt_.miss_every)) {
      return Result::kTimeout;
    }
    frame.sequence = sequence_++;
    if (every(opt_.drop_every)) {
      return Result::kTimeout;
    }
    if (opt_.file.empty()) {
      mark(static_cast<uint32_t>(number_));
    }
    frame.data = data_.data() + (static_cast<size_t>(number_) % images_) * format_.size();
    frame.size = format_.size();
    frame.buffer_time = start - (c.real - c.mono);
    frame.damaged = every(opt_.damage_every);
    frame.exposure = 0.01f;
    frame.gain = 1.0f;
    return Result::kFrame;
  }
  void release(const Frame &) override {}
  std::string error() const override {return error_;}

private:
  static constexpr int64_t kSecond = 1000000000;
  static constexpr int64_t kBuffers = 6;
  int64_t start_of(int64_t count) const
  {
    return second_ * kSecond + static_cast<int64_t>(static_cast<double>(count) * 1e9 / opt_.rate) + ns(opt_.sensor_delay);
  }
  static int64_t ns(double s) {return static_cast<int64_t>(s * 1e9);}
  static void sleep_ns(int64_t t)
  {
    if (t > 0) {
      const timespec s{static_cast<time_t>(t / kSecond), static_cast<long>(t % kSecond)};   // NOLINT
      nanosleep(&s, nullptr);
    }
  }
  void pixel_pair(uint32_t x, uint32_t y, uint8_t luma, uint8_t u, uint8_t v)
  {
    uint8_t * line = data_.data() + size_t{y} * format_.stride;
    if (format_.pixel == PixelFormat::kUyvy) {
      uint8_t * p = line + 2 * x;
      p[0] = u;
      p[1] = luma;
      p[2] = v;
      p[3] = luma;
    } else {
      line[x] = line[x + 1] = luma;
      uint8_t * c = data_.data() + size_t{format_.stride} * (format_.height + y / 2) + x;
      c[0] = u;
      c[1] = v;
    }
  }
  void draw()
  {
    for (uint32_t y = 0; y < format_.height; y++) {
      for (uint32_t x = 0; x < format_.width; x += 2) {
        const auto & b = kBars[std::min<uint32_t>(x * 8 / format_.width, 7)];
        pixel_pair(x, y, b[0], b[1], b[2]);
      }
    }
  }
  // The number of the frame as 32 black and white fields in the first 16 lines, so that a test can read it back.
  void mark(uint32_t n)
  {
    const uint32_t w = format_.width / 32 & ~1u;
    for (uint32_t y = 0; y < std::min(16u, format_.height); y++) {
      for (uint32_t x = 0; x < 32 * w; x += 2) {
        pixel_pair(x, y, (n >> (x / w)) & 1u ? 235 : 16, 128, 128);
      }
    }
  }

  SimOptions opt_;
  FrameFormat format_;
  std::vector<uint8_t> data_;
  size_t images_ = 1;
  int64_t second_ = 0, count_ = 0, number_ = 0;
  uint32_t sequence_ = 0;
  bool open_ = false;
  std::string error_;
};

}  // namespace

std::unique_ptr<FrameSource> make_sim_source(const SimOptions & options) {return std::make_unique<SimSource>(options);}

}  // namespace rk1_camera
