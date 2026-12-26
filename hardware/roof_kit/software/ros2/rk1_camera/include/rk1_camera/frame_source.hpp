// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <cmath>
#include <memory>
#include <string>

namespace rk1_camera
{

enum class PixelFormat {kUyvy, kNv12};

struct FrameFormat
{
  PixelFormat pixel = PixelFormat::kUyvy;
  uint32_t width = 1920, height = 1536;
  uint32_t stride = 0;   // bytes per line, 0 until the source is open
  // Bytes of one frame with this stride. NV12 has its colour plane behind the last line.
  size_t size() const {return size_t{stride} * height * (pixel == PixelFormat::kNv12 ? 3 : 2) / 2;}
  uint32_t line_bytes() const {return pixel == PixelFormat::kNv12 ? width : 2 * width;}
};

struct Frame
{
  const uint8_t * data = nullptr;   // valid until release()
  size_t size = 0;
  uint32_t sequence = 0;
  int64_t buffer_time = 0;          // ns, start of frame, in the clock of the source
  bool damaged = false;
  float exposure = std::nanf("");   // s
  float gain = std::nanf("");
  uint32_t index = 0;               // for release()
};

class FrameSource
{
public:
  enum class Result {kFrame, kTimeout, kError};
  virtual ~FrameSource() = default;
  // Fills in the stride. Returns the error text, empty if it worked. Works again after close().
  virtual std::string open(FrameFormat & format) = 0;
  virtual void close() = 0;
  virtual Result wait(Frame & frame, int timeout_ms) = 0;
  virtual void release(const Frame & frame) = 0;
  virtual std::string error() const = 0;
};

// The few system calls of the V4L2 source, so that a test can play the driver.
class V4l2Calls
{
public:
  virtual ~V4l2Calls() = default;
  virtual int open(const char * path);
  virtual int close(int fd);
  virtual int ioctl(int fd, unsigned long request, void * arg);   // NOLINT
  virtual void * map(size_t length, int fd, int64_t offset);
  virtual void unmap(void * p, size_t length);
  // As poll() on one descriptor for reading.
  virtual int wait(int fd, int timeout_ms);
};

std::unique_ptr<FrameSource> make_v4l2_source(
  const std::string & device, unsigned buffers = 6, std::shared_ptr<V4l2Calls> calls = std::make_shared<V4l2Calls>());

struct SimOptions
{
  double rate = 30.0;
  double sensor_delay = 0.0;   // s from the trigger edge to the start of frame
  double latency = 0.036;      // s from the start of frame to the end of the readout
  int drop_every = 0;          // the capture side loses every n-th frame: a gap in the sequence
  int miss_every = 0;          // the camera misses every n-th edge: no gap in the sequence
  int damage_every = 0;        // marked as bad
  std::string file;            // raw frames one behind the other, repeated. Empty: moving colour bars
};
// Frames at fixed times of the host clock: every full second and the even parts of it, like the trigger of RK-NAV.
std::unique_ptr<FrameSource> make_sim_source(const SimOptions & options);

}  // namespace rk1_camera
