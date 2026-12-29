// SPDX-License-Identifier: Apache-2.0
// Capture with memory mapped buffers. Written after the V4L2 documentation of the kernel (linux/videodev2.h). Never run on a camera.
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <utility>
#include <vector>

#include "rk1_camera/frame_source.hpp"

namespace rk1_camera
{

int V4l2Calls::open(const char * path) {return ::open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);}
int V4l2Calls::close(int fd) {return ::close(fd);}
int V4l2Calls::ioctl(int fd, unsigned long request, void * arg)   // NOLINT
{
  int r;
  do {
    r = ::ioctl(fd, request, arg);
  } while (r < 0 && errno == EINTR);
  return r;
}
void * V4l2Calls::map(size_t length, int fd, int64_t offset)
{
  return ::mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, offset);
}
void V4l2Calls::unmap(void * p, size_t length) {::munmap(p, length);}
int V4l2Calls::wait(int fd, int timeout_ms)
{
  pollfd p{fd, POLLIN, 0};
  const int r = ::poll(&p, 1, timeout_ms);
  if (r > 0 && !(p.revents & POLLIN)) {
    errno = EIO;    // POLLERR: the stream was stopped or the device is gone
    return -1;
  }
  return r;
}

namespace
{

class V4l2Source : public FrameSource
{
public:
  V4l2Source(std::string device, unsigned buffers, std::shared_ptr<V4l2Calls> calls)
  : device_(std::move(device)), wanted_(buffers), calls_(std::move(calls)) {}
  ~V4l2Source() override {close();}

  std::string open(FrameFormat & format) override
  {
    close();
    fd_ = calls_->open(device_.c_str());
    if (fd_ < 0) {
      return fail("open");
    }
    v4l2_capability cap{};
    if (calls_->ioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
      return fail("VIDIOC_QUERYCAP");
    }
    const uint32_t caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING)) {
      return fail_text("is no capture device with buffers");
    }
    v4l2_format f{};
    f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    f.fmt.pix.width = format.width;
    f.fmt.pix.height = format.height;
    f.fmt.pix.pixelformat = format.pixel == PixelFormat::kNv12 ? V4L2_PIX_FMT_NV12 : V4L2_PIX_FMT_UYVY;
    f.fmt.pix.field = V4L2_FIELD_NONE;
    const uint32_t want = f.fmt.pix.pixelformat;
    if (calls_->ioctl(fd_, VIDIOC_S_FMT, &f) < 0) {
      return fail("VIDIOC_S_FMT");
    }
    // The driver may change every value without an error.
    if (f.fmt.pix.width != format.width || f.fmt.pix.height != format.height || f.fmt.pix.pixelformat != want) {
      const uint32_t p = f.fmt.pix.pixelformat;
      return fail_text(
        "gives " + std::to_string(f.fmt.pix.width) + "x" + std::to_string(f.fmt.pix.height) + " " +
        std::string{static_cast<char>(p), static_cast<char>(p >> 8), static_cast<char>(p >> 16), static_cast<char>(p >> 24)} +
        " instead of the wanted format");
    }
    format.stride = f.fmt.pix.bytesperline ? f.fmt.pix.bytesperline : format.line_bytes();
    frame_size_ = format.size();
    if (format.stride < format.line_bytes()) {
      return fail_text("gives lines that are too short");
    }

    v4l2_requestbuffers rb{};
    rb.count = wanted_;
    rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rb.memory = V4L2_MEMORY_MMAP;
    if (calls_->ioctl(fd_, VIDIOC_REQBUFS, &rb) < 0) {
      return fail("VIDIOC_REQBUFS");
    }
    if (rb.count < 3) {
      return fail_text("has not enough buffers");
    }
    for (uint32_t i = 0; i < rb.count; i++) {
      v4l2_buffer b = buffer(i);
      if (calls_->ioctl(fd_, VIDIOC_QUERYBUF, &b) < 0) {
        return fail("VIDIOC_QUERYBUF");
      }
      if (b.length < frame_size_) {
        return fail_text("has buffers that are too small");
      }
      void * p = calls_->map(b.length, fd_, b.m.offset);
      if (p == MAP_FAILED) {
        return fail("mmap");
      }
      maps_.emplace_back(p, b.length);
      if (calls_->ioctl(fd_, VIDIOC_QBUF, &b) < 0) {
        return fail("VIDIOC_QBUF");
      }
    }
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (calls_->ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
      return fail("VIDIOC_STREAMON");
    }
    streaming_ = true;
    error_.clear();
    has_exposure_ = has_gain_ = true;
    return "";
  }

  void close() override
  {
    if (fd_ < 0) {
      return;
    }
    if (streaming_) {
      int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
      calls_->ioctl(fd_, VIDIOC_STREAMOFF, &type);
    }
    streaming_ = false;
    for (const auto & [p, n] : maps_) {
      calls_->unmap(p, n);
    }
    maps_.clear();
    calls_->close(fd_);
    fd_ = -1;
  }

  Result wait(Frame & frame, int timeout_ms) override
  {
    if (fd_ < 0) {
      error_ = device_ + " is not open";
      return Result::kError;
    }
    const int r = calls_->wait(fd_, timeout_ms);
    if (r == 0 || (r < 0 && errno == EINTR)) {
      return Result::kTimeout;
    }
    if (r < 0) {
      fail("poll");
      return Result::kError;
    }
    v4l2_buffer b = buffer(0);
    if (calls_->ioctl(fd_, VIDIOC_DQBUF, &b) < 0) {
      if (errno == EAGAIN) {
        return Result::kTimeout;
      }
      fail("VIDIOC_DQBUF");
      return Result::kError;
    }
    if (b.index >= maps_.size()) {
      error_ = device_ + " gives an unknown buffer";
      return Result::kError;
    }
    frame.data = static_cast<const uint8_t *>(maps_[b.index].first);
    frame.size = frame_size_;
    frame.index = b.index;
    frame.sequence = b.sequence;
    frame.buffer_time = int64_t{b.timestamp.tv_sec} * 1000000000 + int64_t{b.timestamp.tv_usec} * 1000;
    frame.damaged = (b.flags & V4L2_BUF_FLAG_ERROR) != 0 || (b.bytesused != 0 && b.bytesused < frame_size_);
    // 100 us units after the kernel documentation. The value is the setting now, not a measurement of this frame.
    int v;
    frame.exposure = control(V4L2_CID_EXPOSURE_ABSOLUTE, has_exposure_, v) ? static_cast<float>(v) * 1e-4f : std::nanf("");
    frame.gain = control(V4L2_CID_GAIN, has_gain_, v) ? static_cast<float>(v) : std::nanf("");
    return Result::kFrame;
  }

  void release(const Frame & frame) override
  {
    v4l2_buffer b = buffer(frame.index);
    if (fd_ >= 0 && calls_->ioctl(fd_, VIDIOC_QBUF, &b) < 0) {
      fail("VIDIOC_QBUF", false);
    }
  }

  std::string error() const override {return error_;}

private:
  static v4l2_buffer buffer(uint32_t index)
  {
    v4l2_buffer b{};
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    b.index = index;
    return b;
  }
  bool control(uint32_t id, bool & supported, int & value)
  {
    v4l2_control c{};
    c.id = id;
    supported = supported && calls_->ioctl(fd_, VIDIOC_G_CTRL, &c) == 0;
    value = c.value;
    return supported;
  }
  std::string fail(const std::string & call, bool shut = true)
  {
    return fail_text(call + ": " + strerror(errno), shut);
  }
  std::string fail_text(const std::string & text, bool shut = true)
  {
    error_ = device_ + " " + text;
    if (shut) {
      close();
    }
    return error_;
  }

  std::string device_, error_;
  unsigned wanted_;
  std::shared_ptr<V4l2Calls> calls_;
  int fd_ = -1;
  bool streaming_ = false, has_exposure_ = true, has_gain_ = true;
  size_t frame_size_ = 0;
  std::vector<std::pair<void *, size_t>> maps_;
};

}  // namespace

std::unique_ptr<FrameSource> make_v4l2_source(const std::string & device, unsigned buffers, std::shared_ptr<V4l2Calls> calls)
{
  return std::make_unique<V4l2Source>(device, buffers, std::move(calls));
}

}  // namespace rk1_camera
