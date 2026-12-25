// SPDX-License-Identifier: Apache-2.0
// The V4L2 source against a driver that is played by this test. It checks the order of the calls and the handling of errors.
// It cannot show how the real capture driver behaves.
#include <gtest/gtest.h>

#include <errno.h>
#include <linux/videodev2.h>
#include <string.h>
#include <sys/mman.h>

#include <deque>
#include <set>
#include <vector>

#include "rk1_camera/frame_source.hpp"

using namespace rk1_camera;   // NOLINT

namespace
{

class FakeDriver : public V4l2Calls
{
public:
  int open(const char * path) override
  {
    if (gone) {
      errno = ENODEV;
      return -1;
    }
    path_ = path;
    opens++;
    return 7;
  }
  int close(int) override {closes++; streaming = false; queued.clear(); return 0;}
  void * map(size_t length, int, int64_t offset) override
  {
    memory.resize(8);
    auto & m = memory[static_cast<size_t>(offset) / 4096];
    m.assign(length, static_cast<uint8_t>(offset / 4096));
    maps++;
    return m.data();
  }
  void unmap(void *, size_t) override {maps--;}
  int wait(int, int) override
  {
    if (gone) {
      errno = EIO;
      return -1;
    }
    return ready.empty() ? 0 : 1;
  }
  int ioctl(int, unsigned long request, void * arg) override   // NOLINT
  {
    if (gone || request == fail_at) {
      errno = gone ? ENODEV : EINVAL;
      return -1;
    }
    switch (request) {
      case VIDIOC_QUERYCAP: {
          auto * c = static_cast<v4l2_capability *>(arg);
          c->capabilities = V4L2_CAP_DEVICE_CAPS | V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
          c->device_caps = device_caps;
          return 0;
        }
      case VIDIOC_S_FMT: {
          auto & p = static_cast<v4l2_format *>(arg)->fmt.pix;
          if (other_format) {
            p.pixelformat = V4L2_PIX_FMT_YUYV;
          }
          p.bytesperline = stride;
          height = p.height;
          return 0;
        }
      case VIDIOC_REQBUFS:
        static_cast<v4l2_requestbuffers *>(arg)->count = buffers;
        return 0;
      case VIDIOC_QUERYBUF: {
          auto * b = static_cast<v4l2_buffer *>(arg);
          b->length = stride * height;
          b->m.offset = b->index * 4096;
          return 0;
        }
      case VIDIOC_QBUF: {
          auto * b = static_cast<v4l2_buffer *>(arg);
          EXPECT_TRUE(queued.insert(b->index).second) << "buffer given back twice";
          return 0;
        }
      case VIDIOC_DQBUF: {
          if (ready.empty()) {
            errno = EAGAIN;
            return -1;
          }
          auto * b = static_cast<v4l2_buffer *>(arg);
          *b = ready.front();
          ready.pop_front();
          queued.erase(b->index);
          return 0;
        }
      case VIDIOC_STREAMON:
        EXPECT_EQ(queued.size(), buffers);
        streaming = true;
        return 0;
      case VIDIOC_STREAMOFF:
        streaming = false;
        return 0;
      case VIDIOC_G_CTRL: {
          auto * c = static_cast<v4l2_control *>(arg);
          controls++;
          if (c->id != V4L2_CID_EXPOSURE_ABSOLUTE) {
            errno = EINVAL;
            return -1;
          }
          c->value = 83;
          return 0;
        }
      default:
        ADD_FAILURE() << "unexpected call";
        errno = ENOTTY;
        return -1;
    }
  }
  void frame(uint32_t index, uint32_t sequence, uint32_t flags = 0, uint32_t used = 0)
  {
    v4l2_buffer b{};
    b.index = index;
    b.sequence = sequence;
    b.flags = flags | V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    b.timestamp.tv_sec = 12;
    b.timestamp.tv_usec = 345678;
    b.bytesused = used;
    ready.push_back(b);
  }

  std::string path_;
  bool gone = false, other_format = false, streaming = false;
  unsigned long fail_at = 0;   // NOLINT
  uint32_t device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
  uint32_t stride = 3840 + 64, height = 0, buffers = 4;
  int opens = 0, closes = 0, maps = 0, controls = 0;
  std::set<uint32_t> queued;
  std::deque<v4l2_buffer> ready;
  std::vector<std::vector<uint8_t>> memory;
};

struct V4l2 : public ::testing::Test
{
  std::shared_ptr<FakeDriver> driver = std::make_shared<FakeDriver>();
  std::unique_ptr<FrameSource> source = make_v4l2_source("/dev/video9", 6, driver);
  FrameFormat format;
};

TEST_F(V4l2, CaptureAndGiveBack)
{
  ASSERT_EQ(source->open(format), "");
  EXPECT_EQ(format.stride, 3904u);
  EXPECT_TRUE(driver->streaming);
  Frame f;
  EXPECT_EQ(source->wait(f, 1), FrameSource::Result::kTimeout);
  driver->frame(2, 41);
  ASSERT_EQ(source->wait(f, 1), FrameSource::Result::kFrame);
  EXPECT_EQ(f.data[100], 2);                          // the memory of buffer 2
  EXPECT_EQ(f.size, size_t{3904} * 1536);
  EXPECT_EQ(f.sequence, 41u);
  EXPECT_EQ(f.buffer_time, 12345678000);
  EXPECT_FALSE(f.damaged);
  EXPECT_FLOAT_EQ(f.exposure, 0.0083f);
  EXPECT_TRUE(std::isnan(f.gain));
  EXPECT_EQ(driver->queued.count(2), 0u);
  source->release(f);
  EXPECT_EQ(driver->queued.count(2), 1u);
  const int c = driver->controls;
  driver->frame(0, 42);
  ASSERT_EQ(source->wait(f, 1), FrameSource::Result::kFrame);
  EXPECT_EQ(driver->controls, c + 1);                 // the missing control is not asked for again
  source.reset();
  EXPECT_FALSE(driver->streaming);
  EXPECT_EQ(driver->maps, 0);
  EXPECT_EQ(driver->closes, 1);
}

TEST_F(V4l2, DamagedAndShortFrames)
{
  ASSERT_EQ(source->open(format), "");
  Frame f;
  driver->frame(0, 1, V4L2_BUF_FLAG_ERROR);
  ASSERT_EQ(source->wait(f, 1), FrameSource::Result::kFrame);
  EXPECT_TRUE(f.damaged);
  source->release(f);
  driver->frame(1, 2, 0, 1000);
  ASSERT_EQ(source->wait(f, 1), FrameSource::Result::kFrame);
  EXPECT_TRUE(f.damaged);
}

TEST_F(V4l2, RefusesWhatDoesNotFit)
{
  driver->other_format = true;
  EXPECT_NE(source->open(format).find("1920x1536 YUYV"), std::string::npos) << source->error();
  driver->other_format = false;
  driver->device_caps = V4L2_CAP_META_CAPTURE | V4L2_CAP_STREAMING;
  EXPECT_NE(source->open(format).find("no capture device"), std::string::npos);
  driver->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
  driver->buffers = 2;
  EXPECT_NE(source->open(format), "");
  driver->buffers = 4;
  for (const auto r : {VIDIOC_QUERYCAP, VIDIOC_S_FMT, VIDIOC_REQBUFS, VIDIOC_QUERYBUF, VIDIOC_QBUF, VIDIOC_STREAMON}) {
    driver->fail_at = r;
    EXPECT_NE(source->open(format), "");
    EXPECT_EQ(driver->maps, 0);
    EXPECT_EQ(driver->opens, driver->closes);         // nothing stays open
  }
  driver->fail_at = 0;
  EXPECT_EQ(source->open(format), "");
}

TEST_F(V4l2, DeviceGoesAwayAndComesBack)
{
  ASSERT_EQ(source->open(format), "");
  driver->gone = true;
  Frame f;
  EXPECT_EQ(source->wait(f, 1), FrameSource::Result::kError);
  EXPECT_NE(source->error().find("/dev/video9"), std::string::npos);
  EXPECT_NE(source->open(format), "");
  driver->gone = false;
  ASSERT_EQ(source->open(format), "");
  driver->frame(1, 0);
  EXPECT_EQ(source->wait(f, 1), FrameSource::Result::kFrame);
}

}  // namespace
