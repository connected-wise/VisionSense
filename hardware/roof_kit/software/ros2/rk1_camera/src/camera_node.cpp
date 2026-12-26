// SPDX-License-Identifier: Apache-2.0
// One camera of the kit. Six of these nodes run at the same time, each in its own process, so one that hangs does not stop the others.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <deque>
#include <mutex>
#include <thread>

#include <camera_calibration_parsers/parse.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <rk1_msgs/msg/camera_frame.hpp>
#include <rk1_msgs/msg/camera_trigger.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "rk1_camera/camera_model.hpp"
#include "rk1_camera/clocks.hpp"
#include "rk1_camera/frame_source.hpp"
#include "rk1_camera/image_ops.hpp"
#include "rk1_camera/trigger_matcher.hpp"

namespace rk1_camera
{

using rk1_msgs::msg::CameraFrame;
using rk1_msgs::msg::CameraTrigger;
using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::Image;

class CameraNode : public rclcpp::Node
{
public:
  explicit CameraNode(const rclcpp::NodeOptions & options)
  : Node("camera", options), diagnostics_(this)
  {
    const auto source = declare_parameter("source", std::string("v4l2"));
    const auto device = declare_parameter("device", std::string("/dev/video0"));
    const auto pixel = declare_parameter("pixel_format", std::string("uyvy"));
    format_.width = static_cast<uint32_t>(declare_parameter<int64_t>("width", 1920));
    format_.height = static_cast<uint32_t>(declare_parameter<int64_t>("height", 1536));
    frame_id_ = declare_parameter("frame_id", std::string("camera_optical"));
    const auto calibration = declare_parameter("calibration_file", std::string(""));
    const auto trigger_topic = declare_parameter("trigger_topic", std::string("/rk1/camera/trigger"));
    require_trigger_ = declare_parameter("require_trigger", true);
    rate_ = declare_parameter("rate", 30.0);
    sensor_delay_ = ns(declare_parameter("sensor_delay", 0.0));
    const double window = declare_parameter("match_window", 0.005);
    max_wait_ = ns(declare_parameter("trigger_wait", 0.1));
    const auto clock = declare_parameter("buffer_clock", std::string("auto"));
    arrival_delay_ = ns(declare_parameter("arrival_delay", 0.036));
    const auto raw = declare_parameter("publish_raw", std::string("on_demand"));
    const auto half = declare_parameter("publish_half", std::string("on_demand"));
    raw_every_ = static_cast<uint32_t>(std::max<int64_t>(1, declare_parameter<int64_t>("raw_every", 1)));
    // On top of raw_every, and may change while the node runs: the recorder sets them when the drive gets hot.
    for (const auto & [name, divider] : {std::pair{"raw_divider", &raw_divider_}, std::pair{"half_divider", &half_divider_}}) {
      *divider = static_cast<uint32_t>(std::clamp<int64_t>(declare_parameter<int64_t>(name, 1), 1, kLargestDivider));
    }
    on_set_ = add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter> & p) {return set(p);});
    const bool reliable = declare_parameter("reliable_images", false);
    restart_after_ = declare_parameter("restart_after", 3.0);
    SimOptions t;
    t.rate = rate_;
    t.sensor_delay = declare_parameter("sim.sensor_delay", 0.0);
    t.latency = declare_parameter("sim.latency", t.latency);
    t.drop_every = static_cast<int>(declare_parameter<int64_t>("sim.drop_every", 0));
    t.miss_every = static_cast<int>(declare_parameter<int64_t>("sim.miss_every", 0));
    t.damage_every = static_cast<int>(declare_parameter<int64_t>("sim.damage_every", 0));
    t.file = declare_parameter("sim.file", std::string(""));

    if (pixel != "uyvy" && pixel != "nv12") {
      throw std::invalid_argument("pixel_format has to be uyvy or nv12");
    }
    if (format_.width % 2 || format_.height % 2 || format_.width < 64 || format_.height < 16) {
      throw std::invalid_argument("width and height have to be even and not tiny");
    }
    format_.pixel = pixel == "nv12" ? PixelFormat::kNv12 : PixelFormat::kUyvy;
    encoding_ = pixel;
    if (clock != "auto") {
      clock_ = clock_from_name(clock);
      if (!clock_) {
        throw std::invalid_argument("buffer_clock has to be auto, monotonic, tsc, realtime or arrival");
      }
    }
    raw_mode_ = mode(raw);
    half_mode_ = mode(half);
    matcher_ = TriggerMatcher(ns(window));
    if (source == "v4l2") {
      source_ = make_v4l2_source(device);
    } else if (source == "sim") {
      source_ = make_sim_source(t);
    } else {
      throw std::invalid_argument("source has to be v4l2 or sim");
    }
    load_calibration(calibration);

    rclcpp::QoS images(rclcpp::KeepLast(2));
    if (reliable) {
      images.reliable();
    } else {
      images.best_effort();
    }
    raw_pub_ = create_publisher<Image>("image_raw", images);
    half_pub_ = create_publisher<Image>("image_half", images);
    info_pub_ = create_publisher<CameraInfo>("camera_info", 10);
    half_info_pub_ = create_publisher<CameraInfo>("camera_info_half", 10);
    frame_pub_ = create_publisher<CameraFrame>("frame", 30);
    trigger_sub_ = create_subscription<CameraTrigger>(
      trigger_topic, 60, [this](CameraTrigger::ConstSharedPtr m) {on_trigger(*m);});

    diagnostics_.setHardwareID(frame_id_);
    diagnostics_.add("camera", this, &CameraNode::diagnose);
    thread_ = std::thread([this] {run();});
  }

  ~CameraNode() override
  {
    stop_ = true;
    thread_.join();
  }

private:
  enum class Mode {kNever, kOnDemand, kAlways};
  static Mode mode(const std::string & s)
  {
    if (s == "never" || s == "on_demand" || s == "always") {
      return s == "never" ? Mode::kNever : s == "always" ? Mode::kAlways : Mode::kOnDemand;
    }
    throw std::invalid_argument("publish_raw and publish_half have to be never, on_demand or always");
  }
  static int64_t ns(double s) {return static_cast<int64_t>(std::llround(s * 1e9));}
  static bool wanted(Mode m, const rclcpp::PublisherBase & p)
  {
    return m == Mode::kAlways ||
           (m == Mode::kOnDemand && p.get_subscription_count() + p.get_intra_process_subscription_count() > 0);
  }

  rcl_interfaces::msg::SetParametersResult set(const std::vector<rclcpp::Parameter> & parameters)
  {
    rcl_interfaces::msg::SetParametersResult r;
    r.successful = true;
    for (const bool check : {true, false}) {
      for (const auto & p : parameters) {
        std::atomic<uint32_t> * d = p.get_name() == "raw_divider" ? &raw_divider_ : p.get_name() == "half_divider" ? &half_divider_ : nullptr;
        if (!d) {
          continue;
        }
        if (check && (p.as_int() < 1 || p.as_int() > kLargestDivider)) {
          r.successful = false;
          r.reason = p.get_name() + " has to be 1 to " + std::to_string(kLargestDivider);
          return r;
        }
        if (!check && d->exchange(static_cast<uint32_t>(p.as_int())) != p.as_int()) {
          RCLCPP_INFO(get_logger(), "%s is %ld now", p.get_name().c_str(), static_cast<long>(p.as_int()));
        }
      }
    }
    return r;
  }

  void load_calibration(const std::string & file)
  {
    std::string name;
    info_.header.frame_id = frame_id_;
    info_.width = format_.width;
    info_.height = format_.height;
    if (file.empty()) {
      RCLCPP_WARN(get_logger(), "no calibration_file, camera_info has no intrinsics");
    } else if (CameraInfo m; !camera_calibration_parsers::readCalibration(file, name, m)) {
      RCLCPP_ERROR(get_logger(), "cannot read %s, camera_info has no intrinsics", file.c_str());
    } else if (m.width != format_.width || m.height != format_.height) {
      RCLCPP_ERROR(
        get_logger(), "%s is for %ux%u, camera_info has no intrinsics", file.c_str(), m.width, m.height);
    } else {
      m.header.frame_id = frame_id_;
      info_ = m;
      calibrated_ = true;
    }
    half_info_ = half_size(info_);
  }

  // A frame that is read and converted but has no trigger yet.
  struct Waiting
  {
    int64_t time;          // start of frame in host time, minus the delay of the sensor
    int64_t since;         // monotonic
    uint32_t sequence;
    float exposure, gain;
    std::unique_ptr<Image> raw, half;
  };

  void on_trigger(const CameraTrigger & m)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_trigger_ = read_clocks().mono;
    time_base_ = m.time_base;
    if (m.time_base == CameraTrigger::TIME_ARRIVAL) {
      return;   // one whole frame wrong would still look like a match
    }
    const int64_t t = int64_t{m.header.stamp.sec} * 1000000000 + m.header.stamp.nanosec;
    matcher_.add({m.frame, t, m.measured, m.time_base});
    flush();
  }

  // Needs the lock. Publishes in the order of capture.
  void flush()
  {
    const int64_t now = read_clocks().mono;
    while (!waiting_.empty()) {
      Waiting & w = waiting_.front();
      CameraFrame meta;
      if (require_trigger_) {
        Trigger t{};
        const auto r = matcher_.match(w.time, t);
        if (r == TriggerMatcher::Result::kNotYet && now - w.since < max_wait_) {
          return;
        }
        if (r != TriggerMatcher::Result::kMatched) {
          // A frame without its edge has no exact time. It is better not to have it than to have it with a wrong time.
          counters_.unmatched++;
          // An edge is there, but not where this frame starts. A lost message leaves a hole of a whole period instead.
          if (const auto d = matcher_.distance(w.time); d && std::fabs(*d * 1e-9) < 0.75 / rate_) {
            beside_++;
            beside_by_ = *d * 1e-9;
          }
          waiting_.pop_front();
          continue;
        }
        check_.matched(t.frame, w.sequence, counters_);
        meta.stamp_source = t.measured ? CameraFrame::STAMP_TRIGGER_MEASURED : CameraFrame::STAMP_TRIGGER_PLANNED;
        meta.trigger_frame = t.frame;
        meta.time_base = t.time_base;
        meta.capture_offset = static_cast<float>((w.time - t.time_ns) * 1e-9);
        offset_ = meta.capture_offset;
        publish(w, meta, t.time_ns);
      } else {
        meta.stamp_source = CameraFrame::STAMP_CAPTURE_CLOCK;
        meta.time_base = CameraTrigger::TIME_HOST;
        publish(w, meta, w.time);
      }
      waiting_.pop_front();
    }
  }

  void publish(Waiting & w, CameraFrame & meta, int64_t stamp)
  {
    std_msgs::msg::Header header;
    header.frame_id = frame_id_;
    header.stamp.sec = static_cast<int32_t>(stamp / 1000000000);
    header.stamp.nanosec = static_cast<uint32_t>(stamp % 1000000000);
    info_.header = half_info_.header = header;
    info_pub_->publish(info_);
    half_info_pub_->publish(half_info_);
    // Counted in edges, so all cameras drop the same frames.
    const uint32_t number = meta.stamp_source == CameraFrame::STAMP_CAPTURE_CLOCK ? w.sequence : meta.trigger_frame;
    if (w.raw && number % (raw_every_ * raw_divider_) == 0) {
      w.raw->header = header;
      raw_pub_->publish(std::move(w.raw));
    }
    if (w.half && number % half_divider_ == 0) {
      w.half->header = header;
      half_pub_->publish(std::move(w.half));
    }
    counters_.published++;
    meta.header = header;
    meta.sequence = w.sequence;
    meta.exposure = w.exposure;
    meta.gain = w.gain;
    meta.latency = latency_ = static_cast<float>((read_clocks().real - stamp) * 1e-9);
    meta.frames_published = counters_.published;
    meta.frames_lost_capture = counters_.lost_capture;
    meta.frames_lost_trigger = counters_.lost_trigger;
    meta.frames_damaged = counters_.damaged;
    meta.frames_unmatched = counters_.unmatched;
    meta.order_errors = counters_.order_errors;
    frame_pub_->publish(meta);
  }

  std::unique_ptr<Image> image(uint32_t width, uint32_t height, uint32_t step, size_t size, const std::string & encoding)
  {
    auto m = std::make_unique<Image>();
    m->width = width;
    m->height = height;
    m->step = step;
    m->encoding = encoding;
    m->is_bigendian = false;
    m->data.resize(size);
    return m;
  }

  void on_frame(const Frame & f, const Clocks & arrival, std::vector<uint8_t> & scratch)
  {
    Waiting w;
    w.sequence = f.sequence;
    w.exposure = f.exposure;
    w.gain = f.gain;
    w.since = arrival.mono;
    BufferClock clock;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_frame_ = arrival.mono;
      check_.captured(f.sequence, counters_);
      if (f.damaged) {
        counters_.damaged++;
        return;
      }
      if (!clock_) {
        finder_.add(f.buffer_time, arrival);
        if (!finder_.done()) {
          return;
        }
        clock_ = finder_.result();
        if (!clock_) {
          // Without a known clock every stamp would be a guess.
          RCLCPP_ERROR(get_logger(), "clock of the capture buffers unknown, no image goes out. %s", finder_.report().c_str());
          finder_ = ClockFinder();
          return;
        }
        RCLCPP_INFO(get_logger(), "capture buffers use the clock %s", clock_name(*clock_));
      }
      clock = *clock_;
    }
    w.time = to_realtime(f.buffer_time, clock, arrival, arrival_delay_) - sensor_delay_;

    // The capture memory can be slow to read. One copy in order, all other work on the copy.
    const bool raw = wanted(raw_mode_, *raw_pub_), half = wanted(half_mode_, *half_pub_);
    const uint8_t * data = f.data;
    if (raw) {
      w.raw = image(format_.width, format_.height, format_.stride, f.size, encoding_);
      std::copy(f.data, f.data + f.size, w.raw->data.begin());
      data = w.raw->data.data();
    } else if (half) {
      scratch.assign(f.data, f.data + f.size);
      data = scratch.data();
    }
    if (half) {
      const uint32_t hw = format_.width / 2, hh = format_.height / 2;
      w.half = image(hw, hh, 3 * hw, size_t{3} * hw * hh, "rgb8");
      half_size_rgb(data, format_, w.half->data.data());
    }
    std::lock_guard<std::mutex> lock(mutex_);
    waiting_.push_back(std::move(w));
    flush();
  }

  void run()
  {
    std::vector<uint8_t> scratch;
    bool open = false;
    std::string last;
    while (!stop_) {
      if (!open) {
        const std::string why = source_->open(format_);
        std::lock_guard<std::mutex> lock(mutex_);
        error_ = why;
        open = why.empty();
        if (open) {
          RCLCPP_INFO(get_logger(), "capture runs, %ux%u %s", format_.width, format_.height, encoding_.c_str());
          check_.reset();
          last_frame_ = opened_ = read_clocks().mono;
        } else if (why != last) {
          RCLCPP_ERROR(get_logger(), "%s", why.c_str());
        }
        last = why;
      }
      if (!open) {
        for (int i = 0; i < 10 && !stop_; i++) {
          std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        continue;
      }
      Frame f;
      const auto r = source_->wait(f, 100);
      const Clocks now = read_clocks();
      if (r == FrameSource::Result::kFrame) {
        on_frame(f, now, scratch);
        source_->release(f);
        continue;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      flush();
      const bool edges = now.mono - last_trigger_ < 1000000000 || !require_trigger_;
      const bool silent = edges && restart_after_ > 0.0 && now.mono - last_frame_ > ns(restart_after_);
      if (r == FrameSource::Result::kError || silent) {
        error_ = silent ? "no frames although the trigger runs" : source_->error();
        RCLCPP_ERROR(get_logger(), "%s, capture starts again", error_.c_str());
        source_->close();
        waiting_.clear();
        restarts_++;
        open = false;
        last = error_;
      }
    }
    source_->close();
  }

  void diagnose(diagnostic_updater::DiagnosticStatusWrapper & s)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    std::lock_guard<std::mutex> lock(mutex_);
    const int64_t now = read_clocks().mono;
    const double t = (now - reported_at_) * 1e-9;
    const FrameCounters & c = counters_;
    const FrameCounters & o = reported_;
    const bool edges = now - last_trigger_ < 1000000000;
    const double rate = reported_at_ ? static_cast<double>(c.published - o.published) / t : 0.0;
    if (!error_.empty()) {
      s.summary(DiagnosticStatus::ERROR, error_);
    } else if (now - last_frame_ > 1000000000) {
      s.summary(DiagnosticStatus::ERROR, require_trigger_ && now - last_trigger_ > 1000000000 ? "no trigger and no frames" : "no frames");
    } else if (!clock_) {
      s.summary(DiagnosticStatus::ERROR, "clock of the capture buffers unknown");
    } else if (require_trigger_ && edges && time_base_ == CameraTrigger::TIME_ARRIVAL) {
      s.summary(DiagnosticStatus::ERROR, "the trigger has no usable time");
    } else if (beside_ >= 5 && beside_ > c.published - o.published) {
      s.summaryf(
        DiagnosticStatus::ERROR, "frames start %.1f ms after the edge: the camera does not follow the trigger, or sensor_delay is wrong",
        beside_by_ * 1e3);
    } else if (c.published == o.published) {
      s.summary(DiagnosticStatus::ERROR, now - last_trigger_ > 1000000000 ? "frames without a trigger" : "no frame fits to a trigger");
    } else if (c.lost_capture != o.lost_capture || c.lost_trigger != o.lost_trigger || c.damaged != o.damaged ||
      c.unmatched != o.unmatched || c.order_errors != o.order_errors)
    {
      s.summary(DiagnosticStatus::WARN, "frames lost since the last report");
    } else if (reported_at_ && rate < 0.9 * rate_) {
      s.summaryf(DiagnosticStatus::WARN, "%.1f frames per second instead of %.0f", rate, rate_);
    } else {
      s.summary(DiagnosticStatus::OK, "running");
    }
    if (require_trigger_ && edges && time_base_ == CameraTrigger::TIME_HOST) {
      s.mergeSummary(DiagnosticStatus::WARN, "no GNSS time, stamps follow the host clock");
    } else if (!require_trigger_) {
      s.mergeSummary(DiagnosticStatus::WARN, "the camera runs on its own clock, not on the trigger");
    }
    if (!calibrated_) {
      s.mergeSummary(DiagnosticStatus::WARN, "not calibrated");
    }
    s.add("time of the stamps", std::string(!require_trigger_ ? "capture clock" : time_base_ == CameraTrigger::TIME_GNSS ?
      "trigger, GNSS" : "trigger, host clock"));
    s.addf("frames per second", "%.1f", rate);
    s.add("frames published", c.published);
    s.add("frames lost by the capture driver", c.lost_capture);
    s.add("trigger edges without a frame", c.lost_trigger);
    s.add("frames damaged", c.damaged);
    s.add("frames without a trigger edge", c.unmatched);
    s.add("frames beside the edge in the last report", beside_);
    s.add("order errors", c.order_errors);
    s.add("capture restarts", restarts_);
    s.add("buffer clock", std::string(clock_ ? clock_name(*clock_) : "unknown"));
    s.addf("start of frame after the edge", "%.3f ms", offset_ * 1e3);
    s.addf("latency", "%.1f ms", latency_ * 1e3);
    s.addf("every n-th image", "full size %u, half size %u", raw_every_ * raw_divider_, half_divider_.load());
    beside_ = 0;
    reported_ = c;
    reported_at_ = now;
  }

  diagnostic_updater::Updater diagnostics_;
  FrameFormat format_;
  std::string frame_id_, encoding_;
  double rate_, restart_after_;
  int64_t sensor_delay_, arrival_delay_, max_wait_;
  static constexpr int64_t kLargestDivider = 30;
  uint32_t raw_every_;
  std::atomic<uint32_t> raw_divider_{1}, half_divider_{1};
  OnSetParametersCallbackHandle::SharedPtr on_set_;
  bool require_trigger_, calibrated_ = false;
  Mode raw_mode_, half_mode_;
  CameraInfo info_, half_info_;
  std::unique_ptr<FrameSource> source_;

  std::mutex mutex_;   // everything below, except the publishers
  TriggerMatcher matcher_;
  SequenceCheck check_;
  FrameCounters counters_, reported_;
  std::deque<Waiting> waiting_;
  std::optional<BufferClock> clock_;
  ClockFinder finder_;
  int64_t last_trigger_ = 0, last_frame_ = 0, opened_ = 0, reported_at_ = 0;
  uint32_t restarts_ = 0;
  float offset_ = 0.0f, latency_ = 0.0f;
  uint8_t time_base_ = CameraTrigger::TIME_HOST;
  uint64_t beside_ = 0;     // frames between two edges since the last report
  double beside_by_ = 0.0;  // s
  std::string error_ = "not opened yet";

  rclcpp::Publisher<Image>::SharedPtr raw_pub_, half_pub_;
  rclcpp::Publisher<CameraInfo>::SharedPtr info_pub_, half_info_pub_;
  rclcpp::Publisher<CameraFrame>::SharedPtr frame_pub_;
  rclcpp::Subscription<CameraTrigger>::SharedPtr trigger_sub_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace rk1_camera

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_camera::CameraNode)
