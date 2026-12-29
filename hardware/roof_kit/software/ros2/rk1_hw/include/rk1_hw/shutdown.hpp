// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace rk1_hw
{

// Order of an orderly stop. Pure logic: the caller gives the time and does the actions.
//   kNotify  programs are told, wait until the recorder is done or the grace time is over
//   kSync    file systems are written
//   kTell    SHUTDOWN goes to RK-PWR, wait for the answer
//   kCommand the operating system is told to stop
//   kDone    nothing left to do
class ShutdownSequence
{
public:
  enum class Step {kIdle, kNotify, kSync, kTell, kCommand, kDone};
  enum class Action {kNone, kPublishRequest, kStartSync, kSendShutdown, kRunCommand, kPublishCancel, kSendCancel};

  struct Options
  {
    double grace = 15.0;         // s, longest wait for the recorder
    double quiet = 1.0;          // s, shortest wait, so that the request reaches everybody
    double sync_limit = 20.0;    // s
    double tell_limit = 1.5;     // s, longer than all repeats of a command
  };
  struct Inputs
  {
    bool recording = false;
    bool sync_done = false;
    bool told = false;           // the board answered, or it does not answer
  };

  explicit ShutdownSequence(Options o) : opt_(o) {}
  // False if a stop is running already.
  bool begin(uint8_t action, const std::string & reason, double now);
  // Cancel works until the operating system was told to stop. Returns what to do.
  std::vector<Action> cancel();
  Action update(const Inputs & in, double now);
  void reset() {step_ = Step::kIdle;}
  Step step() const {return step_;}
  bool active() const {return step_ != Step::kIdle;}
  uint8_t action() const {return action_;}
  const std::string & reason() const {return reason_;}
  double seconds_left(double now) const;
  static const char * name(Step s);

private:
  void go(Step s, double now) {step_ = s; since_ = now;}
  Options opt_;
  Step step_ = Step::kIdle;
  double since_ = 0.0;
  bool announced_ = false;
  uint8_t action_ = 0;
  std::string reason_;
};

struct PowerMode
{
  double watt;
  int64_t id;
};
// The strongest mode within the limit, or the weakest one if none fits. NaN is no limit. False with an empty list.
bool choose_power_mode(const std::vector<PowerMode> & modes, double limit, PowerMode & out);

// Replaces {name} in every word. Words are never joined or given to a shell.
std::vector<std::string> fill_command(
  const std::vector<std::string> & words, const std::vector<std::pair<std::string, std::string>> & values);
// Runs a program and waits for it. Returns the exit code, 127 if it cannot start, 128 + signal if it was killed.
int run_command(const std::vector<std::string> & words);

}  // namespace rk1_hw
