// SPDX-License-Identifier: Apache-2.0
#include "rk1_hw/shutdown.hpp"

#include <errno.h>
#include <spawn.h>
#include <sys/wait.h>

#include <algorithm>
#include <cmath>

extern char ** environ;

namespace rk1_hw
{

const char * ShutdownSequence::name(Step s)
{
  switch (s) {
    case Step::kIdle: return "no stop planned";
    case Step::kNotify: return "waiting for the recorder";
    case Step::kSync: return "writing the disks";
    case Step::kTell: return "telling RK-PWR";
    case Step::kCommand: return "stopping the operating system";
    case Step::kDone: return "ready for power off";
  }
  return "";
}

bool ShutdownSequence::begin(uint8_t action, const std::string & reason, double now)
{
  if (active()) {
    return false;
  }
  action_ = action;
  reason_ = reason;
  announced_ = false;
  go(Step::kNotify, now);
  return true;
}

std::vector<ShutdownSequence::Action> ShutdownSequence::cancel()
{
  std::vector<Action> out;
  if (!active() || step_ == Step::kCommand || step_ == Step::kDone) {
    return out;
  }
  if (step_ == Step::kTell) {
    out.push_back(Action::kSendCancel);
  }
  out.push_back(Action::kPublishCancel);
  step_ = Step::kIdle;
  return out;
}

double ShutdownSequence::seconds_left(double now) const
{
  return step_ == Step::kNotify ? std::max(0.0, opt_.grace - (now - since_)) : 0.0;
}

ShutdownSequence::Action ShutdownSequence::update(const Inputs & in, double now)
{
  const double t = now - since_;
  switch (step_) {
    case Step::kNotify:
      if (!announced_) {
        announced_ = true;
        return Action::kPublishRequest;
      }
      if (t >= opt_.quiet && (!in.recording || t >= opt_.grace)) {
        go(Step::kSync, now);
        return Action::kStartSync;
      }
      break;
    case Step::kSync:
      if (in.sync_done || t >= opt_.sync_limit) {
        go(Step::kTell, now);
        return Action::kSendShutdown;
      }
      break;
    case Step::kTell:
      if (in.told || t >= opt_.tell_limit) {
        go(Step::kCommand, now);
        return Action::kRunCommand;
      }
      break;
    case Step::kCommand:
      go(Step::kDone, now);
      break;
    default:
      break;
  }
  return Action::kNone;
}

bool choose_power_mode(const std::vector<PowerMode> & modes, double limit, PowerMode & out)
{
  if (modes.empty()) {
    return false;
  }
  const auto weaker = [](const PowerMode & a, const PowerMode & b) {return a.watt < b.watt;};
  out = *std::min_element(modes.begin(), modes.end(), weaker);
  for (const auto & m : modes) {
    if ((std::isnan(limit) || m.watt <= limit) && m.watt >= out.watt) {
      out = m;
    }
  }
  return true;
}

std::vector<std::string> fill_command(
  const std::vector<std::string> & words, const std::vector<std::pair<std::string, std::string>> & values)
{
  std::vector<std::string> out = words;
  for (auto & w : out) {
    for (const auto & [key, value] : values) {
      const std::string token = "{" + key + "}";
      for (size_t p = 0; (p = w.find(token, p)) != std::string::npos; p += value.size()) {
        w.replace(p, token.size(), value);
      }
    }
  }
  return out;
}

int run_command(const std::vector<std::string> & words)
{
  if (words.empty()) {
    return 127;
  }
  std::vector<char *> argv;
  for (const auto & w : words) {
    argv.push_back(const_cast<char *>(w.c_str()));
  }
  argv.push_back(nullptr);
  pid_t pid;
  if (posix_spawnp(&pid, argv[0], nullptr, nullptr, argv.data(), environ) != 0) {
    return 127;
  }
  int status = 0;
  while (waitpid(pid, &status, 0) < 0) {
    if (errno != EINTR) {
      return 127;
    }
  }
  return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

}  // namespace rk1_hw
