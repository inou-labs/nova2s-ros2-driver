#include "nova2s_driver/servo_policy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace nova2s_driver
{

namespace
{
double largest_difference(const std::array<double, 6> & a, const std::array<double, 6> & b)
{
  double largest = 0.0;
  for (std::size_t i = 0; i < 6; ++i) {largest = std::fmax(largest, std::fabs(a[i] - b[i]));}
  return largest;
}
}  // namespace

double as_sent_deg(double deg) {return std::round(deg * 1e4) / 1e4;}

double servo_t_s(double since_previous_s, const ServoLimits & limits)
{
  const double t = std::fmin(std::fmax(since_previous_s, limits.period_s), 2.0 * limits.period_s);
  // 1e-9 so a t that is already a whole millisecond is not pushed to the next one.
  return std::ceil(t * 1000.0 - 1e-9) / 1000.0;
}

double back_step_deg_s(const ServoLimits & limits)
{
  return std::fmin(limits.back_step_deg_s, limits.largest_step_deg_s);
}

double here_within_deg(const ServoLimits & limits)
{
  return 2.0 * limits.period_s * back_step_deg_s(limits);
}

ServoDecision decide_servo(
  const std::array<double, 6> & asked_deg, const std::array<double, 6> & measured_deg,
  const ServoHistory & history, std::uint64_t current_command_id, double since_previous_s,
  const ServoLimits & limits, ReadingMatch reading, bool arm_at_rest, double spans_s)
{
  // Every check below is on what will be WRITTEN, not on what was asked.
  std::array<double, 6> command_deg;
  for (std::size_t i = 0; i < 6; ++i) {command_deg[i] = as_sent_deg(asked_deg[i]);}
  // No command yet (a controller that is not running leaves NaN): nothing to follow. Once
  // anything has been sent, a command that is not a number is a fault: holding would let the
  // queued motion run on with nobody saying so (Codex, on #3).
  for (double c : command_deg) {
    if (!std::isfinite(c)) {
      if (history.any_sent || history.parked) {
        return {ServoAction::kFault, "the controller commanded a joint position that is not a number"};
      }
      return {ServoAction::kHold, "no command"};
    }
  }

  // Something else commanding the controller is looked for on EVERY tick once anything was
  // sent, holding or not: an unchanged target is exactly when another source would move the
  // arm unnoticed (Codex, on #3).
  if (history.any_sent && current_command_id > history.last_sent_id) {
    return {ServoAction::kFault,
      "the controller is running queue id " + std::to_string(current_command_id) +
      ", later than any ServoJ this driver sent (" + std::to_string(history.last_sent_id) +
      "): something else is commanding it"};
  }

  // Nothing sent yet: the step limit below is measured from where the driver started, so the
  // arm must still be there. Something that moved it meanwhile (the pendant, another
  // program) would make the first step a longer travel than it looks (Codex, on #3).
  if (!history.any_sent && !history.parked) {
    const double drift = largest_difference(measured_deg, history.last_sent_deg);
    if (drift > limits.start_drift_deg) {
      char why[200];
      std::snprintf(
        why, sizeof(why),
        "the arm is %.3f deg from where this driver started and has sent nothing since: "
        "something else moved it", drift);
      return {ServoAction::kFault, why};
    }
  }

  // Stopped where the arm was, after the controller asked for it. Sending the parked command
  // would drive the arm back over the distance it took to stop; nothing is sent until the
  // controller asks for something else (a new trajectory starts from the measured state).
  if (history.parked) {
    if (largest_difference(command_deg, history.parked_command_deg) < limits.hold_epsilon_deg) {
      return {ServoAction::kHold, "parked"};
    }
    // Another hold at a reading (a goal cancelled while the arm was being stopped), or a goal's
    // first sample: wait for a command that moves on. Resuming here would forget what was sent
    // and let a step back to that reading through (Codex, on #6).
    if (reading != ReadingMatch::kNo) {
      return {ServoAction::kHold, "parked; the command is a reading"};
    }
    return {ServoAction::kResume, "the command left the parked one"};
  }

  // Nothing sent, and the controller holds where the arm was read: there is nothing to stop,
  // and a hold is not a destination. The arm may be read elsewhere by now, and a step to the
  // hold would move it to a point the controller only copied (Codex, on #6).
  if (!history.any_sent && reading == ReadingMatch::kHeld) {
    return {ServoAction::kHold, "the controller holds where the arm was read; nothing was sent"};
  }

  // ServoJ sent and not started. The one running is current_command_id; everything after it
  // is queued. Before the first of ours starts, the controller still names whatever it ran last.
  const std::uint64_t not_started = !history.any_sent ? 0 :
    current_command_id < history.first_sent_id ?
    history.last_sent_id - history.first_sent_id + 1 :
    history.last_sent_id - current_command_id;

  // The controller holds where the arm was read (a cancel or an abort) while the arm still
  // moves or ServoJ are still queued. Whatever is queued, Stop() is what was meant, however
  // small the way back and even when the hold is the last point sent: the step check below
  // catches only a long way back, and with a high largest_step_deg_s it would let a slow
  // cancel drive the arm on and then back (Codex, on #6). An arm at rest with nothing queued
  // is not stopped (a trajectory may start with a pause at the state), and nothing is sent to
  // it either: the queue may have run out past the hold before this tick looked, and a step
  // to the hold would drive the arm back (Codex, on #6).
  if (history.any_sent && reading == ReadingMatch::kHeld) {
    if (!arm_at_rest || not_started > 0) {
      return {ServoAction::kStopHere, "the controller holds where the arm was read"};
    }
    return {ServoAction::kHold, "the controller holds where the arm was read; the arm is at rest"};
  }

  double largest_step_deg = 0.0;
  std::size_t largest_axis = 0;
  for (std::size_t i = 0; i < 6; ++i) {
    double step = std::fabs(command_deg[i] - history.last_sent_deg[i]);
    if (step > largest_step_deg) {
      largest_step_deg = step;
      largest_axis = i;
    }
  }
  // Nothing changed: send nothing. Streaming an unchanged target would keep the controller
  // RUNNING for ever, and the pendant and every other command with it.
  if (largest_step_deg < limits.hold_epsilon_deg) {return {ServoAction::kHold, "unchanged"};}

  // Outside the travel: refused whatever the step (a slow ramp passes every step check).
  for (std::size_t i = 0; i < 6; ++i) {
    if (command_deg[i] < limits.min_deg[i] || command_deg[i] > limits.max_deg[i]) {
      char why[200];
      std::snprintf(
        why, sizeof(why), "J%zu was commanded to %.4f deg, outside its travel [%.3f, %.3f]",
        i + 1, command_deg[i], limits.min_deg[i], limits.max_deg[i]);
      return {ServoAction::kFault, why};
    }
  }

  // A command that is a reading only this controller cycle may be a new goal starting from the
  // state, or the start of a hold (see above): one tick is waited to see which (servo_t_s
  // carries the longer step). Also before anything was sent: the first ServoJ is not aimed
  // at a reading the controller may only have copied (Codex, on #6).
  if (reading == ReadingMatch::kFirstCycle) {
    return {ServoAction::kHold, "the command is a reading the controller just took"};
  }

  // Before the first ServoJ nothing is queued, and the arm moves from where it IS (within
  // start_drift_deg of where the driver started): the step is the longer of the two
  // (Codex, on #3).
  if (!history.any_sent) {
    for (std::size_t i = 0; i < 6; ++i) {
      const double from_arm = std::fabs(command_deg[i] - measured_deg[i]);
      if (from_arm > largest_step_deg) {
        largest_step_deg = from_arm;
        largest_axis = i;
      }
    }
  }

  // REFUSED, NOT CLAMPED. A clamped step makes the arm quietly fall behind the trajectory
  // the controller believes it is following.
  const double t_s = servo_t_s(std::fmax(since_previous_s, spans_s), limits);
  const double allowed_deg = limits.largest_step_deg_s * t_s;
  const double from_arm = largest_difference(command_deg, measured_deg);
  // Joint by joint: another joint going on must not hide one going back (Codex, 2027-01-02). The arm
  // caught up with what was sent (within start_drift_deg) has nothing to go back over.
  const double longest_back_deg = back_step_deg_s(limits) * servo_t_s(since_previous_s, limits);
  bool goes_back = false;
  for (std::size_t i = 0; i < 6; ++i) {
    const double step = command_deg[i] - history.last_sent_deg[i];
    const double to_arm = measured_deg[i] - history.last_sent_deg[i];
    goes_back = goes_back || (std::fabs(step) > longest_back_deg && step * to_arm > 0.0 &&
      std::fabs(to_arm) > limits.start_drift_deg);
  }
  if (goes_back) {
    // A step BACK TO WHERE THE ARM IS. joint_trajectory_controller holds at the measured state
    // when a goal is cancelled (and starts a preempting goal there), which is behind what was
    // queued. Sending it would reverse the arm at up to the queue's lead per period; Stop() is
    // what was meant.
    if (from_arm <= here_within_deg(limits)) {
      return {ServoAction::kStopHere, "the controller asked to hold where the arm is"};
    }
    if (largest_step_deg <= allowed_deg) {
      char why[200];
      std::snprintf(
        why, sizeof(why), "J%zu would jump back %.4f deg, past where the arm is (%.4f deg from it)",
        largest_axis + 1, largest_step_deg, from_arm);
      return {ServoAction::kFault, why};
    }
  }
  if (largest_step_deg > allowed_deg) {
    char why[256];
    std::snprintf(
      why, sizeof(why),
      "J%zu would move %.4f deg in one %.0f ms ServoJ, more than %.4f deg "
      "(%.3f deg/s x t)",
      largest_axis + 1, largest_step_deg, t_s * 1000.0, allowed_deg,
      limits.largest_step_deg_s);
    return {ServoAction::kFault, why};
  }

  if (history.any_sent) {
    if (not_started >= limits.max_queued) {
      return {ServoAction::kWaitForQueue,
        std::to_string(not_started) + " ServoJ sent and not started"};
    }
  }
  return {ServoAction::kSend, "", t_s, command_deg};
}

void ReadingMatcher::saw(const std::array<double, 6> & reading_rad)
{
  recent_[seen_ % kKept] = reading_rad;
  ++seen_;
}

ReadingMatch ReadingMatcher::classify(const std::array<double, 6> & command_rad)
{
  // The controller copies the state into its command unchanged; 1e-9 rad only absorbs a
  // conversion on the way, and is far below anything a trajectory lands on by chance.
  auto same = [](const std::array<double, 6> & a, const std::array<double, 6> & b) {
      for (std::size_t i = 0; i < 6; ++i) {
        if (!(std::fabs(a[i] - b[i]) <= 1e-9)) {return false;}
      }
      return true;
    };
  if (matched_ && same(command_rad, *matched_)) {return ReadingMatch::kHeld;}
  const std::size_t kept = seen_ < kKept ? seen_ : kKept;
  for (std::size_t i = 0; i < kept; ++i) {
    if (same(command_rad, recent_[i])) {
      matched_ = command_rad;
      return ReadingMatch::kFirstCycle;
    }
  }
  matched_.reset();
  return ReadingMatch::kNo;
}

void ReadingMatcher::reset()
{
  seen_ = 0;
  matched_.reset();
}

bool can_be_followed(const std::array<double, 6> & command_deg, const ServoLimits & limits)
{
  for (std::size_t i = 0; i < 6; ++i) {
    // Written so that a NaN fails it.
    const double deg = as_sent_deg(command_deg[i]);
    if (!(deg >= limits.min_deg[i] && deg <= limits.max_deg[i])) {
      return false;
    }
  }
  return true;
}

void CommandPath::add(TimePoint at, const std::array<double, 6> & command_deg)
{
  points_.emplace_back(at, command_deg);
  while (at - points_.front().first > kKept) {points_.pop_front();}
}

void CommandPath::sent(TimePoint at)
{
  last_sent_ = at;
  if (!points_.empty() && at >= points_.front().first) {sent_to_ = at;}
}

void CommandPath::clear()
{
  points_.clear();
  sent_to_.reset();
}

void CommandPath::forget()
{
  clear();
  last_sent_.reset();
}

std::array<double, 6> CommandPath::at(TimePoint when) const
{
  if (when <= points_.front().first) {return points_.front().second;}
  for (std::size_t i = points_.size(); i-- > 1; ) {
    const auto & a = points_[i - 1];
    const auto & b = points_[i];
    if (when >= b.first) {return b.second;}
    if (when < a.first) {continue;}
    const double part = std::chrono::duration<double>(when - a.first).count() /
      std::chrono::duration<double>(b.first - a.first).count();
    std::array<double, 6> deg;
    for (std::size_t j = 0; j < 6; ++j) {
      deg[j] = a.second[j] + (b.second[j] - a.second[j]) * part;
    }
    return deg;
  }
  return points_.front().second;
}

std::optional<CommandPath::Step> CommandPath::next(
  double since_previous_s, const ServoLimits & limits) const
{
  if (points_.empty()) {return std::nullopt;}
  const auto seconds = [](double s) {
      return std::chrono::duration_cast<TimePoint::duration>(std::chrono::duration<double>(s));
    };
  const TimePoint newest = points_.back().first;
  const TimePoint wanted = newest - seconds(limits.period_s / 2.0);  // the margin
  Step step;
  if (!sent_to_) {
    step.at = std::max(points_.front().first, wanted);
    step.t_s = servo_t_s(since_previous_s, limits);
    if (last_sent_) {step.spans_s = std::chrono::duration<double>(step.at - *last_sent_).count();}
  } else {
    const double behind_s = std::chrono::duration<double>(wanted - *sent_to_).count();
    // T, and 2T only when far behind (ticks that keep coming late): steps of 2T fill the queue,
    // which holds the next one back and would keep them at 2T.
    step.t_s = servo_t_s(behind_s < 2.5 * limits.period_s ? 0.0 : 2.0 * limits.period_s, limits);
    step.behind_s = behind_s;
    const double part = 0.05 * (behind_s - step.t_s) / limits.period_s;
    const double trim_s = std::fmin(std::fmax(part, -0.05), 0.25) * step.t_s;
    step.at = std::min(newest, *sent_to_ + seconds(step.t_s + trim_s));
  }
  step.command_deg = at(step.at);
  return step;
}

}  // namespace nova2s_driver
