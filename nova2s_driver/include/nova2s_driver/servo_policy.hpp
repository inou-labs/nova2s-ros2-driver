// Whether to send the next ServoJ — the decision, with no sockets and no clock in it.
#ifndef NOVA2S_DRIVER__SERVO_POLICY_HPP_
#define NOVA2S_DRIVER__SERVO_POLICY_HPP_

#include <array>
#include <chrono>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>

namespace nova2s_driver
{

struct ServoLimits
{
  double period_s = 0.0;                 // one ServoJ every period (T)
  double largest_step_deg_s = 0.0;       // a step longer than this x t is refused
  std::uint64_t max_queued = 0;          // ServoJ sent but not yet started, at most
  double hold_epsilon_deg = 1e-4;        // a command closer than this to the last one is "held"
  // Before the first ServoJ (after activation or a resume) the arm must still be within this
  // of where the driver started from: the step limit is measured from there.
  double start_drift_deg = 0.1;
  // The travel each CONTROLLER axis may be commanded to, in degrees. A target outside it is a
  // fault, however slowly it was approached.
  std::array<double, 6> min_deg{-720, -720, -720, -720, -720, -720};
  std::array<double, 6> max_deg{720, 720, 720, 720, 720, 720};
  // A step BACK past this x t, towards the arm or past it, is a cancel or a jump, never motion: a
  // trajectory turns round through a stop, so its first steps back are short. Not a speed limit,
  // and apart from largest_step_deg_s: with the URDF's 135 deg/s a cancel would pass for a step
  // (Codex, 2027-01-02). The largest step until then, which the real arm was stopped with.
  double back_step_deg_s = 68.0;
};

enum class ServoAction
{
  kSend,          // send ServoJ(command)
  kHold,          // the command has not changed (or is still the one parked at): send nothing
  kWaitForQueue,  // the controller has not started enough of what was sent: send nothing yet
  kStopHere,      // the command went back to where the arm IS (or was read): Stop(), then park
  kResume,        // the command left the parked one: restart from the measured position
  kFault,         // stop and report ERROR; `why` says what
};

// Whether the command is a position the arm was READ at. joint_trajectory_controller copies
// the state it read into its command, unchanged, in two places: on a cancel or an abort it
// holds there (set_hold_position), and a new goal's first sample is that state. Nothing else
// it commands equals a reading. The two are told apart by whether the command stays.
enum class ReadingMatch
{
  kNo,          // not a reading
  kFirstCycle,  // equals a recent reading, this controller cycle only (so far)
  kHeld,        // equals a reading and has stayed there for more than one controller cycle
};

// Tells write()'s command apart, in URDF radians: read() hands it every reading it gives the
// controller (saw), write() asks about each command (classify), once per controller cycle.
class ReadingMatcher
{
public:
  void saw(const std::array<double, 6> & reading_rad);
  ReadingMatch classify(const std::array<double, 6> & command_rad);
  void reset();

private:
  // The controller holds at the state of the cycle before a cancel: a few cycles are kept.
  static constexpr std::size_t kKept = 8;
  std::array<std::array<double, 6>, kKept> recent_{};
  std::size_t seen_ = 0;
  std::optional<std::array<double, 6>> matched_;  // the command that matched last cycle
};

struct ServoDecision
{
  ServoAction action = ServoAction::kHold;
  std::string why;
  double t_s = 0.0;  // with kSend: the ServoJ's t, exactly as it is written (whole ms)
  // With kSend: the angles exactly as they are written (4 decimals). The checks are made on
  // THESE, not on the doubles the controller asked for (Codex, on #3).
  std::array<double, 6> command_deg{};
};

// The value as servoj_command writes it: angles to 4 decimals.
double as_sent_deg(double deg);

// A ServoJ's t: the time since the previous one, at least T and at most 2T, rounded UP to
// the whole millisecond it is written as (rounding down would raise the speed). A tick that runs
// late (a slow reply, a busy machine) carries a longer step, and a longer t keeps that step at
// the same speed instead of driving the arm faster than the limit to catch up.
double servo_t_s(double since_previous_s, const ServoLimits & limits);

struct ServoHistory
{
  std::array<double, 6> last_sent_deg{};  // or the measured position at activation
  bool any_sent = false;
  std::uint64_t first_sent_id = 0;         // the ResultID of the first ServoJ accepted
  std::uint64_t last_sent_id = 0;          // the ResultID of the last ServoJ accepted
  // After kStopHere: the command that asked for it. Nothing is sent while it stays.
  bool parked = false;
  std::array<double, 6> parked_command_deg{};
};

// A command within this of the measured arm, and nearer to it than to what was last sent,
// is "where the arm is": the controller sampled the state at most a period before the servo
// thread looks, and the feedback is up to 8 ms old. Two periods' travel at back_step_deg_s.
double here_within_deg(const ServoLimits & limits);

// `command_deg` and `measured_deg` in controller axis order. `current_command_id` is
// CurrentCommandId from the latest feedback packet: the queue id the controller runs now.
// `since_previous_s`: since the previous ServoJ was sent (or the activation, or the resume).
// `reading`: from ReadingMatcher. `arm_at_rest`: RunningStatus 0 and every joint slower than
// at_rest_below_deg_s in the latest packet.
// `spans_s`: the time on the commands' path the step covers, when longer than since_previous_s
// (CommandPath::Step::spans_s). The ServoJ is given that long, so it runs at the path's speed;
// whether a step back is a stop is judged without it.
ServoDecision decide_servo(
  const std::array<double, 6> & command_deg, const std::array<double, 6> & measured_deg,
  const ServoHistory & history, std::uint64_t current_command_id, double since_previous_s,
  const ServoLimits & limits, ReadingMatch reading = ReadingMatch::kNo, bool arm_at_rest = true,
  double spans_s = 0.0);

// Whether every angle, as it is written, is a number inside the travel. write() asks it of each command: one that
// is not is judged by itself, never skipped between two steps (Codex, 2026-12-27).
bool can_be_followed(const std::array<double, 6> & command_deg, const ServoLimits & limits);

// The commands write() was given, with their times, and the next point of them to send.
//
// The controller runs each ServoJ as a straight line lasting t, so the speed it runs is the
// step over t. Sending the newest command each tick made that speed uneven: a t rounded up to
// the millisecond (and clamped to 2T) did not match the time the step spanned, and after the
// queue had been full one step ran at 150 % (measured with the fake, 2026-12-27, a held jog).
// Here a step spans the time its t says: the path is read on a clock of its own, a margin
// behind the newest command, which runs a little fast or slow to keep that margin: 5 % when a
// whole T behind, at most 25 %. Further behind than kMostBehindPeriods the caller faults.
//
// Only the point sent comes from here. A command that is a reading (a hold, a new goal's first
// cycle) empties the path, and the newest command is judged as before.
class CommandPath
{
public:
  using TimePoint = std::chrono::steady_clock::time_point;
  struct Step
  {
    std::array<double, 6> command_deg{};
    double t_s = 0.0;
    TimePoint at{};  // where on the path the step ends
    // From the point last sent to `at`. The first step after a new goal emptied the path covers the
    // margin too: about 1.5T, though T has passed since the ServoJ before.
    double spans_s = 0.0;
    double behind_s = 0.0;  // how far the step starts behind the newest command, less the margin
  };

  static constexpr double kMostBehindPeriods = 6.0;
  void add(TimePoint at, const std::array<double, 6> & command_deg);
  // The commands so far are no path to go on along (a reading: a new goal, or a hold).
  void clear();
  // And the arm is no longer where the last step went (a stop, an activation).
  void forget();
  bool empty() const {return points_.empty();}
  // The next step, or nullopt with no path. `since_previous_s` gives t for a motion that
  // starts (nothing was sent since a hold): as servo_t_s.
  std::optional<Step> next(double since_previous_s, const ServoLimits & limits) const;
  // The step up to `at` was sent. Ignored when the path began after it: it was emptied (a new
  // goal) while the reply was waited for, and the step was of the path before.
  void sent(TimePoint at);
  // The command stands still, at the point last sent: the clock starts anew, and the time spent
  // standing is no part of the next step.
  void held() {sent_to_.reset(); last_sent_.reset();}

private:
  // By time, not by count: whatever write()'s rate, longer than kMostBehindPeriods.
  static constexpr std::chrono::seconds kKept{2};
  std::array<double, 6> at(TimePoint when) const;
  std::deque<std::pair<TimePoint, std::array<double, 6>>> points_;
  std::optional<TimePoint> sent_to_;
  std::optional<TimePoint> last_sent_;  // as sent_to_, kept when the path is emptied
};

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__SERVO_POLICY_HPP_
