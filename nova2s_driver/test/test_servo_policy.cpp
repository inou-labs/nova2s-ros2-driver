#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>

#include "nova2s_driver/servo_policy.hpp"

using namespace nova2s_driver;

namespace
{
const ServoLimits kLimits{0.04, 30.0, 2, 1e-4};  // 40 ms, 30 deg/s -> 1.2 deg per ServoJ
const std::array<double, 6> Z{};  // the arm measured at zero
}

TEST(ServoPolicy, HoldsAnUnchangedCommand)
{
  ServoHistory h;
  h.last_sent_deg = {1, 2, 3, 4, 5, 6};
  const std::array<double, 6> there{1, 2, 3, 4, 5, 6};
  EXPECT_EQ(decide_servo({1, 2, 3, 4, 5, 6}, there, h, 0, 0.04, kLimits).action, ServoAction::kHold);
  EXPECT_EQ(
    decide_servo({1, 2, 3, 4, 5, 6.00005}, there, h, 0, 0.04, kLimits).action, ServoAction::kHold);
}

TEST(ServoPolicy, HoldsWhenThereIsNoCommand)
{
  ServoHistory h;
  EXPECT_EQ(
    decide_servo({NAN, 0, 0, 0, 0, 0}, Z, h, 0, 0.04, kLimits).action, ServoAction::kHold);
}

TEST(ServoPolicy, FaultsOnACommandThatIsNotANumberOnceAnythingWasSent)
{
  ServoHistory h;
  h.any_sent = true;
  h.first_sent_id = h.last_sent_id = 100;
  EXPECT_EQ(
    decide_servo({0, INFINITY, 0, 0, 0, 0}, Z, h, 100, 0.04, kLimits).action,
    ServoAction::kFault);
  ServoHistory parked;
  parked.parked = true;
  EXPECT_EQ(
    decide_servo({NAN, 0, 0, 0, 0, 0}, Z, parked, 0, 0.04, kLimits).action, ServoAction::kFault);
}

TEST(ServoPolicy, FaultsWhenTheArmMovedBeforeTheFirstServoJ)
{
  ServoHistory h;  // started at zero, nothing sent
  EXPECT_EQ(
    decide_servo({0.5, 0, 0, 0, 0, 0}, {30, 0, 0, 0, 0, 0}, h, 0, 0.04, kLimits).action,
    ServoAction::kFault);
  // Even while the command is unchanged.
  EXPECT_EQ(
    decide_servo({0, 0, 0, 0, 0, 0}, {0, 0.2, 0, 0, 0, 0}, h, 0, 0.04, kLimits).action,
    ServoAction::kFault);
  EXPECT_EQ(
    decide_servo({0.5, 0, 0, 0, 0, 0}, {0.05, 0, 0, 0, 0, 0}, h, 0, 0.04, kLimits).action,
    ServoAction::kSend);
}

TEST(ServoPolicy, RefusesATargetOutsideTheTravelHoweverSlowly)
{
  ServoLimits bounded = kLimits;
  bounded.max_deg[1] = 10.0;
  ServoHistory h;
  h.any_sent = true;
  h.last_sent_deg = {0, 9.99, 0, 0, 0, 0};
  const std::array<double, 6> there{0, 9.99, 0, 0, 0, 0};
  auto d = decide_servo({0, 10.01, 0, 0, 0, 0}, there, h, 0, 0.04, bounded);
  EXPECT_EQ(d.action, ServoAction::kFault);
  EXPECT_NE(d.why.find("J2"), std::string::npos) << d.why;
  EXPECT_EQ(
    decide_servo({0, 10.0, 0, 0, 0, 0}, there, h, 0, 0.04, bounded).action, ServoAction::kSend);
}

TEST(ServoPolicy, JudgesWhatIsWrittenNotWhatWasAsked)
{
  // t is written in whole ms and rounded UP: 8.49 ms is written 0.009, never 0.008.
  ServoLimits fast = kLimits;
  fast.period_s = 0.008;
  fast.largest_step_deg_s = 180.0;
  EXPECT_DOUBLE_EQ(servo_t_s(0.00849, fast), 0.009);
  EXPECT_DOUBLE_EQ(servo_t_s(0.008, fast), 0.008);
  ServoHistory h;
  auto d = decide_servo({1.52, 0, 0, 0, 0, 0}, Z, h, 0, 0.00849, fast);
  EXPECT_EQ(d.action, ServoAction::kSend);
  EXPECT_LE(1.52 / d.t_s, 180.0);
  // An angle that rounds past the travel when written is refused.
  ServoLimits bounded = kLimits;
  bounded.max_deg[0] = 0.99995;
  EXPECT_EQ(
    decide_servo({0.99995, 0, 0, 0, 0, 0}, Z, h, 0, 0.04, bounded).action, ServoAction::kFault);
  d = decide_servo({0.99994, 0, 0, 0, 0, 0}, Z, h, 0, 0.04, bounded);
  EXPECT_EQ(d.action, ServoAction::kSend);
  EXPECT_DOUBLE_EQ(d.command_deg[0], 0.9999);
}

TEST(ServoPolicy, TheFirstStepIsMeasuredFromTheArmTooWhenItHasDrifted)
{
  // Started at 0, the arm reads -0.09 (within the drift allowed), and the target is +1.2:
  // the arm would move 1.29 in 40 ms, more than the 1.2 allowed.
  ServoHistory h;
  EXPECT_EQ(
    decide_servo({1.2, 0, 0, 0, 0, 0}, {-0.09, 0, 0, 0, 0, 0}, h, 0, 0.04, kLimits).action,
    ServoAction::kFault);
  EXPECT_EQ(
    decide_servo({1.1, 0, 0, 0, 0, 0}, {-0.09, 0, 0, 0, 0, 0}, h, 0, 0.04, kLimits).action,
    ServoAction::kSend);
}

TEST(ServoPolicy, SendsAStepWithinTheLimit)
{
  ServoHistory h;
  EXPECT_EQ(decide_servo({1.2, 0, 0, 0, 0, -1.2}, Z, h, 0, 0.04, kLimits).action, ServoAction::kSend);
}

TEST(ServoPolicy, RefusesALongerStepRatherThanClampingIt)
{
  ServoHistory h;
  auto d = decide_servo({0, 0, 0, 0, 1.21, 0}, Z, h, 0, 0.04, kLimits);
  EXPECT_EQ(d.action, ServoAction::kFault);
  EXPECT_NE(d.why.find("J5"), std::string::npos);
}

TEST(ServoPolicy, ALateTickCarriesALongerStepAtTheSameSpeed)
{
  ServoHistory h;
  auto d = decide_servo({1.4, 0, 0, 0, 0, 0}, Z, h, 0, 0.05, kLimits);
  EXPECT_EQ(d.action, ServoAction::kSend);
  EXPECT_DOUBLE_EQ(d.t_s, 0.05);
  // Never shorter than T, never longer than 2T.
  EXPECT_DOUBLE_EQ(decide_servo({0.1, 0, 0, 0, 0, 0}, Z, h, 0, 0.001, kLimits).t_s, 0.04);
  EXPECT_DOUBLE_EQ(decide_servo({0.1, 0, 0, 0, 0, 0}, Z, h, 0, 5.0, kLimits).t_s, 0.08);
  EXPECT_EQ(
    decide_servo({2.5, 0, 0, 0, 0, 0}, Z, h, 0, 5.0, kLimits).action, ServoAction::kFault);
}

TEST(ServoPolicy, WaitsWhileTwoAreQueuedAndNotStarted)
{
  ServoHistory h;
  h.any_sent = true;
  h.first_sent_id = 100;
  h.last_sent_id = 110;
  EXPECT_EQ(decide_servo({0.5, 0, 0, 0, 0, 0}, Z, h, 109, 0.04, kLimits).action, ServoAction::kSend);
  EXPECT_EQ(
    decide_servo({0.5, 0, 0, 0, 0, 0}, Z, h, 108, 0.04, kLimits).action, ServoAction::kWaitForQueue);
}

TEST(ServoPolicy, CountsWhatIsSentBeforeTheFirstOfItStarts)
{
  ServoHistory h;
  h.any_sent = true;
  h.first_sent_id = 100;
  h.last_sent_id = 100;
  // The controller still names what it ran before (here 7): one of ours is waiting.
  EXPECT_EQ(decide_servo({0.5, 0, 0, 0, 0, 0}, Z, h, 7, 0.04, kLimits).action, ServoAction::kSend);
  h.last_sent_id = 101;
  EXPECT_EQ(
    decide_servo({0.5, 0, 0, 0, 0, 0}, Z, h, 7, 0.04, kLimits).action, ServoAction::kWaitForQueue);
}

TEST(ServoPolicy, StopsHereWhenTheCommandGoesBackToWhereTheArmIs)
{
  // A cancel: the controller holds at the measured 3.0 while 4.4 was already queued.
  ServoHistory h;
  h.any_sent = true;  // queued: the arm trails what was sent
  h.last_sent_deg = {4.4, 0, 0, 0, 0, 0};
  const std::array<double, 6> measured{3.3, 0, 0, 0, 0, 0};
  EXPECT_EQ(
    decide_servo({3.0, 0, 0, 0, 0, 0}, measured, h, 0, 0.04, kLimits).action, ServoAction::kStopHere);
  // Not "here": beyond what was sent, away from the arm.
  EXPECT_EQ(
    decide_servo({5.7, 0, 0, 0, 0, 0}, measured, h, 0, 0.04, kLimits).action, ServoAction::kFault);
  // Not "here": closer to the arm, but further than two periods' travel from it.
  ServoHistory far = h;
  far.last_sent_deg = {8, 0, 0, 0, 0, 0};
  auto d = decide_servo({0.8, 0, 0, 0, 0, 0}, {3.3, 0, 0, 0, 0, 0}, far, 0, 0.04, kLimits);
  EXPECT_EQ(d.action, ServoAction::kFault);
  EXPECT_NE(d.why.find("would move"), std::string::npos) << d.why;
}

TEST(ServoPolicy, AStepBackIsJudgedApartFromTheLargestStep)
{
  // The URDF's 135 deg/s x 1.5: 8.1 deg per ServoJ. A cancel whose hold was not seen as a reading
  // must not pass for a step (Codex, 2027-01-02).
  ServoLimits urdf = kLimits;
  urdf.largest_step_deg_s = 202.5;
  ServoHistory h;
  h.any_sent = true;
  h.last_sent_deg = {5, 0, 0, 0, 0, 0};
  const auto at = [&](double command, double arm) {
      return decide_servo({command, 0, 0, 0, 0, 0}, {arm, 0, 0, 0, 0, 0}, h, 0, 0.04, urdf).action;
    };
  EXPECT_EQ(at(1.0, 2.0), ServoAction::kStopHere);
  // As long a step forward is motion, and so is one on the way back with the arm still behind.
  EXPECT_EQ(at(9.0, 1.0), ServoAction::kSend);
  EXPECT_EQ(at(1.0, 9.0), ServoAction::kSend);
  // A short way back (a trajectory turning round) is motion.
  EXPECT_EQ(at(4.0, 2.0), ServoAction::kSend);
  // The arm has caught up with what was sent (the queue ran out): a long step on is motion.
  EXPECT_EQ(at(9.0, 5.05), ServoAction::kSend);
  // One joint going on does not hide another going back.
  ServoHistory two = h;
  two.last_sent_deg = {5, 0, 0, 0, 0, 0};
  EXPECT_NE(
    decide_servo({1, 4.5, 0, 0, 0, 0}, {0, -4, 0, 0, 0, 0}, two, 0, 0.04, urdf).action,
    ServoAction::kSend);
  // Back past the arm and far from it: a jump, whether or not it is under 8.1 deg.
  EXPECT_EQ(at(-2.0, 3.7), ServoAction::kFault);
  h.last_sent_deg = {30, 0, 0, 0, 0, 0};
  EXPECT_EQ(at(10.0, 20.0), ServoAction::kFault);
}

TEST(ServoPolicy, StopsHereWhenTheControllerHoldsAtAReadingHoweverSmallTheWayBack)
{
  // The cancel above with the template's 68 deg/s: 1.4 deg back is within 2.72 deg per ServoJ,
  // so the step check alone would send it and drive the arm on and then back (Codex, on #6).
  ServoLimits fast = kLimits;
  fast.largest_step_deg_s = 68.0;
  ServoHistory h;
  h.any_sent = true;
  h.first_sent_id = 100;
  h.last_sent_id = 110;
  h.last_sent_deg = {4.4, 0, 0, 0, 0, 0};
  const std::array<double, 6> measured{3.3, 0, 0, 0, 0, 0};
  const std::array<double, 6> held{3.0, 0, 0, 0, 0, 0};
  const bool moving = false;
  EXPECT_EQ(
    decide_servo(held, measured, h, 110, 0.04, fast, ReadingMatch::kHeld, moving).action,
    ServoAction::kStopHere);
  // A reading only this cycle may be a new goal starting from the state: wait a tick.
  EXPECT_EQ(
    decide_servo(held, measured, h, 110, 0.04, fast, ReadingMatch::kFirstCycle, moving).action,
    ServoAction::kHold);
  // Also a tiny way back, at 30 deg/s.
  ServoHistory near = h;
  near.last_sent_deg = {3.1, 0, 0, 0, 0, 0};
  EXPECT_EQ(
    decide_servo(held, measured, near, 110, 0.04, kLimits, ReadingMatch::kHeld, moving).action,
    ServoAction::kStopHere);
  // The hold is the last point sent, with ServoJ still queued (0 -> 1 -> 0 sent, the arm at 0):
  // "unchanged" would let the queue drive the arm to 1 and back (Codex, on #6).
  ServoHistory back = h;
  back.last_sent_deg = {3.0, 0, 0, 0, 0, 0};
  EXPECT_EQ(
    decide_servo(held, held, back, 108, 0.04, fast, ReadingMatch::kHeld, true).action,
    ServoAction::kStopHere);
  // At rest with nothing queued: not a stop (a trajectory may begin with a pause at the state).
  EXPECT_EQ(
    decide_servo(held, held, back, 110, 0.04, fast, ReadingMatch::kHeld, true).action,
    ServoAction::kHold);
  // Nor is anything sent back to the hold: the queue ran out at 4.0 before this tick looked.
  ServoHistory ran_out = back;
  ran_out.last_sent_deg = {4.0, 0, 0, 0, 0, 0};
  EXPECT_EQ(
    decide_servo(held, {4.0, 0, 0, 0, 0, 0}, ran_out, 110, 0.04, fast, ReadingMatch::kHeld, true)
    .action,
    ServoAction::kHold);
  // Nothing sent yet (activation, or a resume): the controller holds at the state, nothing is
  // queued, there is nothing to stop.
  ServoHistory fresh;
  fresh.last_sent_deg = {3.0, 0, 0, 0, 0, 0};
  EXPECT_EQ(
    decide_servo(held, held, fresh, 0, 0.04, fast, ReadingMatch::kHeld, moving).action,
    ServoAction::kHold);
  // Nor is a hold a destination: the controller copied a reading of 3.05, the arm is read back
  // at 3.0, and 0.05 deg is within a step, but nothing is sent there (Codex, on #6).
  EXPECT_EQ(
    decide_servo({3.05, 0, 0, 0, 0, 0}, {3.0, 0, 0, 0, 0, 0}, fresh, 0, 0.04, fast,
      ReadingMatch::kHeld, true).action,
    ServoAction::kHold);
  EXPECT_EQ(
    decide_servo({3.5, 0, 0, 0, 0, 0}, held, fresh, 0, 0.04, fast,
      ReadingMatch::kFirstCycle).action,
    ServoAction::kHold);
  // Once the command moves on from the reading, it is followed.
  EXPECT_EQ(
    decide_servo({3.5, 0, 0, 0, 0, 0}, held, fresh, 0, 0.04, fast, ReadingMatch::kNo).action,
    ServoAction::kSend);
}

TEST(ReadingMatcher, TellsAHoldFromANewGoalStartingAtTheState)
{
  ReadingMatcher m;
  const std::array<double, 6> a{0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  std::array<double, 6> b = a;
  b[0] += 0.01;
  std::array<double, 6> c = b;
  c[0] += 0.01;
  m.saw(a);
  m.saw(b);
  // A trajectory point is no reading.
  std::array<double, 6> elsewhere = c;
  elsewhere[0] += 0.003;
  EXPECT_EQ(m.classify(elsewhere), ReadingMatch::kNo);
  // A hold at the state of the cycle before (a cancel): first cycle, then held while it stays,
  // even when newer readings came in meanwhile.
  EXPECT_EQ(m.classify(a), ReadingMatch::kFirstCycle);
  m.saw(c);
  EXPECT_EQ(m.classify(a), ReadingMatch::kHeld);
  EXPECT_EQ(m.classify(a), ReadingMatch::kHeld);
  // A new goal: the state for one cycle, then on.
  EXPECT_EQ(m.classify(c), ReadingMatch::kFirstCycle);
  EXPECT_EQ(m.classify(elsewhere), ReadingMatch::kNo);
  EXPECT_EQ(m.classify(elsewhere), ReadingMatch::kNo);
  // Within 1e-9 rad only.
  std::array<double, 6> almost = b;
  almost[3] += 1e-10;
  EXPECT_EQ(m.classify(almost), ReadingMatch::kFirstCycle);
  almost[3] += 1e-8;
  EXPECT_EQ(m.classify(almost), ReadingMatch::kNo);
  // Readings fall out after eight cycles.
  for (int i = 0; i < 8; ++i) {m.saw(c);}
  EXPECT_EQ(m.classify(a), ReadingMatch::kNo);
  m.reset();
  EXPECT_EQ(m.classify(c), ReadingMatch::kNo);
}

TEST(ServoPolicy, SendsNothingWhileParkedAndResumesWhenTheCommandLeaves)
{
  ServoHistory h;
  h.parked = true;
  h.parked_command_deg = {3.0, 0, 0, 0, 0, 0};
  h.last_sent_deg = {4.4, 0, 0, 0, 0, 0};
  const std::array<double, 6> measured{3.4, 0, 0, 0, 0, 0};
  EXPECT_EQ(
    decide_servo({3.0, 0, 0, 0, 0, 0}, measured, h, 0, 0.04, kLimits).action, ServoAction::kHold);
  EXPECT_EQ(
    decide_servo({3.41, 0, 0, 0, 0, 0}, measured, h, 0, 0.04, kLimits).action, ServoAction::kResume);
  // Not when the new command is itself a reading: another hold (a goal cancelled while the arm
  // was being stopped) or a goal's first sample. It waits for a command that moves on.
  EXPECT_EQ(
    decide_servo({3.35, 0, 0, 0, 0, 0}, measured, h, 0, 0.04, kLimits, ReadingMatch::kHeld).action,
    ServoAction::kHold);
  EXPECT_EQ(
    decide_servo({3.4, 0, 0, 0, 0, 0}, measured, h, 0, 0.04, kLimits, ReadingMatch::kFirstCycle)
    .action,
    ServoAction::kHold);
}

TEST(ServoPolicy, FaultsWhenTheControllerRunsSomethingItWasNotSentByThisDriver)
{
  ServoHistory h;
  h.any_sent = true;
  h.last_sent_id = 110;
  h.last_sent_deg = {0.5, 0, 0, 0, 0, 0};
  EXPECT_EQ(decide_servo({0.6, 0, 0, 0, 0, 0}, Z, h, 111, 0.04, kLimits).action, ServoAction::kFault);
  // Also while holding the same target, and while parked.
  EXPECT_EQ(decide_servo({0.5, 0, 0, 0, 0, 0}, Z, h, 111, 0.04, kLimits).action, ServoAction::kFault);
  h.parked = true;
  h.parked_command_deg = {0.5, 0, 0, 0, 0, 0};
  EXPECT_EQ(decide_servo({0.5, 0, 0, 0, 0, 0}, Z, h, 111, 0.04, kLimits).action, ServoAction::kFault);
}

namespace
{
using namespace std::chrono_literals;
const CommandPath::TimePoint kStart{1000s};

// 10 deg/s on J1, written every 8 ms from kStart up to `until`.
void write_until(CommandPath & path, CommandPath::TimePoint & written, CommandPath::TimePoint until)
{
  for (; written <= until; written += 8ms) {
    path.add(written, {10.0 * std::chrono::duration<double>(written - kStart).count(), 0, 0, 0, 0, 0});
  }
}
}  // namespace

TEST(CommandPath, StepsRunAtTheCommandedSpeedWhateverTheTicksPhaseAndAfterAFullQueue)
{
  for (auto phase : {0ms, 3ms, 7ms}) {
    CommandPath path;
    auto written = kStart;
    double last_deg = 0.0;
    int sent = 0;
    for (int tick = 5; tick < 200; ++tick) {
      // Ticks 1 ms early, on time and 1 ms late in turn: 4, 5 or 6 writes in between.
      write_until(path, written, kStart + phase + tick * 40ms + std::chrono::milliseconds(tick % 3 - 1));
      if (tick % 50 == 20 || tick % 50 == 21) {continue;}  // the queue was full, twice in a row
      auto step = path.next(0.04, kLimits);
      ASSERT_TRUE(step);
      path.sent(step->at);
      if (++sent > 1) {
        EXPECT_NEAR((step->command_deg[0] - last_deg) / step->t_s, 10.0, 1.01) << "tick " << tick;
      }
      last_deg = step->command_deg[0];
    }
    // Never left behind: the margin (20 ms) plus what is still being made up.
    EXPECT_NEAR(10.0 * std::chrono::duration<double>(written - kStart).count(), last_deg, 1.2);
  }
}

TEST(CommandPath, ReachesTheEndExactlyAndStartsAnewAfterAHold)
{
  CommandPath path;
  EXPECT_FALSE(path.next(0.04, kLimits));
  for (int i = 0; i <= 100; ++i) {path.add(kStart + i * 8ms, {std::min(i, 20) * 0.08, 0, 0, 0, 0, 0});}
  auto step = path.next(5.0, kLimits);
  ASSERT_TRUE(step);
  EXPECT_DOUBLE_EQ(step->command_deg[0], 1.6);
  EXPECT_DOUBLE_EQ(step->t_s, 0.08);  // after standing still the first step lasts 2T
  path.sent(step->at);
  path.held();
  EXPECT_DOUBLE_EQ(path.next(5.0, kLimits)->t_s, 0.08);
  path.clear();
  EXPECT_FALSE(path.next(0.04, kLimits));
}

TEST(ServoPolicy, SaysWhichCommandsCannotBeFollowed)
{
  ServoLimits limits = kLimits;
  limits.min_deg[0] = -90.0;
  limits.max_deg[0] = 90.0;
  EXPECT_TRUE(can_be_followed({90, 0, 0, 0, 0, 0}, limits));
  EXPECT_FALSE(can_be_followed({90.1, 0, 0, 0, 0, 0}, limits));
  // As it is written: what is refused here is refused by decide_servo too, never sent.
  EXPECT_TRUE(can_be_followed({90.00001, 0, 0, 0, 0, 0}, limits));
  EXPECT_FALSE(can_be_followed({90.0001, 0, 0, 0, 0, 0}, limits));
  EXPECT_FALSE(can_be_followed({-90.1, 0, 0, 0, 0, 0}, limits));
  EXPECT_FALSE(can_be_followed({0, 0, 0, 0, 0, NAN}, limits));
}

TEST(CommandPath, AStepOfThePathBeforeDoesNotPlaceTheNewOne)
{
  CommandPath path;
  for (int i = 0; i <= 10; ++i) {path.add(kStart + i * 8ms, {5, 0, 0, 0, 0, 0});}
  const auto old = path.next(0.04, kLimits);
  path.clear();  // a new goal, while the old step's reply is waited for
  for (int i = 11; i <= 40; ++i) {path.add(kStart + i * 8ms, {i * 0.01, 0, 0, 0, 0, 0});}
  path.sent(old->at);
  EXPECT_EQ(path.next(0.04, kLimits)->at, kStart + 300ms);  // 320 ms less the margin
}

TEST(CommandPath, KeepsAllThatIsNotSentYetHoweverFastItIsWritten)
{
  CommandPath path;
  for (int i = 0; i <= 40; ++i) {path.add(kStart + i * 1ms, {i * 0.01, 0, 0, 0, 0, 0});}
  path.sent(path.next(0.04, kLimits)->at);  // to 20 ms
  for (int i = 41; i <= 240; ++i) {path.add(kStart + i * 1ms, {i * 0.01, 0, 0, 0, 0, 0});}
  const auto step = path.next(0.04, kLimits);  // 200 ms behind: 80 ms at +15 %
  EXPECT_NEAR(step->command_deg[0], (20 + 80 * 1.15) * 0.01, 1e-6);
}

TEST(CommandPath, SaysHowFarBehindItIsAndCatchesUpByAQuarterAtMost)
{
  CommandPath path;
  for (int i = 0; i <= 10; ++i) {path.add(kStart + i * 8ms, {i * 0.08, 0, 0, 0, 0, 0});}
  const auto first = path.next(0.04, kLimits);
  path.sent(first->at);
  for (int i = 11; i <= 60; ++i) {path.add(kStart + i * 8ms, {i * 0.08, 0, 0, 0, 0, 0});}
  const auto step = path.next(0.04, kLimits);  // 400 ms of commands since
  EXPECT_NEAR(step->behind_s, 0.4, 1e-6);
  EXPECT_GT(step->behind_s, CommandPath::kMostBehindPeriods * kLimits.period_s);
  EXPECT_DOUBLE_EQ(step->t_s, 0.08);
  EXPECT_NEAR((step->command_deg[0] - first->command_deg[0]) / step->t_s, 12.5, 1e-3);
}

TEST(CommandPath, TheFirstStepAfterANewGoalLastsAsLongAsThePathItCovers)
{
  // 20 deg/s, 1.5 times below the limit. A goal's first cycle (a reading) empties the path in
  // motion; the step after it starts at the point last sent, the margin behind the newest.
  CommandPath path;
  auto add = [&path](int from, int to) {
      for (int i = from; i <= to; ++i) {path.add(kStart + i * 8ms, {i * 0.16, 0, 0, 0, 0, 0});}
    };
  add(0, 10);
  const auto before = path.next(0.04, kLimits);  // to 60 ms
  path.sent(before->at);
  path.clear();
  add(15, 15);  // 120 ms
  const auto step = path.next(0.04, kLimits);
  EXPECT_DOUBLE_EQ(step->t_s, 0.04);
  EXPECT_NEAR(step->spans_s, 0.06, 1e-9);
  ServoHistory h;
  h.any_sent = true;
  h.first_sent_id = h.last_sent_id = 100;
  h.last_sent_deg = before->command_deg;
  const auto measured = before->command_deg;
  // A cycle's jitter over the 1.2 deg of 40 ms: no fault, and no faster than the path.
  auto command = step->command_deg;
  command[0] += 0.01;
  const auto d = decide_servo(
    command, measured, h, 100, step->t_s, kLimits, ReadingMatch::kNo, false, step->spans_s);
  ASSERT_EQ(d.action, ServoAction::kSend) << d.why;
  EXPECT_DOUBLE_EQ(d.t_s, 0.06);
  // Faster than the limit over that time too: refused as ever.
  command[0] = before->command_deg[0] + 1.81;
  EXPECT_EQ(
    decide_servo(
      command, measured, h, 100, step->t_s, kLimits, ReadingMatch::kNo, false,
      step->spans_s).action, ServoAction::kFault);
  // A command that stood still: the time it stood is no part of the step that starts again.
  path.sent(step->at);
  path.held();
  add(60, 62);
  EXPECT_DOUBLE_EQ(path.next(0.04, kLimits)->spans_s, 0.0);
  path.sent(path.next(0.04, kLimits)->at);
  // After a stop the arm is not where the last step went: that step says nothing of the next.
  path.forget();
  add(63, 63);
  EXPECT_DOUBLE_EQ(path.next(0.04, kLimits)->spans_s, 0.0);
}

TEST(ServoPolicy, AStepBackToTheArmIsAStopHoweverLongThePathItCovers)
{
  ServoHistory h;
  h.any_sent = true;
  h.first_sent_id = 100;
  h.last_sent_id = 101;
  h.last_sent_deg = {5, 0, 0, 0, 0, 0};
  for (double spans_s : {0.0, 0.06, 0.08}) {
    EXPECT_EQ(
      decide_servo(
        {3.6, 0, 0, 0, 0, 0}, {3.5, 0, 0, 0, 0, 0}, h, 100, 0.04, kLimits, ReadingMatch::kNo,
        false, spans_s).action, ServoAction::kStopHere) << spans_s;
  }
}
