// Nova2sSystem against the fake controller: the whole lifecycle, with faults injected.
#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <thread>

#include "description.hpp"
#include "fake_nova2s.hpp"
#include "nova2s_driver/nova2s_system.hpp"
#include "nova2s_driver/tcp_socket.hpp"

using namespace nova2s_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;
double rad(double deg) {return deg * kPi / 180.0;}

class Nova2sSystemTest : public ::testing::Test
{
protected:
  void TearDown() override
  {
    hw.reset();
    // On every path: none of a person's acts.
    for (const char * never :
      {"EnableRobot", "DisableRobot", "ClearError", "RequestControl", "PowerOn"})
    {
      EXPECT_EQ(fake.count(never), 0u) << never;
    }
  }

  CallbackReturn init(const ParamMap & params, const int (&axes)[6] = {1, 2, 3, 4, 5, 6})
  {
    hw = std::make_unique<Nova2sSystem>();
    const bool read_only = params.count("read_only") && params.at("read_only") == "true";
    auto r = hw->on_init(description(params, axes, true, !read_only));
    if (r != CallbackReturn::SUCCESS) {return r;}
    states = hw->export_state_interfaces();
    commands = hw->export_command_interfaces();
    return r;
  }

  CallbackReturn init_commanding() {return init(commanding_params(dp(), fp()));}
  int dp() {return fake.dashboard_port();}
  int fp() {return fake.feedback_port();}

  bool activate()
  {
    return hw->on_configure(state) == CallbackReturn::SUCCESS &&
           hw->on_activate(state) == CallbackReturn::SUCCESS;
  }

  double state_of(const std::string & name)
  {
    for (auto & s : states) {
      if (s.get_name() == name) {return s.get_value();}
    }
    return NAN;
  }

  // Runs the controller manager's loop at 125 Hz for `how_long`, commanding `command(t)`
  // degrees on joint1 (others at their start), t in seconds since the FIRST run of the test.
  // Returns the first ERROR, or OK.
  return_type run(std::chrono::milliseconds how_long, std::function<double(double)> command)
  {
    const auto began = std::chrono::steady_clock::now();
    if (!first_run_) {first_run_ = began;}
    auto next = began;
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    while (std::chrono::steady_clock::now() - began < how_long) {
      if (hw->read(time, period) != return_type::OK) {return return_type::ERROR;}
      double t =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - *first_run_).count();
      if (command) {commands[0].set_value(rad(command(t)));}
      if (hw->write(time, period) != return_type::OK) {return return_type::ERROR;}
      next += 8ms;
      std::this_thread::sleep_until(next);
    }
    return return_type::OK;
  }

  FakeNova2s fake;
  std::unique_ptr<Nova2sSystem> hw;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State state;
  std::optional<std::chrono::steady_clock::time_point> first_run_;
};

// A 20 deg/s ramp of joint1 from 0 to 5 degrees, then held.
double ramp(double t) {return std::min(5.0, 20.0 * t);}
}  // namespace

TEST_F(Nova2sSystemTest, RefusesToConfigureAnotherModel)
{
  fake.knobs.robot_type = 101;  // Nova2
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
  EXPECT_EQ(fake.sentences().size(), 0u);
}

TEST_F(Nova2sSystemTest, ReconfiguringJudgesTheControllerNowOnTheEndNotTheOneBefore)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_cleanup(state), CallbackReturn::SUCCESS);
  fake.knobs.robot_type = 101;
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
}

TEST_F(Nova2sSystemTest, RefusesToConfigureWhenTheCommandPortIsTaken)
{
  TcpSocket other;
  std::string why;
  ASSERT_TRUE(other.connect("127.0.0.1", fake.dashboard_port(), 1000, &why));
  std::this_thread::sleep_for(50ms);
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::FAILURE);
}

// Configured outside TCP/IP mode (the dashboard's ~/request_control leaves it, Codex on #11),
// never activated there: nothing is servoed on a controller that does nothing it is sent.
TEST_F(Nova2sSystemTest, ConfiguresButRefusesToActivateOutsideTcpControlMode)
{
  fake.knobs.not_tcp_mode = true;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_activate(state), CallbackReturn::FAILURE);
  EXPECT_EQ(fake.count("ServoJ"), 0u);
}

TEST_F(Nova2sSystemTest, RefusesToActivateADisabledArmAndSendsNothingToChangeIt)
{
  fake.set_mode(4);
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_activate(state), CallbackReturn::FAILURE);
  EXPECT_EQ(fake.sentences(), std::vector<std::string>{"RobotMode()"});
}

TEST_F(Nova2sSystemTest, ReportsTheControllersAnglesThroughTheJointMap)
{
  fake.set_q_deg({10, 20, 30, 40, 50, 60});
  ASSERT_EQ(
    init(commanding_params(dp(), fp()), {2, 1, 3, 4, 5, 6}),
    CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(50ms, nullptr), return_type::OK);
  EXPECT_NEAR(state_of("joint1/position"), rad(20), 1e-9);
  EXPECT_NEAR(state_of("joint2/position"), rad(10), 1e-9);
  EXPECT_NEAR(state_of("joint6/position"), rad(60), 1e-9);
  // The first command is where the arm is: nothing jumps, nothing is sent.
  EXPECT_NEAR(commands[0].get_value(), rad(20), 1e-9);
  EXPECT_EQ(fake.count("ServoJ"), 0u);
}

TEST_F(Nova2sSystemTest, FollowsAMovingCommandAndSendsNothingWhileItIsHeld)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(600ms, ramp), return_type::OK) << hw->fault();
  const auto sent = fake.count("ServoJ");
  EXPECT_GE(sent, 6u);
  ASSERT_EQ(run(400ms, ramp), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("ServoJ"), sent) << "an unchanged command was streamed";
  EXPECT_NEAR(fake.q_deg()[0], 5.0, 1e-3);
  EXPECT_NEAR(state_of("joint1/position"), rad(5.0), 1e-4);
  for (const auto & s : fake.sentences()) {
    if (s.rfind("ServoJ(", 0) != 0) {continue;}
    // t is the time since the previous ServoJ, between T and 2T.
    auto at = s.find(",t=");
    ASSERT_NE(at, std::string::npos) << s;
    const double t = std::stod(s.substr(at + 3));
    EXPECT_GE(t, 0.040) << s;
    EXPECT_LE(t, 0.080) << s;
  }
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(Nova2sSystemTest, SendsACommandToTheMappedAxisInItsOwnSense)
{
  ASSERT_EQ(init(commanding_params(dp(), fp()), {2, 1, 3, 4, 5, 6}), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(1000ms, ramp), return_type::OK) << hw->fault();
  EXPECT_NEAR(fake.q_deg()[1], 5.0, 1e-3);
  EXPECT_NEAR(fake.q_deg()[0], 0.0, 1e-3);
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(Nova2sSystemTest, RefusesAStepLongerThanTheLimitAndNeverSendsIt)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(run(300ms, [](double) {return 10.0;}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("J1"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("ServoJ"), 0u);
  EXPECT_EQ(fake.q_deg()[0], 0.0);
}

TEST_F(Nova2sSystemTest, StopsWhenAStepTooLongComesMidMotion)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(
    run(800ms, [](double t) {return t < 0.2 ? 20.0 * t : 30.0;}), return_type::ERROR);
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_FALSE(fake.running());
  EXPECT_LT(fake.q_deg()[0], 5.0);
}

TEST_F(Nova2sSystemTest, StopsAndNeverResendsWhenServoJIsNotAnswered)
{
  fake.knobs.swallow_servoj_after = 3;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(run(1000ms, ramp), return_type::ERROR);
  EXPECT_NE(hw->fault().find("no reply"), std::string::npos) << hw->fault();
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(fake.count("ServoJ"), 4u) << "the unanswered ServoJ was followed by another";
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_FALSE(fake.running());
  EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u) << "the stop owed was sent once";
}

// The controller itself says nothing for a moment about every 50 s: on the real arm 30004 was
// silent for 35-66 ms and a ServoJ was not answered within 40 ms (2026-12-31).
struct ControllerPause
{
  const char * reply_timeout_ms;
  const char * stale_after_ms;
  const char * fault;  // "" goes on
};

class Nova2sControllerPause : public Nova2sSystemTest,
  public ::testing::WithParamInterface<ControllerPause> {};

TEST_P(Nova2sControllerPause, IsRiddenOutOnlyWithinBothWaits)
{
  auto params = commanding_params(dp(), fp());
  params["reply_timeout_ms"] = GetParam().reply_timeout_ms;
  params["stale_after_ms"] = GetParam().stale_after_ms;
  fake.knobs.pause_on_servoj = 5;
  fake.knobs.pause_reply_ms = 75;
  fake.knobs.pause_feedback_ms = 66;
  ASSERT_EQ(init(params), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  const auto ran = run(1200ms, [](double t) {return std::min(10.0, 20.0 * t);});
  EXPECT_EQ(fake.knobs.pauses, 1) << "the pause never came";
  if (*GetParam().fault) {
    EXPECT_EQ(ran, return_type::ERROR);
    EXPECT_NE(hw->fault().find(GetParam().fault), std::string::npos) << hw->fault();
    EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
    return;
  }
  EXPECT_EQ(ran, return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 0u);
  EXPECT_NEAR(fake.q_deg()[0], 10.0, 1e-3) << "the whole path was not driven";
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
}

INSTANTIATE_TEST_SUITE_P(
  Waits, Nova2sControllerPause, ::testing::Values(
    ControllerPause{"100", "100", ""},
    ControllerPause{"40", "100", "no reply to ServoJ"},
    ControllerPause{"100", "50", "ms old"}));

TEST_F(Nova2sSystemTest, ALongerWaitStillStopsAndTheArmGoesNoFurtherThanItsQueue)
{
  auto params = commanding_params(dp(), fp());
  params["reply_timeout_ms"] = "100";
  fake.knobs.swallow_servoj_after = 3;
  ASSERT_EQ(init(params), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(run(1000ms, [](double t) {return std::min(15.0, 20.0 * t);}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("within 100 ms"), std::string::npos) << hw->fault();
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(fake.count("ServoJ"), 4u) << "the unanswered ServoJ was followed by another";
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_FALSE(fake.running());
  // Four ServoJ of at most 2T (80 ms) at 20 deg/s.
  EXPECT_LE(fake.q_deg()[0], 4 * 0.080 * 20.0 + 0.1);
  EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
}

TEST_F(Nova2sSystemTest, SaysWhenTheFirmwareDoesNotKnowServoJ)
{
  fake.knobs.servoj_error_id = -10000;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(run(500ms, ramp), return_type::ERROR);
  EXPECT_NE(hw->fault().find("V4.5.0"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("ServoJ"), 1u);
}

TEST_F(Nova2sSystemTest, ReportsErrorWhenTheFeedbackGoesQuietAndStops)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  fake.knobs.feedback_paused = true;
  const auto quiet = std::chrono::steady_clock::now();
  EXPECT_EQ(run(500ms, ramp), return_type::ERROR);
  const auto noticed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - quiet).count();
  EXPECT_LT(noticed_ms, 50 + 8 + 16) << "stale_after_ms is 50";
  EXPECT_NE(hw->fault().find("ms old"), std::string::npos) << hw->fault();
  // Nothing downstream may read the last position as the arm's.
  EXPECT_TRUE(std::isnan(state_of("joint1/position")));
  EXPECT_TRUE(std::isnan(state_of("joint1/velocity")));
  EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_TRUE(std::isnan(state_of("joint6/position")));
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(fake.count("Stop"), 1u);
  // Nobody can SEE it stop without the feedback, and it is not said to have.
}

TEST_F(Nova2sSystemTest, SendsNothingIntoAnAlarm)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, ramp), return_type::OK) << hw->fault();
  fake.raise_alarm();
  EXPECT_EQ(run(300ms, ramp), return_type::ERROR);
  EXPECT_NE(hw->fault().find("alarm"), std::string::npos) << hw->fault();
  const auto servoj = fake.count("ServoJ");
  EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 0u);
  EXPECT_EQ(fake.count("ServoJ"), servoj);
}

TEST_F(Nova2sSystemTest, FaultsWhenSomethingElseMovesTheArm)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(400ms, ramp), return_type::OK) << hw->fault();
  // A command this driver did not send gets a later queue id, and it is seen while the
  // driver holds its target. (Not when the driver's next ServoJ is accepted first: then the
  // driver's id is the later one. docs/nova2s-driver-design.md §9.)
  fake.move_by_itself({6, 0, 0, 0, 0, 0}, 0.5);
  EXPECT_EQ(run(300ms, ramp), return_type::ERROR);
  EXPECT_NE(hw->fault().find("something else"), std::string::npos) << hw->fault();
}

TEST_F(Nova2sSystemTest, ACancelHoldingJustBehindStopsTheArmInsteadOfDrivingItBack)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  // What joint_trajectory_controller does on a cancel: hold at the MEASURED position, which
  // is behind what was already queued. Here less than one period's travel behind, within the
  // step limit: still a stop, not a way back (Codex, on #6; before, it was driven back).
  const double held_deg = state_of("joint1/position") * 180.0 / kPi;
  const auto servoj = fake.count("ServoJ");
  ASSERT_EQ(run(300ms, [&](double) {return held_deg;}), return_type::OK) << hw->fault();
  // Stopped, or (when the queue had run out by the time the servo thread looked) left at rest
  // where it ended: never driven back.
  EXPECT_LE(fake.count("Stop"), 1u);
  EXPECT_LE(fake.count("ServoJ"), servoj + 1) << "the arm was driven back to the held command";
  EXPECT_GT(fake.q_deg()[0], held_deg);
  // Not even one ServoJ goes back: the ramp only rises, so every target is above the last.
  double last_deg = -1e9;
  for (const auto & s : fake.sentences()) {
    if (s.rfind("ServoJ(", 0) != 0) {continue;}
    const double target_deg = std::stod(s.substr(7));
    EXPECT_GE(target_deg, last_deg) << "a ServoJ went back: " << s;
    last_deg = target_deg;
  }
}

TEST_F(Nova2sSystemTest, AShortHoldIsStoppedEvenWhenTheNextGoalMovesOnBeforeTheServoLooks)
{
  // A cancel, then at once the next goal: the hold lasts two controller cycles (16 ms), less
  // than one servo period. It still stops what was queued (Codex, on #6). The feedback is 40 ms
  // old, so the arm still reads as moving when the servo thread looks.
  fake.knobs.feedback_lag_ms = 40;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double held_deg = state_of("joint1/position") * 180.0 / kPi;
  ASSERT_EQ(run(16ms, [&](double) {return held_deg;}), return_type::OK) << hw->fault();
  // The next goal starts from the state, as the controller's does.
  double from_s = -1.0;
  double from_deg = 0.0;
  ASSERT_EQ(
    run(600ms, [&](double t) {
      if (from_s < 0.0) {
        from_s = t;
        from_deg = state_of("joint1/position") * 180.0 / kPi;
      }
      return from_deg + 5.0 * (t - from_s);
    }), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_GT(fake.q_deg()[0], from_deg + 1.0);
}

TEST_F(Nova2sSystemTest, AfterAShortHoldTheNextGoalsEndIsStillReached)
{
  // The same, with a next goal that is at its end at once: the stop parks at the hold, so the
  // end is a new command and is followed (Codex, on #6: it was parked at the end and never sent).
  fake.knobs.feedback_lag_ms = 40;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double held_deg = state_of("joint1/position") * 180.0 / kPi;
  ASSERT_EQ(run(16ms, [&](double) {return held_deg;}), return_type::OK) << hw->fault();
  const double end_deg = held_deg + 2.0;  // beyond where the queue had carried the arm, within a step
  ASSERT_EQ(run(800ms, [&](double) {return end_deg;}), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_NEAR(fake.q_deg()[0], end_deg, 1e-3);
}

TEST_F(Nova2sSystemTest, ANewGoalStartingFromTheStateIsFollowedWithoutAStop)
{
  // A preempting goal (a jog's next segment): its first sample is the state the controller
  // read, for one cycle, then it moves on. That is no hold.
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  // The servo thread looks every 40 ms and the reading lasts one 8 ms cycle: many goals, so
  // that it is seen (a wrong stop on it would show as a Stop()).
  for (int k = 0; k < 25; ++k) {
    bool first = true;
    double from_deg = 0.0;
    ASSERT_EQ(
      run(24ms, [&](double t) {
        if (first) {
          first = false;
          from_deg = state_of("joint1/position") * 180.0 / kPi;
          return from_deg;
        }
        return std::min(15.0, 20.0 * t);
      }), return_type::OK) << hw->fault();
  }
  EXPECT_EQ(fake.count("Stop"), 0u);
  EXPECT_GT(fake.q_deg()[0], 6.0);
}

TEST_F(Nova2sSystemTest, ACancelHoldingFurtherBehindStopsTheArmWithoutAnErrorAndTheNextGoalRuns)
{
  // The same, with the measured state further behind what was sent: in the bringup against
  // the fake on 2026-11-05 the controller held 1.33 deg behind. Here the feedback reports the
  // arm as it was 80 ms ago. Going back there in one ServoJ would be faster than the limit;
  // it is a stop that was meant.
  fake.knobs.feedback_lag_ms = 80;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double held_deg = state_of("joint1/position") * 180.0 / kPi;
  ASSERT_EQ(run(300ms, [&](double) {return held_deg;}), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_FALSE(fake.running());
  const auto servoj = fake.count("ServoJ");
  const double stopped_at_deg = fake.q_deg()[0];
  ASSERT_EQ(run(300ms, [&](double) {return held_deg;}), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("ServoJ"), servoj) << "the arm was driven back to the held command";
  EXPECT_EQ(fake.q_deg()[0], stopped_at_deg);
  // The next goal starts from the measured state, as the controller's does.
  const double t0 = 0.8;
  ASSERT_EQ(
    run(300ms, [&](double t) {return stopped_at_deg - 10.0 * (t - t0);}), return_type::OK)
    << hw->fault();
  EXPECT_GT(fake.count("ServoJ"), servoj);
  EXPECT_LT(fake.q_deg()[0], stopped_at_deg - 1.0);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(Nova2sSystemTest, ACancelWhoseStopIsRefusedIsAnError)
{
  fake.knobs.feedback_lag_ms = 80;
  fake.knobs.stop_error_id = -1;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double held_deg = state_of("joint1/position") * 180.0 / kPi;
  // The queue runs out and the arm comes to rest anyway; that is not the stop that was asked.
  EXPECT_EQ(run(1500ms, [&](double) {return held_deg;}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("not seen at rest"), std::string::npos) << hw->fault();
}

TEST_F(Nova2sSystemTest, ASlowRampPastTheTravelStopsTheArmAtTheEdge)
{
  // joint1 may travel [-150, 150]. The ramp is slow: every step is within the limit.
  fake.set_q_deg({-148, 0, 0, 0, 0, 0});
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  EXPECT_EQ(run(800ms, [](double t) {return -148.0 - 10.0 * t;}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("outside its travel"), std::string::npos) << hw->fault();
  std::this_thread::sleep_for(100ms);
  EXPECT_GE(fake.q_deg()[0], -150.0 - 1e-6);
  for (const auto & s : fake.sentences()) {
    if (s.rfind("ServoJ(", 0) != 0) {continue;}
    EXPECT_GE(std::stod(s.substr(7)), -150.0 - 1e-6) << s;
  }
}

TEST_F(Nova2sSystemTest, RefusesToActivateAnArmOutsideItsTravel)
{
  fake.set_q_deg({0, 0, 0, 151, 0, 0});
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_activate(state), CallbackReturn::FAILURE);
}

TEST_F(Nova2sSystemTest, ACommandQueuedBetweenTwoOfOursIsSeen)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, ramp), return_type::OK) << hw->fault();
  // Queued behind ours while the driver keeps streaming: the next id of ours skips one.
  fake.move_by_itself(fake.q_deg(), 0.01);
  EXPECT_EQ(run(300ms, ramp), return_type::ERROR);
  EXPECT_NE(hw->fault().find("something else"), std::string::npos) << hw->fault();
}

TEST_F(Nova2sSystemTest, AStopNotConfirmedIsNotForgottenUntilConfiguredAgain)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(150ms, ramp), return_type::OK) << hw->fault();
  fake.knobs.stop_error_id = -1;
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(300ms);  // the queue runs out; the arm is at rest anyway
  EXPECT_EQ(hw->on_activate(state), CallbackReturn::FAILURE);
  fake.knobs.stop_error_id = 0;
  ASSERT_EQ(hw->on_cleanup(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(hw->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(hw->on_activate(state), CallbackReturn::SUCCESS);
}

TEST_F(Nova2sSystemTest, StopsWhenTheControllerManagerStopsWriting)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(150ms, ramp), return_type::OK) << hw->fault();
  // The loop stalls; the feedback goes on.
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_NE(hw->fault().find("has not written"), std::string::npos) << hw->fault();
  EXPECT_EQ(run(50ms, ramp), return_type::ERROR);
}

TEST_F(Nova2sSystemTest, ACommandThatIsNotANumberMidMotionStopsTheArm)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(150ms, ramp), return_type::OK) << hw->fault();
  EXPECT_EQ(run(300ms, [](double) {return NAN;}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("not a number"), std::string::npos) << hw->fault();
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_FALSE(fake.running());
}

TEST_F(Nova2sSystemTest, ABadCommandForOneCycleMidMotionStopsTheArm)
{
  // Also in the cycle after a reading, which empties the path (Codex, 2026-12-27).
  for (bool after_reading : {false, true}) {
    ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
    ASSERT_TRUE(activate());
    first_run_.reset();
    const double start_deg = state_of("joint1/position") * 180.0 / kPi;
    const auto stops = fake.count("Stop");
    ASSERT_EQ(run(120ms, [&](double t) {return start_deg + ramp(t);}), return_type::OK);
    int cycle = after_reading ? 0 : 1;
    EXPECT_EQ(
      run(200ms, [&](double t) {
        ++cycle;
        if (cycle == 1) {return state_of("joint1/position") * 180.0 / kPi;}
        if (cycle == 2) {return static_cast<double>(NAN);}
        return start_deg + ramp(t);
      }), return_type::ERROR);
    EXPECT_NE(hw->fault().find("not a number"), std::string::npos) << hw->fault();
    std::this_thread::sleep_for(100ms);  // the servo thread sends it after the ERROR
    EXPECT_EQ(fake.count("Stop"), stops + 1);
    hw.reset();
  }
}

TEST_F(Nova2sSystemTest, ACommandWrittenWhileResumingDoesNotBringBackTheOldPlace)
{
  // Parked on a command well behind the arm, then a command near the arm: the first step of the
  // resume is held just before its last check until another command is written, so it is not sent
  // and is judged again. It was then judged along the path, whose points of the last 20 ms are
  // still the parked command.
  fake.knobs.feedback_lag_ms = 80;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  std::atomic<bool> armed{false};
  std::atomic<bool> judged{false};
  std::atomic<bool> written{false};
  hw->set_before_last_check_for_test([&] {
      if (!armed.exchange(false)) {return;}
      judged = true;
      const auto until = std::chrono::steady_clock::now() + 50ms;
      while (!written && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(100us);
      }
    });
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double back_deg = state_of("joint1/position") * 180.0 / kPi - 0.3;
  ASSERT_EQ(run(600ms, [&](double) {return back_deg;}), return_type::OK) << hw->fault();
  ASSERT_EQ(fake.count("Stop"), 1u);
  const double start_deg = state_of("joint1/position") * 180.0 / kPi;
  ASSERT_GT(start_deg - back_deg, 1.5);
  const auto before = fake.sentences().size();

  const auto cycle = [&](double deg) {
      rclcpp::Time time(0, 0, RCL_STEADY_TIME);
      rclcpp::Duration period(0, 8000000);
      if (hw->read(time, period) != return_type::OK) {return false;}
      commands[0].set_value(rad(deg));
      return hw->write(time, period) == return_type::OK;
    };
  // One command in four leaves the parked one, until the servo thread's tick meets such a one:
  // whenever that is, the three before it are the parked command.
  armed = true;
  for (int i = 0; i < 200 && !judged; ++i) {
    ASSERT_TRUE(cycle(i % 4 == 3 ? start_deg + 0.1 : back_deg)) << hw->fault();
    const auto next = std::chrono::steady_clock::now() + 8ms;
    while (!judged && std::chrono::steady_clock::now() < next) {
      std::this_thread::sleep_for(100us);
    }
  }
  ASSERT_TRUE(judged);
  ASSERT_TRUE(cycle(start_deg + 0.2)) << hw->fault();
  written = true;

  const double t0 = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - *first_run_).count();
  ASSERT_EQ(
    run(700ms, [&](double t) {return start_deg + std::min(4.0, 0.2 + 10.0 * (t - t0));}),
    return_type::OK) << hw->fault();
  EXPECT_NEAR(fake.q_deg()[0], start_deg + 4.0, 1e-3);
  EXPECT_EQ(fake.count("Stop"), 1u);
  const auto after = fake.sentences();
  for (std::size_t i = before; i < after.size(); ++i) {
    if (after[i].rfind("ServoJ(", 0) != 0) {continue;}
    EXPECT_GE(std::stod(after[i].substr(7)), start_deg - 1e-3) <<
      "back to the old place: " << after[i];
  }
  hw.reset();  // before what the hook refers to
}

TEST_F(Nova2sSystemTest, AStopForAStepBackToTheArmIsNotUndoneByTheSameCommand)
{
  // The command goes back to near the arm over two controller cycles, not to a reading, and
  // stays: the path's point judged may lie on the way there. Stopped once, and that command,
  // unchanged, never resumes (Codex, 2026-12-27).
  // The arm reads 80 ms old, so the way back is over two steps' limit: a stop, for certain.
  fake.knobs.feedback_lag_ms = 80;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double back_deg = state_of("joint1/position") * 180.0 / kPi - 0.3;
  const double from_deg = ramp(0.2);
  int cycle = 0;
  const auto r = run(600ms, [&](double) {
        return ++cycle < 3 ? from_deg + (back_deg - from_deg) * cycle / 3.0 : back_deg;
      });
  ASSERT_EQ(r, return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 1u);
  const auto sentences = fake.sentences();
  auto stop = std::find(sentences.begin(), sentences.end(), "Stop()");
  EXPECT_EQ(
    std::count_if(stop, sentences.end(), [](const std::string & x) {
      return x.rfind("ServoJ(", 0) == 0;
    }), 0) << "resumed on a command that did not change";

  // The next motion starts where the arm is read: nothing from before the stop is sent again.
  const double start_deg = state_of("joint1/position") * 180.0 / kPi;
  const auto before = fake.sentences().size();
  const double t0 = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - *first_run_).count();
  ASSERT_EQ(
    run(700ms, [&](double t) {return start_deg + std::min(4.0, 10.0 * (t - t0));}),
    return_type::OK) << hw->fault();
  EXPECT_NEAR(fake.q_deg()[0], start_deg + 4.0, 1e-3);
  EXPECT_EQ(fake.count("Stop"), 1u);
  double last_deg = -1e9;
  const auto after = fake.sentences();
  for (std::size_t i = before; i < after.size(); ++i) {
    if (after[i].rfind("ServoJ(", 0) != 0) {continue;}
    const double target_deg = std::stod(after[i].substr(7));
    EXPECT_GE(target_deg, last_deg) << "a ServoJ went back: " << after[i];
    last_deg = target_deg;
  }
}

TEST_F(Nova2sSystemTest, DeactivatingMidMotionStopsTheArmAndSeesItAtRest)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(150ms, ramp), return_type::OK) << hw->fault();
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_FALSE(fake.running());
  EXPECT_LT(fake.q_deg()[0], 5.0);
}

// The drag button on the arm (2026-12-31): seen on the real arm on 2026-12-29 as an error whose
// Stop() ended the drag again.
TEST_F(Nova2sSystemTest, YieldsToADragBegunAtTheArmWhileItIsHeldStill)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(600ms, ramp), return_type::OK) << hw->fault();  // moved, then held at 5
  const auto servoj = fake.count("ServoJ");
  ASSERT_GT(servoj, 0u);
  fake.set_dragging(true);
  fake.move_by_itself({8, 0, 0, 0, 0, 0}, 0.2);  // pushed by hand
  ASSERT_EQ(run(400ms, ramp), return_type::OK) << hw->fault();
  EXPECT_NEAR(state_of("joint1/position"), rad(8), 1e-3);  // and still read
  fake.set_dragging(false);
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("ServoJ"), servoj);  // not driven back to 5
  EXPECT_EQ(fake.count("Stop"), 0u);
  // Activated again it holds where the arm is, and follows from there.
  ASSERT_EQ(hw->on_activate(state), CallbackReturn::SUCCESS);
  const double from = std::chrono::duration<double>(
    std::chrono::steady_clock::now() - *first_run_).count();
  auto on = [from](double t) {return 8.0 + std::min(2.0, 20.0 * std::max(0.0, t - from));};
  ASSERT_EQ(run(500ms, on), return_type::OK) << hw->fault();
  EXPECT_NEAR(fake.q_deg()[0], 10.0, 0.01);
}

// Held less than one written step away from what was sent: held, as decide_servo() has it.
TEST_F(Nova2sSystemTest, YieldsToADragWhileHeldWithinTheRoundingOfWhatWasSent)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(600ms, ramp), return_type::OK) << hw->fault();
  // The one step the rounding leaves below hold_epsilon_deg, or the servo sends it: either way
  // the arm is held still and is yielded to.
  auto held = [](double) {return 5.00014;};
  ASSERT_EQ(run(300ms, held), return_type::OK) << hw->fault();
  fake.set_dragging(true);
  EXPECT_EQ(run(200ms, held), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 0u);
}

TEST_F(Nova2sSystemTest, YieldsToADragBeforeAnythingWasSent)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  fake.set_dragging(true);
  ASSERT_EQ(run(300ms, nullptr), return_type::OK) << hw->fault();
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 0u);
  EXPECT_EQ(fake.robot_mode(), 6u);  // still in the person's hand
}

TEST_F(Nova2sSystemTest, ADragBegunMidMotionIsStillAnErrorAndIsStopped)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(120ms, ramp), return_type::OK) << hw->fault();
  fake.set_dragging(true);
  EXPECT_EQ(run(300ms, ramp), return_type::ERROR);
  EXPECT_NE(hw->fault().find("BACKDRIVE"), std::string::npos) << hw->fault();
  EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(Nova2sSystemTest, AMotionCommandedAfterYieldingIsAnErrorAndIsNotSent)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  fake.set_dragging(true);
  ASSERT_EQ(run(200ms, nullptr), return_type::OK) << hw->fault();
  EXPECT_EQ(run(200ms, [](double) {return 2.0;}), return_type::ERROR);
  EXPECT_NE(hw->fault().find("drag"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("ServoJ"), 0u);
}

// CurrentCommandId names the last ServoJ from when it begins (Codex, 2026-12-31).
TEST_F(Nova2sSystemTest, ADragBegunWhileTheLastServoJStillRunsIsAnErrorAndIsStopped)
{
  fake.knobs.servoj_runs_longer_ms = 600;
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  auto one_step = [](double) {return 1.0;};
  ASSERT_EQ(run(250ms, one_step), return_type::OK) << hw->fault();
  ASSERT_EQ(fake.count("ServoJ"), 1u);
  ASSERT_TRUE(fake.running());
  fake.set_dragging(true);
  EXPECT_EQ(run(200ms, one_step), return_type::ERROR);
  EXPECT_EQ(hw->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

// Deactivated before the servo thread's next look at the drag read() already saw.
TEST_F(Nova2sSystemTest, DeactivatingRightAfterADragBeganSendsNoStop)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  std::atomic<bool> hold{false};
  hw->set_before_look_for_test([&] {while (hold) {std::this_thread::sleep_for(1ms);}});
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(600ms, ramp), return_type::OK) << hw->fault();
  hold = true;  // the servo thread looks no more until it is told to end
  std::this_thread::sleep_for(50ms);
  fake.set_dragging(true);
  ASSERT_EQ(run(30ms, ramp), return_type::OK) << hw->fault();
  std::thread release([&] {std::this_thread::sleep_for(50ms); hold = false;});
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  release.join();
  EXPECT_EQ(fake.count("Stop"), 0u);
  EXPECT_EQ(fake.robot_mode(), 6u);
}

// Into drag and out again before the servo thread's next look: still yielded to, nothing is
// sent until activated again (Codex, 2026-12-31).
TEST_F(Nova2sSystemTest, AShortDragIsNotForgotten)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  std::atomic<bool> hold{false};
  hw->set_before_look_for_test([&] {while (hold) {std::this_thread::sleep_for(1ms);}});
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  hold = true;
  std::this_thread::sleep_for(45ms);
  fake.set_dragging(true);
  ASSERT_EQ(run(30ms, nullptr), return_type::OK) << hw->fault();
  fake.set_dragging(false);
  ASSERT_EQ(run(30ms, nullptr), return_type::OK) << hw->fault();
  hold = false;
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  EXPECT_EQ(run(300ms, [](double) {return 1.0;}), return_type::ERROR);
  EXPECT_EQ(fake.count("ServoJ"), 0u);
}

// A drag was seen, and then the arm was disabled: that is what is judged.
TEST_F(Nova2sSystemTest, ADisableRightAfterADragWasSeenIsNotYieldedTo)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  std::atomic<bool> hold{false};
  hw->set_before_look_for_test([&] {while (hold) {std::this_thread::sleep_for(1ms);}});
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  hold = true;
  std::this_thread::sleep_for(45ms);
  fake.set_dragging(true);
  ASSERT_EQ(run(30ms, nullptr), return_type::OK) << hw->fault();
  fake.set_enabled(false);
  std::this_thread::sleep_for(20ms);
  hold = false;
  std::this_thread::sleep_for(20ms);  // the servo thread's look, with no read() between
  EXPECT_NE(hw->fault().find("DISABLED"), std::string::npos) << hw->fault();
}

// The arm was seen at rest after the cancel's Stop(): a drag then needs no other one.
TEST_F(Nova2sSystemTest, ADragBegunRightAfterACancelStoppedTheArmIsYieldedTo)
{
  fake.knobs.feedback_lag_ms = 80;  // as in ACancelHoldingFurtherBehind...: Stop() is sent
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(200ms, ramp), return_type::OK) << hw->fault();
  const double held_deg = state_of("joint1/position") * 180.0 / kPi;
  auto hold = [&](double) {return held_deg;};
  for (int i = 0; i < 40 && fake.count("Stop") == 0; ++i) {
    ASSERT_EQ(run(8ms, hold), return_type::OK) << hw->fault();
  }
  ASSERT_EQ(fake.count("Stop"), 1u);
  while (hw->read(rclcpp::Time(0, 0, RCL_STEADY_TIME), rclcpp::Duration(0, 8000000)) ==
    return_type::OK && fake.running()) {}
  fake.set_dragging(true);
  EXPECT_EQ(run(300ms, hold), return_type::OK) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 1u);
  EXPECT_EQ(fake.robot_mode(), 6u);
}

// One step handed over as the drag begins, and held: not taken for what was held before.
TEST_F(Nova2sSystemTest, AStepCommandedAsTheDragBeginsIsAnError)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  fake.set_dragging(true);
  ASSERT_EQ(run(17ms, nullptr), return_type::OK) << hw->fault();
  EXPECT_EQ(run(200ms, [](double) {return 1.0;}), return_type::ERROR);
  EXPECT_EQ(fake.count("ServoJ"), 0u);
}

TEST_F(Nova2sSystemTest, SomethingElseRunningAfterTheDragIsAnError)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.set_dragging(true);
  ASSERT_EQ(run(200ms, nullptr), return_type::OK) << hw->fault();
  fake.set_dragging(false);
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  fake.move_by_itself({5, 0, 0, 0, 0, 0}, 0.5);  // a pendant jog: RUNNING
  EXPECT_EQ(run(200ms, nullptr), return_type::ERROR);
  EXPECT_NE(hw->fault().find("something else"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 0u);
}

TEST_F(Nova2sSystemTest, AControllerManagerThatStopsWritingWhileYieldedIsAnError)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.set_dragging(true);
  ASSERT_EQ(run(200ms, nullptr), return_type::OK) << hw->fault();
  std::this_thread::sleep_for(300ms);
  EXPECT_NE(hw->fault().find("has not written"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 0u);
}

TEST_F(Nova2sSystemTest, ADisableWhileYieldedIsStillAnError)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  fake.set_dragging(true);
  ASSERT_EQ(run(200ms, nullptr), return_type::OK) << hw->fault();
  fake.set_enabled(false);
  EXPECT_EQ(run(200ms, nullptr), return_type::ERROR);
  EXPECT_NE(hw->fault().find("DISABLED"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 0u);
}

TEST_F(Nova2sSystemTest, AnAlarmWhileYieldedIsStillAnError)
{
  ASSERT_EQ(init_commanding(), CallbackReturn::SUCCESS);
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK) << hw->fault();
  fake.set_dragging(true);
  ASSERT_EQ(run(200ms, nullptr), return_type::OK) << hw->fault();
  fake.raise_alarm();
  EXPECT_EQ(run(200ms, nullptr), return_type::ERROR);
  EXPECT_NE(hw->fault().find("alarm"), std::string::npos) << hw->fault();
  EXPECT_EQ(fake.count("Stop"), 0u);
}

TEST_F(Nova2sSystemTest, ReadOnlyNeverOpensTheCommandPortAndOffersNothingToCommand)
{
  fake.set_q_deg({1, 2, 3, 4, 5, 6});
  ParamMap params{
    {"robot_ip", "127.0.0.1"}, {"feedback_port", std::to_string(fp())},
    {"dashboard_port", std::to_string(dp())}, {"read_only", "true"},
    {"stale_after_ms", "50"}, {"connect_timeout_ms", "2000"}};
  ASSERT_EQ(init(params), CallbackReturn::SUCCESS);
  EXPECT_TRUE(commands.empty());
  ASSERT_TRUE(activate());
  ASSERT_EQ(run(100ms, nullptr), return_type::OK);
  EXPECT_NEAR(state_of("joint3/position"), rad(3), 1e-9);
  // And the command port is still free for somebody else.
  TcpSocket other;
  std::string why;
  ASSERT_TRUE(other.connect("127.0.0.1", fake.dashboard_port(), 1000, &why));
  EXPECT_EQ(hw->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_TRUE(fake.sentences().empty());
}
