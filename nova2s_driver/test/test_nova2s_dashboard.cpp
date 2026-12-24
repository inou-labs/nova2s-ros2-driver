// Nova2sDashboard against the fake controller: power, alarm and IO requests, and the one
// command port shared with the arm (Nova2sSystem).
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>

#include "description.hpp"
#include "fake_nova2s.hpp"
#include "hardware_interface/component_parser.hpp"
#include "nova2s_driver/nova2s_dashboard.hpp"
#include "nova2s_driver/nova2s_system.hpp"

using namespace nova2s_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
ParamMap dashboard_params(int dashboard_port, int feedback_port)
{
  return {
    {"robot_ip", "127.0.0.1"},
    {"dashboard_port", std::to_string(dashboard_port)},
    {"feedback_port", std::to_string(feedback_port)},
    {"connect_timeout_ms", "2000"},
    {"reply_timeout_ms", "200"},
    {"power_timeout_ms", "400"},
    {"stale_after_ms", "50"},
    {"at_rest_below_deg_s", "0.5"},
    {"outputs", "8"},
    {"inputs", "8"},
  };
}

hardware_interface::HardwareInfo dashboard_description(const ParamMap & hardware)
{
  std::string urdf =
    "<?xml version=\"1.0\"?><robot name=\"nova2s\"><link name=\"base_link\"/>"
    "<ros2_control name=\"nova2s_dashboard\" type=\"system\"><hardware>"
    "<plugin>nova2s_driver/Nova2sDashboard</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware></ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

struct Answer
{
  RequestResult result;
  double value;
  double error_id;
};

class DashboardTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    dashboard = std::make_unique<Nova2sDashboard>();
    ASSERT_EQ(
      dashboard->on_init(dashboard_description(
        dashboard_params(fake.dashboard_port(), fake.feedback_port()))),
      CallbackReturn::SUCCESS);
    states = dashboard->export_state_interfaces();
    commands = dashboard->export_command_interfaces();
  }

  void TearDown() override
  {
    stop_arm_loop();
    arm.reset();
    dashboard.reset();
    // Never by any path but the request that asks for it, and at most once each.
    EXPECT_LE(fake.count("RequestControl"), control_asked);
  }

  bool bring_up()
  {
    return dashboard->on_configure(state) == CallbackReturn::SUCCESS &&
           dashboard->on_activate(state) == CallbackReturn::SUCCESS;
  }

  double state_of(const std::string & name)
  {
    for (auto & s : states) {
      if (s.get_interface_name() == name) {return s.get_value();}
    }
    return NAN;
  }

  void command(const std::string & name, double v)
  {
    for (auto & c : commands) {
      if (c.get_interface_name() == name) {(void)c.set_value(v);}
    }
  }

  // Writes the request as a controller would, then runs the loop until it is answered.
  void send(RequestKind kind, int terminal = 0, double value = 0.0)
  {
    ++seq;
    command("request_kind", static_cast<double>(kind));
    command("request_terminal", terminal);
    command("request_value", value);
    command("request_seq", seq);
    cycle();
  }

  void cycle()
  {
    rclcpp::Time time(0, 0, RCL_STEADY_TIME);
    rclcpp::Duration period(0, 8000000);
    dashboard->read(time, period);
    dashboard->write(time, period);
  }

  Answer wait_for(double which)
  {
    const auto until = std::chrono::steady_clock::now() + 3s;
    while (std::chrono::steady_clock::now() < until) {
      cycle();
      if (state_of("request_done") == which) {
        return {static_cast<RequestResult>(static_cast<int>(state_of("request_result"))),
          state_of("request_value"), state_of("request_error_id")};
      }
      std::this_thread::sleep_for(8ms);
    }
    ADD_FAILURE() << "request " << which << " was not answered";
    return {RequestResult::kNone, NAN, NAN};
  }

  // Asked again after a BUSY refusal (the worker may be reading the alarm numbers itself), as a
  // caller would; a test of BUSY itself uses send().
  Answer ask(RequestKind kind, int terminal = 0, double value = 0.0)
  {
    if (kind == RequestKind::kRequestControl) {++control_asked;}
    const auto until = std::chrono::steady_clock::now() + 3s;
    while (true) {
      send(kind, terminal, value);
      while (state_of("request_done") != seq && state_of("request_busy") != seq &&
        std::chrono::steady_clock::now() < until)
      {
        std::this_thread::sleep_for(2ms);
        cycle();
      }
      if (state_of("request_busy") != seq || std::chrono::steady_clock::now() >= until) {
        return wait_for(seq);
      }
      std::this_thread::sleep_for(5ms);
    }
  }

  std::unique_ptr<Nova2sSystem> make_arm(const ParamMap & changed = {})
  {
    auto a = std::make_unique<Nova2sSystem>();
    auto params = commanding_params(fake.dashboard_port(), fake.feedback_port());
    for (const auto & [k, v] : changed) {params[k] = v;}
    EXPECT_EQ(a->on_init(description(params)), CallbackReturn::SUCCESS);
    return a;
  }

  // The controller manager's loop for the arm, on a thread of its own, at 125 Hz: joint1 at
  // `joint1_deg(t)` (t in seconds since start), the others at 0. Stops at the first ERROR.
  void run_arm(std::function<double(double)> joint1_deg)
  {
    arm_states = arm->export_state_interfaces();
    arm_commands = arm->export_command_interfaces();
    arm_running = true;
    arm_loop = std::thread([this, joint1_deg] {
        rclcpp::Time time(0, 0, RCL_STEADY_TIME);
        rclcpp::Duration period(0, 8000000);
        const auto began = std::chrono::steady_clock::now();
        auto next = began;
        while (arm_running) {
          if (arm->read(time, period) != return_type::OK) {arm_error = true; return;}
          const double t =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
          (void)arm_commands[0].set_value(joint1_deg(t) * M_PI / 180.0);
          if (arm->write(time, period) != return_type::OK) {arm_error = true; return;}
          next += 8ms;
          std::this_thread::sleep_until(next);
        }
      });
  }

  void stop_arm_loop()
  {
    arm_running = false;
    if (arm_loop.joinable()) {arm_loop.join();}
  }

  bool wait_until(const std::function<bool()> & what, std::chrono::milliseconds within)
  {
    const auto until = std::chrono::steady_clock::now() + within;
    while (std::chrono::steady_clock::now() < until) {
      cycle();
      if (what()) {return true;}
      std::this_thread::sleep_for(8ms);
    }
    return false;
  }

  std::vector<double> alarm_ids_said()
  {
    std::vector<double> out;
    const double n = state_of("alarm_id_count");
    for (int i = 1; i <= n; ++i) {out.push_back(state_of("alarm_id_" + std::to_string(i)));}
    return out;
  }

  FakeNova2s fake;
  std::unique_ptr<Nova2sDashboard> dashboard;
  std::unique_ptr<Nova2sSystem> arm;
  std::vector<hardware_interface::StateInterface> states;
  std::vector<hardware_interface::CommandInterface> commands;
  rclcpp_lifecycle::State state;
  double seq = 0.0;
  std::vector<hardware_interface::StateInterface> arm_states;
  std::vector<hardware_interface::CommandInterface> arm_commands;
  std::size_t control_asked = 0;  // how many times a test asked for RequestControl()
  std::thread arm_loop;
  std::atomic<bool> arm_running{false};
  std::atomic<bool> arm_error{false};
};
}  // namespace

TEST_F(DashboardTest, SendsNothingOnTheWayUp)
{
  ASSERT_TRUE(bring_up());
  for (int i = 0; i < 20; ++i) {cycle(); std::this_thread::sleep_for(8ms);}
  for (const char * never : {"EnableRobot", "DisableRobot", "ClearError", "DOInstant", "RequestControl", "StartDrag",
      "StopDrag"}) {
    EXPECT_EQ(fake.count(never), 0u) << never;
  }
}

TEST_F(DashboardTest, PublishesTheSafetyStateAsItCame)
{
  fake.knobs.safety_state = 0xfd;  // bit 1 low: a protective stop
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(50ms);
  cycle();
  EXPECT_EQ(state_of("safety_state"), 253.0);
  EXPECT_EQ(state_of("robot_mode"), 5.0);
  EXPECT_LT(state_of("feedback_age_ms"), 50.0);
}

TEST_F(DashboardTest, SaysTheToolAndTheLoadFromThePacket)
{
  FakeNova2s::Tool tool;
  tool.index = 2;
  tool.position_mm = {1.5, -2.25, 120.0};
  tool.rotation_deg = {10.5, -20.25, 90.0};
  tool.payload_mass_kg = 0.75;
  tool.payload_cog_mm = {4.5, -5.25, 35.0};
  fake.set_tool(tool);
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(50ms);
  cycle();
  EXPECT_EQ(state_of("tool_index"), 2.0);
  EXPECT_EQ(state_of("tool_x_mm"), 1.5);
  EXPECT_EQ(state_of("tool_y_mm"), -2.25);
  EXPECT_EQ(state_of("tool_z_mm"), 120.0);
  EXPECT_EQ(state_of("tool_rx_deg"), 10.5);
  EXPECT_EQ(state_of("tool_ry_deg"), -20.25);
  EXPECT_EQ(state_of("tool_rz_deg"), 90.0);
  EXPECT_EQ(state_of("payload_mass_kg"), 0.75);
  EXPECT_EQ(state_of("payload_cog_x_mm"), 4.5);
  EXPECT_EQ(state_of("payload_cog_y_mm"), -5.25);
  EXPECT_EQ(state_of("payload_cog_z_mm"), 35.0);
}

TEST_F(DashboardTest, AToolNumberThatIsNotFiniteSaysNoneOfThem)
{
  FakeNova2s::Tool tool;
  tool.payload_cog_mm[1] = std::nan("");
  fake.set_tool(tool);
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(50ms);
  cycle();
  EXPECT_EQ(state_of("robot_mode"), 5.0);  // the packet itself still counts
  for (const char * n : kToolStateNames) {
    EXPECT_TRUE(std::isnan(state_of(n))) << n;
  }
}

TEST_F(DashboardTest, AStaleStreamReadsAsNothing)
{
  ASSERT_TRUE(bring_up());
  fake.knobs.feedback_paused = true;
  std::this_thread::sleep_for(120ms);
  cycle();
  EXPECT_TRUE(std::isnan(state_of("robot_mode")));
  EXPECT_TRUE(std::isnan(state_of("safety_state")));
  for (const char * n : kToolStateNames) {
    EXPECT_TRUE(std::isnan(state_of(n))) << n;
  }
}

TEST_F(DashboardTest, EnablesADisabledArmAndSaysSoFromThePacket)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 5.0);
  EXPECT_EQ(fake.count("EnableRobot"), 1u);
}

// The control mode and drag (2026-12-22).
TEST_F(DashboardTest, RequestsControlOutsideTcpModeAndSaysSoFromAnAnsweredProbe)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  auto a = ask(RequestKind::kRequestControl);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(fake.count("RequestControl"), 1u);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);  // usable again
}

TEST_F(DashboardTest, SendsNoRequestControlWhenAlreadyInTcpMode)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kDone);
  EXPECT_EQ(fake.count("RequestControl"), 0u);
}

// Codex on #11: a controller left at the pendant is configured all the same, so that
// ~/request_control can be asked of it.
TEST_F(DashboardTest, ConfiguresOutsideTcpModeAndRequestsControlThere)
{
  fake.set_enabled(false);
  fake.knobs.not_tcp_mode = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kDone);
  EXPECT_EQ(fake.count("RequestControl"), 1u);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

// Codex on #11: only "Control Mode Is Not Tcp" says the mode; any other failed probe sends nothing.
TEST_F(DashboardTest, SendsNoRequestControlWhenTheProbeFailsForAnotherReason)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.robot_mode_garbled = true;
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kPortUnusable);
  EXPECT_EQ(fake.count("RequestControl"), 0u);
}

// Codex on #11, round 2: a sentence that only BEGINS "Control Mode Is Not Tcp" says nothing
// of the mode, even when it comes in two reads.
TEST_F(DashboardTest, SendsNoRequestControlOnASentenceThatOnlyBeginsNotTcp)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_said_in_two = true;
  fake.knobs.not_tcp_mode = true;
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kPortUnusable);
  EXPECT_EQ(fake.count("RequestControl"), 0u);
}

// Codex on #11, round 2: only the whole "occupied" refusal is tried again.
TEST_F(DashboardTest, ARequestControlAnsweredWithAnotherOccupiedSentenceIsNoAnswerAndNotSentAgain)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  fake.knobs.request_control_says_occupied_after = true;
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kNoAnswer);
  EXPECT_EQ(fake.count("RequestControl"), 1u);
}

// Codex on #11, round 2: a probe answered without a RobotMode does not say TCP/IP mode.
TEST_F(DashboardTest, AProbeAnsweredWithoutAModeIsNotTcpModeSeen)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  fake.knobs.robot_mode_empty = true;
  auto a = ask(RequestKind::kRequestControl);
  EXPECT_EQ(a.result, RequestResult::kNotReached);
  EXPECT_EQ(fake.count("RequestControl"), 1u);
}

// Codex on #11: not while the arm moves.
TEST_F(DashboardTest, SendsNoRequestControlWhileTheArmMoves)
{
  fake.set_enabled(false);
  fake.set_mode(4);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  fake.move_by_itself({30, 0, 0, 0, 0, 0}, 3.0);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kMoving);
  EXPECT_EQ(fake.count("RequestControl"), 0u);
}

// Codex on #11: a RequestControl() whose answer was lost may or may not have run.
TEST_F(DashboardTest, ARequestControlWithoutAnAnswerIsNoAnswer)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  fake.knobs.swallow_request_control = true;
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kNoAnswer);
  EXPECT_EQ(fake.count("RequestControl"), 1u);
}

TEST_F(DashboardTest, RequestsControlOnlyFromDisabledOrPoweredOff)
{
  ASSERT_TRUE(bring_up());  // the fake starts enabled
  fake.knobs.not_tcp_mode = true;
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kWrongState);
  EXPECT_EQ(fake.count("RequestControl"), 0u);
}

TEST_F(DashboardTest, ARequestControlTakenButNotSeenIsNotReached)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  fake.knobs.request_control_does_nothing = true;
  EXPECT_EQ(ask(RequestKind::kRequestControl).result, RequestResult::kNotReached);
  EXPECT_EQ(fake.count("RequestControl"), 1u);
}

TEST_F(DashboardTest, ARefusedRequestControlCarriesTheErrorId)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  fake.knobs.not_tcp_mode = true;
  fake.knobs.request_control_error_id = -1;
  auto a = ask(RequestKind::kRequestControl);
  EXPECT_EQ(a.result, RequestResult::kControllerRefused);
  EXPECT_EQ(a.error_id, -1);
}

TEST_F(DashboardTest, StartsAndStopsDragAndSaysSoFromThePacket)
{
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kStartDrag);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 6.0);
  auto b = ask(RequestKind::kStopDrag);
  EXPECT_EQ(b.result, RequestResult::kDone);
  EXPECT_EQ(b.value, 5.0);
}

TEST_F(DashboardTest, DragStartsOnlyFromEnableAtRestAndStopsOnlyFromDrag)
{
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kStopDrag).result, RequestResult::kWrongState);
  fake.move_by_itself({10, 0, 0, 0, 0, 0}, 2.0);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(ask(RequestKind::kStartDrag).result, RequestResult::kWrongState);  // RUNNING
  EXPECT_EQ(fake.count("StartDrag"), 0u);
  EXPECT_EQ(fake.count("StopDrag"), 0u);
}

// Codex on #11: a StartDrag() whose answer was lost may or may not have run; sent once,
// and the next request judges the arm afresh (in drag now, so a second StartDrag() is refused).
TEST_F(DashboardTest, ADragWithoutAnAnswerIsNoAnswerAndNotSentAgain)
{
  ASSERT_TRUE(bring_up());
  fake.knobs.swallow_drag = true;
  EXPECT_EQ(ask(RequestKind::kStartDrag).result, RequestResult::kNoAnswer);
  EXPECT_EQ(fake.count("StartDrag"), 1u);
  fake.knobs.swallow_drag = false;
  EXPECT_EQ(ask(RequestKind::kStartDrag).result, RequestResult::kWrongState);
  EXPECT_EQ(fake.count("StartDrag"), 1u);
}

TEST_F(DashboardTest, ADragTakenButNotSeenIsNotReached)
{
  ASSERT_TRUE(bring_up());
  fake.knobs.drag_does_nothing = true;
  EXPECT_EQ(ask(RequestKind::kStartDrag).result, RequestResult::kNotReached);
}

TEST_F(DashboardTest, EnablesOnlyFromDisabled)
{
  ASSERT_TRUE(bring_up());  // the fake starts enabled
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kWrongState);
  EXPECT_EQ(fake.count("EnableRobot"), 0u);
}

TEST_F(DashboardTest, DisablesAnArmAtRest)
{
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kDisable);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 4.0);
}

TEST_F(DashboardTest, DoesNotDisableAMovingArm)
{
  ASSERT_TRUE(bring_up());
  fake.move_by_itself({10, 0, 0, 0, 0, 0}, 2.0);
  std::this_thread::sleep_for(50ms);
  auto a = ask(RequestKind::kDisable);
  EXPECT_EQ(a.result, RequestResult::kWrongState);  // RUNNING is not ENABLE
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
}

TEST_F(DashboardTest, DoesNotEnableInAnAlarm)
{
  fake.set_enabled(false);
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kEnable).result, RequestResult::kAlarm);
  EXPECT_EQ(fake.count("EnableRobot"), 0u);
}

TEST_F(DashboardTest, ARefusalCarriesTheErrorId)
{
  fake.set_enabled(false);
  fake.knobs.power_error_id = -1;
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kControllerRefused);
  EXPECT_EQ(a.error_id, -1.0);
}

TEST_F(DashboardTest, TakenButNotSeenIsNotDone)
{
  fake.set_enabled(false);
  fake.knobs.mode_change_delay_ms = 2000;  // longer than power_timeout_ms
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kEnable);
  EXPECT_EQ(a.result, RequestResult::kNotReached);
  EXPECT_EQ(a.value, 4.0);
  // A failure, and nothing more (2026-12-16, user decision): the port stays usable.
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, NoAnswerIsSaidAndNothingIsResent)
{
  fake.set_enabled(false);
  fake.knobs.swallow_power = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kEnable).result, RequestResult::kNoAnswer);
  // Whether it ran is told by the state (it did: the fake runs it without answering).
  EXPECT_EQ(state_of("robot_mode"), 5.0);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
  EXPECT_EQ(fake.count("EnableRobot"), 1u);
}

TEST_F(DashboardTest, ClearsAnAlarmAndDoesNotEnable)
{
  fake.raise_alarm();
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kClearError);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 4.0);
  EXPECT_EQ(fake.count("EnableRobot"), 0u);
}

TEST_F(DashboardTest, ClearsOnlyInAnAlarm)
{
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kWrongState);
  EXPECT_EQ(fake.count("ClearError"), 0u);
}

TEST_F(DashboardTest, SaysWhenTheAlarmStays)
{
  fake.raise_alarm();
  fake.knobs.clear_leaves_alarm = true;
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kClearError);
  EXPECT_EQ(a.result, RequestResult::kStillInAlarm);
  EXPECT_EQ(a.value, 9.0);
}

TEST_F(DashboardTest, StopsAnArmThatMovesAfterTheClear)
{
  fake.raise_alarm();
  fake.knobs.clear_starts_motion = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kMovedAfterClear);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(fake.running());
}

TEST_F(DashboardTest, WatchesFromTheSendingEvenWhenTheClearIsNotAnswered)
{
  // A queue the alarm held runs once cleared, and the reply is lost (Codex, on #2).
  fake.raise_alarm();
  fake.knobs.clear_starts_motion = true;
  fake.knobs.swallow_clear = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kMovedAfterClear);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(50ms);
  EXPECT_FALSE(fake.running());
}

TEST_F(DashboardTest, SeesAMotionThatIsOverBeforeTheClearIsAnswered)
{
  // Starts and ends while the reply is awaited (Codex, on #2, round 2).
  fake.raise_alarm();
  fake.knobs.clear_starts_motion = true;
  fake.knobs.clear_motion_ms = 40;
  fake.knobs.clear_reply_delay_ms = 150;  // reply_timeout_ms is 200
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kMovedAfterClear);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(DashboardTest, AFailedProbeIsTriedAgainByTheNextRequest)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);  // closes the shared port
  // Not "Not Tcp" (which configures, Codex on #11): a probe that says nothing of the mode.
  fake.knobs.robot_mode_garbled = true;
  EXPECT_EQ(arm->on_configure(state), CallbackReturn::FAILURE);  // RobotMode() unreadable
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kPortUnusable);
  fake.knobs.robot_mode_garbled = false;
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, StopsWhenTheClearIsNotAnsweredAndTheStreamFallsSilent)
{
  // Both lost (Codex, on #2, round 4).
  fake.raise_alarm();
  fake.knobs.swallow_clear = true;
  fake.knobs.silence_after_clear_ms = 0;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoAnswer);
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(DashboardTest, AnAlarmThatStaysIsAFailureAndNothingMore)
{
  // 2026-12-16, user decision: no lockout for this yet.
  fake.raise_alarm();
  fake.knobs.clear_leaves_alarm = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kStillInAlarm);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, AClearNotAnsweredIsNotDoneAndTheNextRequestTakesANewConnection)
{
  fake.raise_alarm();
  fake.knobs.swallow_clear = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoAnswer);
  // As the UR driver's dashboard client: no lockout, a new connection (no late reply on it).
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
  EXPECT_EQ(fake.count("ClearError"), 1u);  // not sent again
}

TEST_F(DashboardTest, AStreamThatFallsSilentAfterTheClearIsNotDone)
{
  // One good packet, then nothing: not "done" from that one packet (Codex, on #2).
  fake.raise_alarm();
  fake.knobs.silence_after_clear_ms = 30;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoFeedback);
  // Unwatched after a clear: stopped once (Codex, on #2, round 3).
  EXPECT_EQ(fake.count("Stop"), 1u);
}

TEST_F(DashboardTest, ABusyRefusalDoesNotHideTheResultOfTheOneThatRuns)
{
  fake.set_enabled(false);
  fake.knobs.mode_change_delay_ms = 200;
  ASSERT_TRUE(bring_up());
  send(RequestKind::kEnable);
  const double first = seq;
  std::this_thread::sleep_for(30ms);
  send(RequestKind::kReadInput, 1);
  const double second = seq;
  EXPECT_EQ(wait_for(first).result, RequestResult::kDone);
  EXPECT_EQ(state_of("request_busy"), second);
  EXPECT_EQ(fake.count("DI"), 0u);  // refused, not queued
}

TEST_F(DashboardTest, AKindFarOutOfRangeIsInvalidNotUndefined)
{
  ASSERT_TRUE(bring_up());
  ++seq;
  command("request_kind", 1e30);
  command("request_seq", seq);
  cycle();
  EXPECT_EQ(wait_for(seq).result, RequestResult::kInvalid);
}

TEST_F(DashboardTest, DeactivatingTakesNothingMoreAndWaitsForWhatRuns)
{
  fake.set_enabled(false);
  fake.knobs.mode_change_delay_ms = 200;
  ASSERT_TRUE(bring_up());
  send(RequestKind::kEnable);
  std::this_thread::sleep_for(30ms);
  ASSERT_EQ(dashboard->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.q_deg()[0], 0.0);
  cycle();
  EXPECT_EQ(state_of("request_done"), seq);  // finished before deactivation returned
  send(RequestKind::kDisable);              // written to an inactive dashboard
  std::this_thread::sleep_for(100ms);
  cycle();
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
}

TEST_F(DashboardTest, AfterTheArmsErrorTheNextRequestOpensANewConnection)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);  // closes the shared port
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, SetsAnOutputAndReadsItBack)
{
  ASSERT_TRUE(bring_up());
  auto a = ask(RequestKind::kSetOutput, 3, 1.0);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 1.0);
  EXPECT_TRUE(fake.output(3));
  EXPECT_EQ(ask(RequestKind::kReadOutput, 3).value, 1.0);
}

TEST_F(DashboardTest, AReadBackThatDiffersIsSaid)
{
  fake.knobs.do_readback_wrong = true;
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kSetOutput, 3, 1.0).result, RequestResult::kReadbackDiffers);
}

TEST_F(DashboardTest, RefusesATerminalTheCellDoesNotHaveAndSendsNothing)
{
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kSetOutput, 9, 1.0).result, RequestResult::kInvalid);
  EXPECT_EQ(ask(RequestKind::kSetOutput, 2, 0.5).result, RequestResult::kInvalid);
  EXPECT_EQ(ask(RequestKind::kReadInput, 0).result, RequestResult::kInvalid);
  EXPECT_EQ(ask(static_cast<RequestKind>(42)).result, RequestResult::kInvalid);
  EXPECT_EQ(fake.count("DOInstant"), 0u);
  EXPECT_EQ(fake.count("DI"), 0u);
}

TEST_F(DashboardTest, DoesNotSetAnOutputWhileTheArmMoves)
{
  ASSERT_TRUE(bring_up());
  fake.move_by_itself({10, 0, 0, 0, 0, 0}, 2.0);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(ask(RequestKind::kSetOutput, 3, 1.0).result, RequestResult::kMoving);
  EXPECT_EQ(fake.count("DOInstant"), 0u);
}

TEST_F(DashboardTest, ReadsAnInput)
{
  fake.set_input(2, true);
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kReadInput, 2).value, 1.0);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).value, 0.0);
}

TEST_F(DashboardTest, SharesTheOneCommandPortWithTheArmAndSendsNothingWhileItServos)
{
  // The fake, like the controller, refuses a second client: both being configured at all
  // means they share one connection.
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kDisable).result, RequestResult::kArmServoing);
  EXPECT_EQ(ask(RequestKind::kSetOutput, 1, 1.0).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
  EXPECT_EQ(fake.count("DOInstant"), 0u);
  // Reads alone may go through, by the at-rest rule (ReadsWhileTheArmServosAtRest below).

  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, EnableThenActivateIsTheOrder)
{
  fake.set_enabled(false);
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::FAILURE);  // disabled
  EXPECT_EQ(ask(RequestKind::kEnable).result, RequestResult::kDone);
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, TheArmComponentAloneStillSendsNoneOfAPersonsActs)
{
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_cleanup(state), CallbackReturn::SUCCESS);
  for (const char * never :
    {"EnableRobot", "DisableRobot", "ClearError", "RequestControl", "StartDrag", "StopDrag"})
  {
    EXPECT_EQ(fake.count(never), 0u) << never;
  }
}

TEST_F(DashboardTest, OnlyTheArmThatServosMaySayItStopped)
{
  // Two arm components on one controller (Codex, on #2, round 3).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  auto other = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(other->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(other->on_activate(state), CallbackReturn::FAILURE);
  ASSERT_EQ(other->on_cleanup(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kDisable).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DisableRobot"), 0u);
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST_F(DashboardTest, AnArmStopNotConfirmedLeavesTheDashboardReading)
{
  // What was queued may still run after the arm lets go (Codex, on #2, round 5).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  auto arm_states = arm->export_state_interfaces();
  auto arm_commands = arm->export_command_interfaces();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  const auto began = std::chrono::steady_clock::now();
  for (auto next = began; std::chrono::steady_clock::now() - began < 150ms; ) {
    ASSERT_EQ(arm->read(time, period), return_type::OK);
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
    (void)arm_commands[0].set_value(std::min(5.0, 20.0 * t) * M_PI / 180.0);
    ASSERT_EQ(arm->write(time, period), return_type::OK);
    next += 8ms;
    std::this_thread::sleep_until(next);
  }
  fake.knobs.stop_error_id = -1;
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake.count("Stop"), 1u);
  std::this_thread::sleep_for(300ms);  // at rest anyway
  // The dashboard reads the state as ever; the arm alone stays refused until configured again
  // (Nova2sSystem's own rule, from before the dashboard).
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::FAILURE);
}

TEST_F(DashboardTest, AClearIsNotDoneFromPacketsThatCameBeforeTheReply)
{
  // The stream falls silent just before the reply (Codex, on #2, round 5).
  fake.raise_alarm();
  fake.knobs.clear_reply_delay_ms = 100;
  fake.knobs.silence_after_clear_ms = 60;  // stale_after_ms is 50: only the window would end it
  ASSERT_TRUE(bring_up());
  EXPECT_NE(ask(RequestKind::kClearError).result, RequestResult::kDone);
}

TEST_F(DashboardTest, ASeqBeyondWhatADoubleCountsIsIgnored)
{
  ASSERT_TRUE(bring_up());
  command("request_kind", static_cast<double>(RequestKind::kReadInput));
  command("request_terminal", 1);
  command("request_seq", 1e30);
  cycle();
  std::this_thread::sleep_for(50ms);
  cycle();
  EXPECT_EQ(fake.count("DI"), 0u);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);  // still counts on
  // And across a deactivation with it still in the command interface (round 6).
  command("request_seq", 1e30);
  ASSERT_EQ(dashboard->on_deactivate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
}

TEST(DashboardConfig, HasNoDefaultForTheTerminalCounts)
{
  auto params = dashboard_params(29999, 30004);
  params.erase("outputs");
  std::string why;
  EXPECT_FALSE(parse_dashboard_config(dashboard_description(params), &why));
  EXPECT_NE(why.find("outputs"), std::string::npos) << why;
}

TEST(DashboardConfig, IdleStaleAfterMsIsFiveHundredWhenLeftOutAndNeverBelowStaleAfterMs)
{
  auto params = dashboard_params(29999, 30004);
  std::string why;
  auto c = parse_dashboard_config(dashboard_description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_EQ(c->idle_stale_after_ms, 500);
  params["idle_stale_after_ms"] = "300";
  c = parse_dashboard_config(dashboard_description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_EQ(c->idle_stale_after_ms, 300);
  params["idle_stale_after_ms"] = "40";
  EXPECT_FALSE(parse_dashboard_config(dashboard_description(params), &why));
  EXPECT_NE(why.find("below stale_after_ms"), std::string::npos) << why;
}

// --- Reads while the arm servos: the at-rest rule (design 4 (g2)) ---

TEST_F(DashboardTest, ReadsWhileTheArmServosAtRest)
{
  fake.set_input(2, true);
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([](double) {return 0.0;});  // held where it is
  std::this_thread::sleep_for(200ms);
  auto a = ask(RequestKind::kReadInput, 2);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 1.0);
  EXPECT_EQ(ask(RequestKind::kReadOutput, 3).result, RequestResult::kDone);
  // Nothing else goes out, and the arm goes on servoing.
  EXPECT_EQ(ask(RequestKind::kSetOutput, 3, 1.0).result, RequestResult::kArmServoing);
  EXPECT_EQ(ask(RequestKind::kDisable).result, RequestResult::kArmServoing);
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kArmServoing);
  std::this_thread::sleep_for(100ms);
  EXPECT_FALSE(arm_error);
  EXPECT_EQ(arm->fault(), "");
  EXPECT_EQ(fake.count("Stop"), 0u);
  EXPECT_EQ(fake.count("ServoJ"), 0u);  // a hold sends nothing
  EXPECT_EQ(fake.count("DOInstant"), 0u);
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, ReadsOnceTheArmsOwnMotionIsOverAndThenMovesOn)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  // Shared with the arm's thread by value: a failed ASSERT ends this function before TearDown
  // stops that thread (Codex, on #8).
  auto go_to_deg = std::make_shared<std::atomic<double>>(0.0);
  // 20 deg/s to 2 degrees, held, then on to wherever go_to_deg says (20 deg/s again).
  auto went_at_s = std::make_shared<std::atomic<double>>(-1.0);
  run_arm([go_to_deg, went_at_s](double t) {
      const double target = *go_to_deg;
      if (target == 0.0) {return std::min(2.0, 20.0 * t);}
      if (*went_at_s < 0.0) {*went_at_s = t;}
      return std::min(target, 2.0 + 20.0 * (t - *went_at_s));
    });
  ASSERT_TRUE(wait_until([&] {return !fake.running() && fake.count("ServoJ") > 0;}, 2000ms));
  std::this_thread::sleep_for(150ms);  // two servo periods, and more
  const auto servoj_before = fake.count("ServoJ");
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
  EXPECT_EQ(fake.count("ServoJ"), servoj_before);
  EXPECT_EQ(fake.count("Stop"), 0u);
  // The arm moves on after the read as before it.
  *go_to_deg = 4.0;
  ASSERT_TRUE(wait_until([&] {return fake.q_deg()[0] > 3.99;}, 2000ms));
  EXPECT_FALSE(arm_error);
  EXPECT_EQ(arm->fault(), "");
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, RefusesAReadWhileTheArmMovesAndSendsNothing)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([](double t) {return std::min(20.0, 20.0 * t);});  // a second's motion
  ASSERT_TRUE(wait_until([&] {return fake.running();}, 1000ms));
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kArmServoing);
  EXPECT_EQ(ask(RequestKind::kReadOutput, 1).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DI"), 0u);
  EXPECT_EQ(fake.count("GetDO"), 0u);
  EXPECT_FALSE(arm_error);
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, AReadsLostReplyWhileTheArmServosDoesNotHoldItsNextMotionBack)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);  // by value, as above
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(150ms);
  // Answered later than the arm's reply_timeout_ms (40), which bounds a lent read.
  fake.knobs.io_reply_delay_ms = 80;
  const auto began = std::chrono::steady_clock::now();
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kNoAnswer);
  EXPECT_LT(std::chrono::steady_clock::now() - began, 150ms);  // let go after 40 ms, not 200
  fake.knobs.io_reply_delay_ms = 0;
  std::this_thread::sleep_for(150ms);  // the late reply has come
  // Ramped 1 degree, within the step limit: it goes out as ever, and nothing faults.
  *target_deg = 0.5;
  std::this_thread::sleep_for(60ms);
  *target_deg = 1.0;
  ASSERT_TRUE(wait_until([&] {return fake.q_deg()[0] > 0.99;}, 2000ms));
  EXPECT_FALSE(arm_error);
  EXPECT_EQ(arm->fault(), "");
  EXPECT_EQ(fake.count("Stop"), 0u);
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, NoServoJGoesOutAfterAFaultRaisedWhileAReadHeldThePort)
{
  // The servo thread decided to send while a lent read held the port; the arm faulted before
  // the read let go (Codex, on #8). The arm's reply_timeout_ms is 250 here (the read may wait
  // the dashboard's 200) and the read is answered after 150 ms, in step: the feedback, paused
  // as the step is asked for, is seen stale (50 ms) meanwhile.
  ASSERT_TRUE(bring_up());
  arm = make_arm({{"reply_timeout_ms", "250"}});
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(150ms);
  fake.knobs.io_reply_delay_ms = 150;
  send(RequestKind::kReadInput, 1);
  ASSERT_TRUE(wait_until([&] {return fake.count("DI") == 1;}, 500ms));
  // The servo thread decides to send within a period, on a packet still fresh, and waits for
  // the port; the arm's read() goes to ERROR 50 ms on, while the read holds on.
  *target_deg = 0.5;
  fake.knobs.feedback_paused = true;
  EXPECT_EQ(wait_for(seq).result, RequestResult::kDone);
  std::this_thread::sleep_for(150ms);
  EXPECT_TRUE(arm_error);
  EXPECT_EQ(fake.count("ServoJ"), 0u);
  fake.knobs.feedback_paused = false;
  stop_arm_loop();
  (void)arm->on_error(state);
}

TEST_F(DashboardTest, AStepAskedForWhileAReadHeldThePortIsJudgedAgainAndGoes)
{
  ASSERT_TRUE(bring_up());
  arm = make_arm({{"reply_timeout_ms", "150"}});
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(150ms);
  fake.knobs.io_reply_delay_ms = 100;  // answered within the 150 ms
  send(RequestKind::kReadInput, 1);
  ASSERT_TRUE(wait_until([&] {return fake.count("DI") == 1;}, 500ms));
  *target_deg = 0.5;
  EXPECT_EQ(wait_for(seq).result, RequestResult::kDone);
  ASSERT_TRUE(wait_until([&] {return fake.q_deg()[0] > 0.49;}, 2000ms));
  EXPECT_FALSE(arm_error);
  EXPECT_EQ(arm->fault(), "");
  EXPECT_EQ(fake.count("Stop"), 0u);
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, AStepWhoseCommandChangedBeforeItWentOutIsNotSent)
{
  // The servo thread judged a step, then was held up; meanwhile the goal was cancelled (the
  // command went back to where the arm is). The port was free when it got there, so only the
  // command's count tells (Codex, on #8, round 2).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);
  auto held_up = std::make_shared<std::atomic<bool>>(false);
  arm->set_before_servoj_for_test([target_deg, held_up] {
      if (held_up->exchange(true)) {return;}
      *target_deg = 0.0;  // cancelled
      std::this_thread::sleep_for(40ms);  // written by the controller manager meanwhile
    });
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(100ms);
  *target_deg = 0.5;
  ASSERT_TRUE(wait_until([&] {return held_up->load();}, 1000ms));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(fake.count("ServoJ"), 0u);  // the step to 0.5 never went out
  EXPECT_FALSE(arm_error);
  EXPECT_EQ(arm->fault(), "");
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, AnotherArmComponentsFaultDoesNotStopTheServoingArmsReads)
{
  // Arm B, inactive, on the same command port but reading its 30004 from elsewhere, faults; arm
  // A servos at rest and its reads still go through (Codex, on #8, round 2).
  FakeNova2s other_feedback;
  fake.set_input(2, true);
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([](double) {return 0.0;});
  auto b = make_arm({{"feedback_port", std::to_string(other_feedback.feedback_port())}});
  ASSERT_EQ(b->on_configure(state), CallbackReturn::SUCCESS);
  other_feedback.knobs.feedback_paused = true;
  // B is inactive: its bound is idle_stale_after_ms (500 when left out), not stale_after_ms.
  std::this_thread::sleep_for(600ms);
  rclcpp::Time time(0, 0, RCL_STEADY_TIME);
  rclcpp::Duration period(0, 8000000);
  EXPECT_EQ(b->read(time, period), return_type::ERROR);  // B's own fault
  auto a = ask(RequestKind::kReadInput, 2);
  EXPECT_EQ(a.result, RequestResult::kDone);
  EXPECT_EQ(a.value, 1.0);
  EXPECT_FALSE(arm_error);
  b.reset();
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, ACancelWhileLateRepliesAreSkippedIsSeenBeforeTheServoJ)
{
  // A lent read's reply was lost, so the port is out of step; the servo thread skips the late
  // reply before its ServoJ, and the goal is cancelled while it does (Codex, on #8, round 3).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);
  auto armed = std::make_shared<std::atomic<bool>>(false);
  arm->set_after_skip_for_test([target_deg, armed] {
      if (!armed->exchange(false)) {return;}
      *target_deg = 0.0;  // cancelled
      std::this_thread::sleep_for(40ms);  // written by the controller manager meanwhile
    });
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(150ms);
  fake.knobs.io_reply_delay_ms = 80;  // later than the arm's reply_timeout_ms (40)
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kNoAnswer);
  fake.knobs.io_reply_delay_ms = 0;
  std::this_thread::sleep_for(150ms);  // the late reply has come; the port is still out of step
  *armed = true;
  *target_deg = 0.5;
  ASSERT_TRUE(wait_until([&] {return !armed->load();}, 1000ms));
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(fake.count("ServoJ"), 0u);  // the step to 0.5 never went out
  EXPECT_FALSE(arm_error);
  EXPECT_EQ(arm->fault(), "");
  stop_arm_loop();
  ASSERT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
}

TEST_F(DashboardTest, AStepIsNotSentWhenANewerPacketHasComeAndIsJudgedAgainFromIt)
{
  // The step to 0.5 is judged from a packet; while the port is taken and a late reply skipped,
  // a newer packet shows the arm moved by something else. The step must not go out; judged
  // again from the newest packet, the arm faults (Codex, on #8, round 4).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);
  auto armed = std::make_shared<std::atomic<bool>>(false);
  FakeNova2s * controller = &fake;
  arm->set_after_skip_for_test([armed, controller] {
      if (!armed->exchange(false)) {return;}
      controller->set_q_deg({3.0, 0, 0, 0, 0, 0});  // moved at the pendant, say
      std::this_thread::sleep_for(30ms);             // packets showing it come meanwhile
    });
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(150ms);
  fake.knobs.io_reply_delay_ms = 80;  // later than the arm's reply_timeout_ms (40)
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kNoAnswer);
  fake.knobs.io_reply_delay_ms = 0;
  std::this_thread::sleep_for(150ms);  // the late reply has come; the port is still out of step
  *armed = true;
  *target_deg = 0.5;
  ASSERT_TRUE(wait_until([&] {return !armed->load();}, 1000ms));
  ASSERT_TRUE(wait_until([&] {return arm_error.load();}, 1000ms));
  EXPECT_EQ(fake.count("ServoJ"), 0u);
  EXPECT_NE(arm->fault().find("something else moved it"), std::string::npos) << arm->fault();
  stop_arm_loop();
  (void)arm->on_error(state);
}

TEST_F(DashboardTest, AFaultRaisedWhileTheLastChecksWaitForTheirMutexIsSeen)
{
  // read() raises a fault while the servo thread, the port held, waits for mutex_ to make the
  // last checks: the step does not go out (Codex, on #8, round 5).
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  auto target_deg = std::make_shared<std::atomic<double>>(0.0);
  auto armed = std::make_shared<std::atomic<bool>>(false);
  Nova2sSystem * a = arm.get();
  arm->set_before_last_check_for_test([armed, a] {
      if (!armed->exchange(false)) {return;}
      a->raise_fault_for_test("raised meanwhile");
    });
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([target_deg](double) {return target_deg->load();});
  std::this_thread::sleep_for(150ms);
  *armed = true;
  *target_deg = 0.5;
  ASSERT_TRUE(wait_until([&] {return !armed->load();}, 1000ms));
  ASSERT_TRUE(wait_until([&] {return arm_error.load();}, 1000ms));
  EXPECT_EQ(fake.count("ServoJ"), 0u);
  EXPECT_EQ(arm->fault(), "raised meanwhile");
  stop_arm_loop();
  (void)arm->on_error(state);
}

TEST_F(DashboardTest, AReadIsJudgedOnTheNewestPacketNotTheOneTakenBefore)
{
  // The packet taken before the port showed the arm at rest; while a late reply is skipped the
  // arm starts moving at the pendant, and a newer packet shows it. Not lent (Codex, on #8,
  // round 4).
  auto armed = std::make_shared<std::atomic<bool>>(false);
  FakeNova2s * controller = &fake;
  dashboard->set_after_skip_for_test([armed, controller] {
      if (!armed->exchange(false)) {return;}
      controller->move_by_itself({20.0, 0, 0, 0, 0, 0}, 2.0);
      // Packets come every 8 ms: one showing the motion comes meanwhile, and the old one is
      // still within stale_after_ms (50).
      std::this_thread::sleep_for(15ms);
    });
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([](double) {return 0.0;});
  std::this_thread::sleep_for(150ms);
  fake.knobs.io_reply_delay_ms = 80;
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kNoAnswer);
  fake.knobs.io_reply_delay_ms = 0;
  std::this_thread::sleep_for(150ms);
  const auto di_before = fake.count("DI");
  *armed = true;
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DI"), di_before);
  stop_arm_loop();
  (void)arm->on_error(state);
}

TEST_F(DashboardTest, AReadIsJudgedAgainAfterLateRepliesAreSkipped)
{
  // The feedback goes stale while the dashboard skips a late reply before a lent read: the
  // read is refused, not sent on the judgement from before (Codex, on #8, round 3).
  auto armed = std::make_shared<std::atomic<bool>>(false);
  FakeNova2s * controller = &fake;
  dashboard->set_after_skip_for_test([armed, controller] {
      if (!armed->exchange(false)) {return;}
      controller->knobs.feedback_paused = true;
      std::this_thread::sleep_for(70ms);  // longer than stale_after_ms (50)
    });
  ASSERT_TRUE(bring_up());
  arm = make_arm();
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  run_arm([](double) {return 0.0;});
  std::this_thread::sleep_for(150ms);
  fake.knobs.io_reply_delay_ms = 80;
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kNoAnswer);
  fake.knobs.io_reply_delay_ms = 0;
  std::this_thread::sleep_for(150ms);
  const auto di_before = fake.count("DI");
  *armed = true;
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kArmServoing);
  EXPECT_EQ(fake.count("DI"), di_before);
  fake.knobs.feedback_paused = false;
  stop_arm_loop();
  (void)arm->on_error(state);
}

TEST(AtRestRule, LendsOnlyWhenNothingOfTheArmsIsUnderway)
{
  SharedLink::Servo servo;
  servo.period_ms = 40;
  servo.reply_timeout_ms = 40;
  FeedbackSample s;
  s.received_at = std::chrono::steady_clock::now();
  s.feedback.running_status = 0;
  s.feedback.qd_actual_deg_s.fill(0.1);
  const double below = 0.5;
  // Nothing sent since the activation, the arm at rest.
  EXPECT_EQ(why_not_lent(servo, false, false, s, below), "");
  EXPECT_NE(why_not_lent(servo, true, false, s, below), "");   // faulted
  EXPECT_NE(why_not_lent(servo, false, true, s, below), "");   // stopping
  // A ServoJ sent: two servo periods before the packet, its id run.
  servo.any_sent = true;
  servo.last_id_known = true;
  servo.last_sent_id = 107;
  servo.last_sent_at = s.received_at - 80ms;
  s.feedback.current_command_id = 107;
  EXPECT_EQ(why_not_lent(servo, false, false, s, below), "");
  s.feedback.current_command_id = 108;  // something after it runs: none of ours queued
  EXPECT_EQ(why_not_lent(servo, false, false, s, below), "");
  servo.last_sent_at = s.received_at - 79ms;  // less than two periods
  EXPECT_NE(why_not_lent(servo, false, false, s, below), "");
  servo.last_sent_at = s.received_at - 200ms;
  s.feedback.current_command_id = 106;  // ours still queued
  EXPECT_NE(why_not_lent(servo, false, false, s, below), "");
  s.feedback.current_command_id = 107;
  servo.last_id_known = false;  // its reply's id not read
  EXPECT_NE(why_not_lent(servo, false, false, s, below), "");
  servo.last_id_known = true;
  s.feedback.running_status = 1;  // running
  EXPECT_NE(why_not_lent(servo, false, false, s, below), "");
  s.feedback.running_status = 0;
  s.feedback.qd_actual_deg_s[3] = -0.5;  // a joint not slower than at_rest_below_deg_s
  EXPECT_NE(why_not_lent(servo, false, false, s, below), "");
}

// --- Alarm numbers (GetErrorID) ---

TEST_F(DashboardTest, NoAlarmNoNumbersAndNothingAsked)
{
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(300ms);
  cycle();
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
  EXPECT_EQ(state_of("alarm_id_count"), 0.0);
  EXPECT_TRUE(std::isnan(state_of("alarm_id_1")));
  EXPECT_EQ(fake.count("GetErrorID"), 0u);
}

TEST_F(DashboardTest, ReadsTheAlarmNumbersOnceItSeesAnAlarm)
{
  fake.set_alarm_ids({22, 7, 22});
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(150ms);
  fake.raise_alarm();
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 1000ms));
  EXPECT_EQ(alarm_ids_said(), (std::vector<double>{22, 7, 22}));
  // Once: known, it is not asked again.
  std::this_thread::sleep_for(1300ms);
  EXPECT_EQ(fake.count("GetErrorID"), 1u);
  EXPECT_EQ(fake.count("ClearError"), 0u);  // reading is all it does
}

TEST_F(DashboardTest, AClearReadsTheNumbersBackAndAClearedAlarmSaysNone)
{
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  fake.knobs.clear_leaves_alarm = true;
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 1000ms));
  EXPECT_EQ(alarm_ids_said(), (std::vector<double>{22}));
  const auto asked = fake.count("GetErrorID");
  fake.set_alarm_ids({31, 5});  // what is left after the clear
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kStillInAlarm);
  EXPECT_EQ(fake.count("GetErrorID"), asked + 1);  // read back with the request, not later
  cycle();
  EXPECT_EQ(state_of("alarm_ids_known"), 1.0);
  EXPECT_EQ(alarm_ids_said(), (std::vector<double>{31, 5}));

  fake.knobs.clear_leaves_alarm = false;
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kDone);
  cycle();
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
  EXPECT_EQ(state_of("alarm_id_count"), 0.0);
}

TEST_F(DashboardTest, NumbersOfAnEarlierAlarmAreNotSaidForTheNext)
{
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 1000ms));
  // Cleared at the pendant (not from here): no numbers without an alarm.
  fake.knobs.swallow_error_id = true;
  fake.clear_alarm();
  ASSERT_TRUE(wait_until([&] {return state_of("error_status") == 0.0;}, 1000ms));
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
  // A new alarm whose numbers cannot be read: those of the last one are not said for it.
  fake.set_alarm_ids({9});
  fake.raise_alarm();
  ASSERT_TRUE(wait_until([&] {return state_of("error_status") == 1.0;}, 1000ms));
  EXPECT_FALSE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 500ms));
  fake.knobs.swallow_error_id = false;
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 2500ms));
  EXPECT_EQ(alarm_ids_said(), (std::vector<double>{9}));
}

TEST_F(DashboardTest, AnAlarmClearedAndRaisedBetweenTwoLooksIsANewOne)
{
  // The packets of the clear are overwritten before read() or the worker look at latest()
  // (Codex, on #8): the reader still counts the new alarm.
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 1000ms));
  fake.knobs.swallow_error_id = true;
  // No cycle() from here until the new alarm stands.
  fake.clear_alarm();
  std::this_thread::sleep_for(20ms);
  fake.set_alarm_ids({9});
  fake.raise_alarm();
  std::this_thread::sleep_for(30ms);
  cycle();
  EXPECT_EQ(state_of("error_status"), 1.0);
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
}

TEST_F(DashboardTest, AnAlarmSeenAgainAcrossBrokenPacketsIsANewOne)
{
  // The packets of the clear do not pass the structure check; the next alarm comes in whole
  // packets (Codex, on #8, round 2).
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 1000ms));
  fake.knobs.swallow_error_id = true;
  fake.knobs.corrupt_packets = 4;  // about 32 ms, shorter than stale_after_ms (50)
  fake.clear_alarm();
  std::this_thread::sleep_for(12ms);
  fake.set_alarm_ids({9});
  fake.raise_alarm();
  std::this_thread::sleep_for(60ms);
  cycle();
  EXPECT_EQ(state_of("error_status"), 1.0);
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
}

TEST_F(DashboardTest, RequestsThatKeepComingDoNotKeepTheAlarmNumbersFromBeingRead)
{
  // Reads every few milliseconds: the worker never waits kWorkerLook for nothing (Codex, on #8,
  // round 3).
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  bool known = false;
  const auto until = std::chrono::steady_clock::now() + 1500ms;
  while (!known && std::chrono::steady_clock::now() < until) {
    EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);
    known = state_of("alarm_ids_known") == 1.0;
  }
  EXPECT_TRUE(known);
  EXPECT_EQ(alarm_ids_said(), (std::vector<double>{22}));
}

TEST_F(DashboardTest, NumbersAreKeptOnlyIfAPacketAfterTheReplyShowsTheSameAlarm)
{
  // Alarm A clears while GetErrorID() is on its way, with 30004 late to show it; the reply is
  // the next alarm's. Not said as A's, not even for the moment before 30004 catches up (Codex,
  // on #8, round 4).
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  fake.set_error_id_reply("[[7],[],[],[],[],[],[]]");  // what the controller says by then
  fake.knobs.error_id_reply_delay_ms = 20;
  ASSERT_TRUE(bring_up());
  const auto until = std::chrono::steady_clock::now() + 2s;
  while (fake.count("GetErrorID") == 0 && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_EQ(fake.count("GetErrorID"), 1u);
  fake.knobs.feedback_paused = true;  // 30004 late: the last packet still shows A
  bool said = false;
  const auto asked_at = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - asked_at < 40ms) {
    cycle();
    said = said || state_of("alarm_ids_known") == 1.0;
    std::this_thread::sleep_for(1ms);
  }
  fake.clear_alarm();
  fake.knobs.feedback_paused = false;  // and then shows the alarm gone
  while (std::chrono::steady_clock::now() - asked_at < 300ms) {
    cycle();
    said = said || state_of("alarm_ids_known") == 1.0;
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_FALSE(said);
}

TEST_F(DashboardTest, ARequestWhileTheWorkersGetErrorIdIsOutIsRefusedNotQueued)
{
  // The worker's own GetErrorID() is never answered; a set_output asked meanwhile is refused
  // BUSY and never sent later, after its caller stopped waiting (Codex, on #8, round 4).
  fake.raise_alarm();
  fake.knobs.swallow_error_id = true;
  ASSERT_TRUE(bring_up());
  const auto until = std::chrono::steady_clock::now() + 2s;
  while (fake.count("GetErrorID") == 0 && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_EQ(fake.count("GetErrorID"), 1u);
  send(RequestKind::kSetOutput, 1, 1.0);
  cycle();  // read() says what the write() before it refused
  EXPECT_EQ(state_of("request_busy"), seq);
  std::this_thread::sleep_for(500ms);  // past the GetErrorID() reply_timeout_ms (200)
  for (int i = 0; i < 5; ++i) {cycle(); std::this_thread::sleep_for(8ms);}
  EXPECT_EQ(fake.count("DOInstant"), 0u);
  EXPECT_NE(state_of("request_done"), seq);
}

TEST_F(DashboardTest, ARequestTakenBeforeTheWorkerLooksForTheNumbersGoesFirst)
{
  // The order pinned: the request is taken while the worker is about to look for the alarm
  // numbers. It goes first, not behind a GetErrorID() whose reply never comes (Codex, on #8,
  // round 5).
  fake.raise_alarm();
  fake.knobs.swallow_error_id = true;
  auto armed = std::make_shared<std::atomic<bool>>(false);
  auto entered = std::make_shared<std::atomic<bool>>(false);
  auto go_on = std::make_shared<std::atomic<bool>>(false);
  dashboard->set_before_alarm_look_for_test([armed, entered, go_on] {
      if (!armed->exchange(false)) {return;}
      *entered = true;
      const auto until = std::chrono::steady_clock::now() + 2s;
      while (!*go_on && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(1ms);
      }
    });
  ASSERT_TRUE(bring_up());
  *armed = true;
  const auto until = std::chrono::steady_clock::now() + 2s;
  while (!*entered && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(1ms);
  }
  ASSERT_TRUE(entered->load());
  send(RequestKind::kReadInput, 1);  // taken: nothing else is running
  *go_on = true;
  EXPECT_EQ(wait_for(seq).result, RequestResult::kDone);
  const auto said = fake.sentences();
  std::size_t di = said.size(), error_id = said.size();
  for (std::size_t i = 0; i < said.size(); ++i) {
    if (di == said.size() && said[i] == "DI(1)") {di = i;}
    if (error_id == said.size() && said[i] == "GetErrorID()") {error_id = i;}
  }
  ASSERT_LT(di, said.size());
  EXPECT_LT(di, error_id);  // the request first; GetErrorID(), if yet, after it
}

TEST_F(DashboardTest, NumbersAreNotSaidOnceAPacketIsLostEvenBeforeTheNextComes)
{
  // Broken packets and then none for a while: the last good one is still fresh and shows the
  // same alarm, but what came between is unknown (Codex, on #8, round 5). Two: one alone could
  // be the start of a packet still coming; the second makes the reader throw bytes away.
  fake.set_alarm_ids({22});
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 2000ms));
  fake.knobs.corrupt_packets = 2;
  const auto until = std::chrono::steady_clock::now() + 1s;
  while (fake.knobs.corrupt_packets > 0 && std::chrono::steady_clock::now() < until) {
    std::this_thread::sleep_for(500us);
  }
  fake.knobs.feedback_paused = true;  // no good packet after the broken ones, for now
  std::this_thread::sleep_for(3ms);   // the broken ones read
  bool said = false;
  const auto lost_at = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - lost_at < 30ms) {
    cycle();
    said = said || state_of("alarm_ids_known") == 1.0;
    std::this_thread::sleep_for(1ms);
  }
  fake.knobs.feedback_paused = false;
  EXPECT_FALSE(said);
}

TEST_F(DashboardTest, AClearIsNotSentOnFeedbackThatWentQuietWhileItWaited)
{
  // Judged on a fresh packet, then held up (waiting for mutex_, say) while 30004 goes quiet:
  // ClearError() is not sent (Codex, on #8, round 6).
  fake.raise_alarm();
  FakeNova2s * controller = &fake;
  dashboard->set_before_clear_check_for_test([controller] {
      controller->knobs.feedback_paused = true;
      std::this_thread::sleep_for(80ms);  // longer than stale_after_ms (50)
    });
  ASSERT_TRUE(bring_up());
  EXPECT_EQ(ask(RequestKind::kClearError).result, RequestResult::kNoFeedback);
  EXPECT_EQ(fake.count("ClearError"), 0u);
  fake.knobs.feedback_paused = false;
}

TEST_F(DashboardTest, DeactivatingWaitsForTheWorkersOwnRead)
{
  fake.raise_alarm();
  fake.knobs.swallow_error_id = true;  // the read waits its whole reply_timeout_ms (200)
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return fake.count("GetErrorID") == 1;}, 1000ms));
  const auto began = std::chrono::steady_clock::now();
  ASSERT_EQ(dashboard->on_deactivate(state), CallbackReturn::SUCCESS);
  const auto took = std::chrono::steady_clock::now() - began;
  // It returned only once the read had ended, and nothing goes out after it.
  EXPECT_GT(took, 50ms);
  std::this_thread::sleep_for(1500ms);
  EXPECT_EQ(fake.count("GetErrorID"), 1u);
}

TEST_F(DashboardTest, AnUnreadableReplyIsNotKnownAndNotAskedFasterThanOnceASecond)
{
  fake.set_error_id_reply("[[22],[x]]");
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  std::this_thread::sleep_for(1500ms);
  cycle();
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
  EXPECT_EQ(state_of("alarm_id_count"), 0.0);
  EXPECT_GE(fake.count("GetErrorID"), 1u);
  EXPECT_LE(fake.count("GetErrorID"), 2u);
}

TEST_F(DashboardTest, MoreThanThirtyTwoIsNotKnown)
{
  std::vector<int> many;
  for (int i = 0; i < 33; ++i) {many.push_back(i + 1);}
  fake.set_alarm_ids(many);
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return fake.count("GetErrorID") >= 1;}, 1000ms));
  std::this_thread::sleep_for(100ms);
  cycle();
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
}

TEST_F(DashboardTest, ALostGetErrorIdIsNotKnownAndTheNextRequestStillGoes)
{
  fake.knobs.swallow_error_id = true;
  fake.raise_alarm();
  ASSERT_TRUE(bring_up());
  ASSERT_TRUE(wait_until([&] {return fake.count("GetErrorID") >= 1;}, 1000ms));
  std::this_thread::sleep_for(300ms);  // past the dashboard's reply_timeout_ms (200)
  cycle();
  EXPECT_EQ(state_of("alarm_ids_known"), 0.0);
  EXPECT_EQ(ask(RequestKind::kReadInput, 1).result, RequestResult::kDone);  // a new connection
  fake.knobs.swallow_error_id = false;
  ASSERT_TRUE(wait_until([&] {return state_of("alarm_ids_known") == 1.0;}, 2000ms));
  EXPECT_EQ(alarm_ids_said(), (std::vector<double>{22}));
}
