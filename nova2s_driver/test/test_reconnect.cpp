// After the LAN is unplugged (2026-12-24, nova2s reconnect contract): how old a packet may be
// while nothing is commanded (idle_stale_after_ms), and the arm and the dashboard going to
// ERROR and being configured again, against the fake controller only. The lifecycle calls are
// made as the controller manager makes them for set_hardware_component_state (unconfigured ->
// inactive -> active); tools/check_dashboard_services.py does the same through a real one.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "description.hpp"
#include "fake_nova2s.hpp"
#include "hardware_interface/component_parser.hpp"
#include "nova2s_driver/arm_fault.hpp"
#include "nova2s_driver/nova2s_dashboard.hpp"
#include "nova2s_driver/nova2s_system.hpp"

using namespace nova2s_driver;
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using namespace std::chrono_literals;

namespace
{
ParamMap read_only_params(int dashboard_port, int feedback_port)
{
  return {
    {"robot_ip", "127.0.0.1"}, {"dashboard_port", std::to_string(dashboard_port)},
    {"feedback_port", std::to_string(feedback_port)}, {"read_only", "true"},
    {"stale_after_ms", "50"}, {"connect_timeout_ms", "300"}};
}

hardware_interface::HardwareInfo dashboard_description(int dashboard_port, int feedback_port)
{
  const ParamMap hardware{
    {"robot_ip", "127.0.0.1"}, {"dashboard_port", std::to_string(dashboard_port)},
    {"feedback_port", std::to_string(feedback_port)}, {"connect_timeout_ms", "300"},
    {"reply_timeout_ms", "200"}, {"power_timeout_ms", "400"}, {"stale_after_ms", "50"},
    {"at_rest_below_deg_s", "0.5"}, {"outputs", "8"}, {"inputs", "8"}};
  std::string urdf =
    "<?xml version=\"1.0\"?><robot name=\"nova2s\"><link name=\"base_link\"/>"
    "<ros2_control name=\"nova2s_dashboard\" type=\"system\"><hardware>"
    "<plugin>nova2s_driver/Nova2sDashboard</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware></ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

double value_of(const std::vector<hardware_interface::StateInterface> & states,
  const std::string & name)
{
  for (const auto & s : states) {
    if (s.get_name() == name) {return s.get_value();}
  }
  return NAN;
}

ArmFaultKind kind_of(int dashboard_port)
{
  return static_cast<ArmFaultKind>(
    arm_fault_for("127.0.0.1", static_cast<std::uint16_t>(dashboard_port))->kind.load());
}

bool stop_unconfirmed_of(int dashboard_port)
{
  return arm_fault_for("127.0.0.1", static_cast<std::uint16_t>(dashboard_port))->stop_unconfirmed;
}

double ms_since(std::chrono::steady_clock::time_point t)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
}

// Calls `read` every 8 ms for `how_long`; the first ERROR, or OK.
template<typename Read>
return_type read_for(std::chrono::milliseconds how_long, Read read)
{
  const auto until = std::chrono::steady_clock::now() + how_long;
  while (std::chrono::steady_clock::now() < until) {
    if (read() != return_type::OK) {return return_type::ERROR;}
    std::this_thread::sleep_for(8ms);
  }
  return return_type::OK;
}

// What the arm and the dashboard may send on the way up again: the probe, and nothing else.
void expect_only_probes(const FakeNova2s & fake)
{
  for (const auto & s : fake.sentences()) {
    EXPECT_EQ(s.rfind("RobotMode(", 0), 0u) << "sent on reconnecting: " << s;
  }
}

class ReconnectTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    fake.emplace();
    dp = fake->dashboard_port();
    fp = fake->feedback_port();
  }

  void TearDown() override
  {
    arm.reset();
    dashboard.reset();
    if (fake) {
      for (const char * never :
        {"EnableRobot", "DisableRobot", "ClearError", "RequestControl", "PowerOn", "StartDrag",
          "StopDrag"})
      {
        EXPECT_EQ(fake->count(never), 0u) << never;
      }
    }
  }

  void make_arm(const ParamMap & params, bool commanding)
  {
    arm = std::make_unique<Nova2sSystem>();
    ASSERT_EQ(
      arm->on_init(description(params, {1, 2, 3, 4, 5, 6}, {1, 1, 1, 1, 1, 1}, true, commanding)),
      CallbackReturn::SUCCESS);
    arm_states = arm->export_state_interfaces();
    arm_commands = arm->export_command_interfaces();
  }

  void make_dashboard()
  {
    dashboard = std::make_unique<Nova2sDashboard>();
    ASSERT_EQ(dashboard->on_init(dashboard_description(dp, fp)), CallbackReturn::SUCCESS);
    dashboard_states = dashboard->export_state_interfaces();
    dashboard_commands = dashboard->export_command_interfaces();
  }

  return_type arm_read()
  {
    const auto r = arm->read(time, period);
    // The controller manager calls write() on an active hardware every cycle too.
    if (r == return_type::OK && !arm_commands.empty()) {return arm->write(time, period);}
    return r;
  }
  return_type dashboard_read() {return dashboard->read(time, period);}

  std::optional<FakeNova2s> fake;
  int dp = 0;
  int fp = 0;
  std::unique_ptr<Nova2sSystem> arm;
  std::unique_ptr<Nova2sDashboard> dashboard;
  std::vector<hardware_interface::StateInterface> arm_states;
  std::vector<hardware_interface::CommandInterface> arm_commands;
  std::vector<hardware_interface::StateInterface> dashboard_states;
  std::vector<hardware_interface::CommandInterface> dashboard_commands;
  rclcpp_lifecycle::State state;
  rclcpp::Time time{0, 0, RCL_STEADY_TIME};
  rclcpp::Duration period{0, 8000000};
};
}  // namespace

// --- idle_stale_after_ms: only while nothing is commanded ---

TEST_F(ReconnectTest, AReadOnlyArmRidesOutAGapLongerThanStaleAfterMs)
{
  make_arm(read_only_params(dp, fp), false);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(read_for(100ms, [this] {return arm_read();}), return_type::OK);
  fake->knobs.feedback_paused = true;  // 200 ms: longer than stale_after_ms (50), not 500
  EXPECT_EQ(read_for(200ms, [this] {return arm_read();}), return_type::OK) << arm->fault();
  // No error, but the old position is not shown as the present one (Codex, on #13).
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/position")));
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/velocity")));
  fake->knobs.feedback_paused = false;
  EXPECT_EQ(read_for(100ms, [this] {return arm_read();}), return_type::OK) << arm->fault();
  EXPECT_FALSE(std::isnan(value_of(arm_states, "joint1/position")));
  // Longer than idle_stale_after_ms (500 when left out): ERROR, and nothing reads as the arm.
  fake->knobs.feedback_paused = true;
  const auto quiet = std::chrono::steady_clock::now();
  EXPECT_EQ(read_for(1000ms, [this] {return arm_read();}), return_type::ERROR);
  const double noticed_ms = ms_since(quiet);
  EXPECT_GT(noticed_ms, 450);
  EXPECT_LT(noticed_ms, 500 + 8 + 50);
  EXPECT_NE(arm->fault().find("idle_stale_after_ms 500"), std::string::npos) << arm->fault();
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/position")));
  EXPECT_TRUE(fake->sentences().empty());
}

TEST_F(ReconnectTest, ActivatedInAGapTheOldPositionIsNotShown)
{
  make_arm(read_only_params(dp, fp), false);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  fake->knobs.feedback_paused = true;
  std::this_thread::sleep_for(200ms);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/position")));
  fake->knobs.feedback_paused = false;
  EXPECT_EQ(read_for(100ms, [this] {return arm_read();}), return_type::OK) << arm->fault();
  EXPECT_FALSE(std::isnan(value_of(arm_states, "joint1/position")));
}

TEST_F(ReconnectTest, AnInactiveCommandingArmRidesOutTheGapAndAnActiveOneDoesNot)
{
  make_arm(commanding_params(dp, fp), true);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  // Inactive (servo off): the controller manager reads it, nothing is commanded.
  ASSERT_EQ(read_for(100ms, [this] {return arm->read(time, period);}), return_type::OK);
  fake->knobs.feedback_paused = true;
  EXPECT_EQ(read_for(200ms, [this] {return arm->read(time, period);}), return_type::OK)
    << arm->fault();
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/position")));
  fake->knobs.feedback_paused = false;
  ASSERT_EQ(read_for(100ms, [this] {return arm->read(time, period);}), return_type::OK);
  EXPECT_FALSE(std::isnan(value_of(arm_states, "joint1/position")));
  // Active: stale_after_ms (50) as before, and the arm is stopped.
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  for (auto & c : arm_commands) {(void)c.set_value(value_of(arm_states, c.get_prefix_name() + "/position"));}
  ASSERT_EQ(read_for(100ms, [this] {return arm_read();}), return_type::OK) << arm->fault();
  fake->knobs.feedback_paused = true;
  const auto quiet = std::chrono::steady_clock::now();
  EXPECT_EQ(read_for(300ms, [this] {return arm_read();}), return_type::ERROR);
  EXPECT_LT(ms_since(quiet), 50 + 8 + 16);
  EXPECT_NE(arm->fault().find("(stale_after_ms 50)"), std::string::npos) << arm->fault();
}

TEST_F(ReconnectTest, TheDashboardRidesOutAGapAndGoesToErrorWhenTheStreamIsLost)
{
  make_dashboard();
  ASSERT_EQ(dashboard->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(read_for(100ms, [this] {return dashboard_read();}), return_type::OK);
  EXPECT_FALSE(std::isnan(value_of(dashboard_states, "nova2s_dashboard/robot_mode")));
  fake->knobs.feedback_paused = true;
  // Shown as not known after stale_after_ms, as before; no error before idle_stale_after_ms.
  EXPECT_EQ(read_for(200ms, [this] {return dashboard_read();}), return_type::OK);
  EXPECT_TRUE(std::isnan(value_of(dashboard_states, "nova2s_dashboard/robot_mode")));
  const auto quiet = std::chrono::steady_clock::now() - 200ms;
  EXPECT_EQ(read_for(1000ms, [this] {return dashboard_read();}), return_type::ERROR);
  EXPECT_LT(ms_since(quiet), 500 + 8 + 50);
  EXPECT_EQ(dashboard->on_error(state), CallbackReturn::SUCCESS);
  for (const char * n : {"robot_mode", "safety_state", "feedback_age_ms", "tool_index"}) {
    EXPECT_TRUE(std::isnan(value_of(dashboard_states, std::string("nova2s_dashboard/") + n)))
      << n;
  }
  EXPECT_EQ(value_of(dashboard_states, "nova2s_dashboard/alarm_ids_known"), 0.0);
}

// --- configured again after the ERROR ---

// The controller gone (its connections closed), then back on the same ports: the arm and the
// dashboard go to ERROR; configuring them fails while it is gone, and can be tried again; once
// it is back, configure and activate bring the readings back. Nothing but the probe is sent.
TEST_F(ReconnectTest, TheArmAndTheDashboardConfigureAgainOnceTheControllerIsBack)
{
  fake->set_q_deg({10, 20, 30, 40, 50, 60});
  make_arm(commanding_params(dp, fp), true);
  make_dashboard();
  ASSERT_EQ(dashboard->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);  // inactive: servo off

  fake.reset();  // the controller goes away
  EXPECT_EQ(read_for(1000ms, [this] {return arm->read(time, period);}), return_type::ERROR);
  EXPECT_EQ(read_for(1000ms, [this] {return dashboard_read();}), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/position")));

  // Tried while it is gone: FAILURE (the component stays unconfigured), as often as asked.
  for (int i = 0; i < 2; ++i) {
    EXPECT_EQ(dashboard->on_configure(state), CallbackReturn::FAILURE);
    EXPECT_EQ(arm->on_configure(state), CallbackReturn::FAILURE);
  }

  fake.emplace(dp, fp);  // back, on the same ports
  fake->set_q_deg({11, 21, 31, 41, 51, 61});
  ASSERT_EQ(dashboard->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  // The dashboard, back first, says why the arm hardware went (2026-12-25): the supervisor
  // reconnects the arm on this alone. A failed configure of the arm did not clear it.
  ASSERT_EQ(dashboard_read(), return_type::OK);
  EXPECT_EQ(
    value_of(dashboard_states, "nova2s_dashboard/arm_fault_kind"),
    static_cast<double>(ArmFaultKind::kCommunication));
  EXPECT_EQ(value_of(dashboard_states, "nova2s_dashboard/arm_stop_unconfirmed"), 0.0);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard_read(), return_type::OK);
  EXPECT_EQ(value_of(dashboard_states, "nova2s_dashboard/arm_fault_kind"), 0.0);
  ASSERT_EQ(read_for(100ms, [this] {return arm->read(time, period);}), return_type::OK)
    << arm->fault();
  ASSERT_EQ(read_for(100ms, [this] {return dashboard_read();}), return_type::OK);
  EXPECT_NEAR(value_of(arm_states, "joint1/position"), 11 * M_PI / 180.0, 1e-9);
  EXPECT_EQ(value_of(dashboard_states, "nova2s_dashboard/robot_mode"), 5.0);
  expect_only_probes(*fake);
  // And the arm can be activated again (a person's servo on), on the new connection.
  EXPECT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(arm->on_deactivate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(fake->count("ServoJ"), 0u);
}

// The LAN unplugged: the controller still listens (here) but sends nothing. Configuring fails
// for want of a packet, and succeeds once the stream comes again.
TEST_F(ReconnectTest, ConfiguringFailsWhileTheStreamIsSilentAndSucceedsOnceItComes)
{
  make_arm(read_only_params(dp, fp), false);
  make_dashboard();
  ASSERT_EQ(dashboard->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);

  fake->knobs.feedback_paused = true;
  EXPECT_EQ(read_for(1000ms, [this] {return arm_read();}), return_type::ERROR);
  EXPECT_EQ(read_for(1000ms, [this] {return dashboard_read();}), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(arm->on_configure(state), CallbackReturn::FAILURE);
  EXPECT_EQ(dashboard->on_configure(state), CallbackReturn::FAILURE);

  fake->knobs.feedback_paused = false;
  ASSERT_EQ(dashboard->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(read_for(100ms, [this] {return arm_read();}), return_type::OK) << arm->fault();
  EXPECT_EQ(read_for(100ms, [this] {return dashboard_read();}), return_type::OK);
  EXPECT_FALSE(std::isnan(value_of(arm_states, "joint1/position")));
  expect_only_probes(*fake);
}

// Lost while servoing (Codex, on #13): ServoJ went out, then the controller goes away. The arm
// goes to ERROR, its Stop() cannot be confirmed; configuring fails while it is gone, and once it
// is back the arm comes back inactive with the latch cleared. Nothing of before is sent to the
// controller that is back: no ServoJ, no power or alarm sentence, only the probe.
TEST_F(ReconnectTest, LostWhileServoingTheArmComesBackInactiveAndSendsNothingOfBefore)
{
  make_arm(commanding_params(dp, fp), true);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  const auto began = std::chrono::steady_clock::now();
  auto ramp = [this, began] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      (void)arm_commands[0].set_value(std::min(5.0, 20.0 * t) * M_PI / 180.0);
      for (std::size_t i = 1; i < arm_commands.size(); ++i) {(void)arm_commands[i].set_value(0.0);}
      return arm_read();
    };
  ASSERT_EQ(read_for(300ms, ramp), return_type::OK) << arm->fault();
  ASSERT_GT(fake->count("ServoJ"), 0u);

  fake.reset();  // gone mid-motion
  EXPECT_EQ(read_for(1000ms, ramp), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);  // Stop() cannot be sent nor seen
  EXPECT_TRUE(std::isnan(value_of(arm_states, "joint1/position")));
  EXPECT_EQ(arm->on_configure(state), CallbackReturn::FAILURE);
  // A lost connection, and the stop it asked for not confirmed: both said (2026-12-25).
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kCommunication);
  EXPECT_TRUE(stop_unconfirmed_of(dp));

  fake.emplace(dp, fp);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);  // inactive, as the supervisor leaves it
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kNone);
  EXPECT_FALSE(stop_unconfirmed_of(dp));
  ASSERT_EQ(read_for(200ms, [this] {return arm->read(time, period);}), return_type::OK)
    << arm->fault();
  EXPECT_FALSE(std::isnan(value_of(arm_states, "joint1/position")));
  std::this_thread::sleep_for(100ms);
  expect_only_probes(*fake);
  EXPECT_EQ(fake->count("ServoJ"), 0u);
}

// --- what the arm hardware faulted for (2026-12-25, nova2s fault-kind contract) ---

// An alarm while servoing: the kind is ALARM, not COMMUNICATION, and stays so while the arm is
// down, so the supervisor leaves it to a person. The dashboard shows it with the feedback fresh.
TEST_F(ReconnectTest, AnAlarmWhileServoingIsSaidAsAnAlarm)
{
  make_dashboard();
  ASSERT_EQ(dashboard->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(dashboard->on_activate(state), CallbackReturn::SUCCESS);
  make_arm(commanding_params(dp, fp), true);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  for (auto & c : arm_commands) {(void)c.set_value(value_of(arm_states, c.get_prefix_name() + "/position"));}
  ASSERT_EQ(read_for(100ms, [this] {return arm_read();}), return_type::OK) << arm->fault();
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kNone);
  fake->raise_alarm();
  EXPECT_EQ(read_for(500ms, [this] {return arm_read();}), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kAlarm) << arm->fault();
  ASSERT_EQ(dashboard_read(), return_type::OK);
  EXPECT_EQ(
    value_of(dashboard_states, "nova2s_dashboard/arm_fault_kind"),
    static_cast<double>(ArmFaultKind::kAlarm));
  // The first kind is kept: the stream lost afterwards does not make it COMMUNICATION.
  fake.reset();
  EXPECT_EQ(arm->on_configure(state), CallbackReturn::FAILURE);
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kAlarm);
}

// The controller stops answering ServoJ (the port up, 30004 still coming): COMMUNICATION.
TEST_F(ReconnectTest, AServoJLeftUnansweredIsSaidAsCommunication)
{
  make_arm(commanding_params(dp, fp), true);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  fake->knobs.swallow_servoj_after = 0;
  const auto began = std::chrono::steady_clock::now();
  auto ramp = [this, began] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      (void)arm_commands[0].set_value(std::min(5.0, 20.0 * t) * M_PI / 180.0);
      for (std::size_t i = 1; i < arm_commands.size(); ++i) {(void)arm_commands[i].set_value(0.0);}
      return arm_read();
    };
  EXPECT_EQ(read_for(2000ms, ramp), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kCommunication) << arm->fault();
}

// A ServoJ refused by the controller is not a lost connection: OTHER.
TEST_F(ReconnectTest, AServoJRefusedIsNotSaidAsCommunication)
{
  make_arm(commanding_params(dp, fp), true);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  fake->knobs.servoj_error_id = -1;
  const auto began = std::chrono::steady_clock::now();
  auto ramp = [this, began] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      (void)arm_commands[0].set_value(std::min(5.0, 20.0 * t) * M_PI / 180.0);
      for (std::size_t i = 1; i < arm_commands.size(); ++i) {(void)arm_commands[i].set_value(0.0);}
      return arm_read();
    };
  EXPECT_EQ(read_for(2000ms, ramp), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kOther) << arm->fault();
}

// ServoJ left unanswered, then Stop() refused: the controller was heard after the stop, so this is
// not a lost connection but a stop not confirmed with the link up (Claude stand-in, on the
// fault-kind change): STOP_UNCONFIRMED, which the supervisor leaves to a person.
TEST_F(ReconnectTest, AStopNotConfirmedWithTheLinkUpIsNotSaidAsCommunication)
{
  make_arm(commanding_params(dp, fp), true);
  ASSERT_EQ(arm->on_configure(state), CallbackReturn::SUCCESS);
  ASSERT_EQ(arm->on_activate(state), CallbackReturn::SUCCESS);
  fake->knobs.swallow_servoj_after = 0;
  fake->knobs.stop_error_id = -1;
  const auto began = std::chrono::steady_clock::now();
  auto ramp = [this, began] {
      const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count();
      (void)arm_commands[0].set_value(std::min(5.0, 20.0 * t) * M_PI / 180.0);
      for (std::size_t i = 1; i < arm_commands.size(); ++i) {(void)arm_commands[i].set_value(0.0);}
      return arm_read();
    };
  EXPECT_EQ(read_for(2000ms, ramp), return_type::ERROR);
  ASSERT_EQ(arm->on_error(state), CallbackReturn::SUCCESS);
  EXPECT_EQ(kind_of(dp), ArmFaultKind::kStopUnconfirmed) << arm->fault();
  EXPECT_TRUE(stop_unconfirmed_of(dp));
}

// The record's numbers are SafetyState's (the dashboard controller copies the number as it is).
TEST(ArmFaultRecord, KeepsTheFirstKindAndRaisesALinkUpStopOverCommunicationOnly)
{
  ArmFaultRecord r;
  r.note(ArmFaultKind::kCommunication);
  r.note(ArmFaultKind::kAlarm);
  EXPECT_EQ(r.kind.load(), static_cast<std::uint8_t>(ArmFaultKind::kCommunication));
  r.stop_unconfirmed_with_the_link_up();
  EXPECT_EQ(r.kind.load(), static_cast<std::uint8_t>(ArmFaultKind::kStopUnconfirmed));
  EXPECT_TRUE(r.stop_unconfirmed);
  r.clear();
  r.note(ArmFaultKind::kCollision);
  r.stop_unconfirmed_with_the_link_up();
  EXPECT_EQ(r.kind.load(), static_cast<std::uint8_t>(ArmFaultKind::kCollision));
}
