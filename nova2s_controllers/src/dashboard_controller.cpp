#include "nova2s_controllers/dashboard_controller.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "rclcpp/version.h"

namespace nova2s_controllers
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;
using nova2s_msgs::msg::DashboardResult;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

// Command interfaces, in the order claimed.
// Writes a command interface and says whether it was written. Jazzy's set_value says so;
// Humble's returns nothing and cannot fail.
template<typename Interface>
bool put(Interface & interface, double value)
{
  if constexpr (std::is_same_v<decltype(interface.set_value(value)), bool>) {
    return interface.set_value(value);
  } else {
    interface.set_value(value);
    return true;
  }
}

// The largest request number the hardware takes (Nova2sDashboard): 2^53 - 1.
constexpr double kLargestSeq = 9007199254740991.0;
const std::vector<std::string> kCommands = {
  "request_kind", "request_terminal", "request_value", "request_seq"};
enum Command : std::size_t {kCmdKind, kCmdTerminal, kCmdValue, kCmdSeq};

// The most alarm numbers the hardware says (Nova2sDashboard's kMaxAlarmIds): alarm_id_1..32.
constexpr std::size_t kMaxAlarmIds = 32;

// State interfaces, in the order claimed.
std::vector<std::string> state_names()
{
  std::vector<std::string> names = {
    "robot_mode", "enable_status", "running_status", "error_status", "collision_state",
    "safety_state", "feedback_age_ms", "request_done", "request_result", "request_value",
    "request_error_id", "request_busy", "alarm_ids_known", "alarm_id_count"};
  for (std::size_t i = 0; i < kMaxAlarmIds; ++i) {
    names.push_back("alarm_id_" + std::to_string(i + 1));
  }
  // Nova2sDashboard's kToolStateNames, in its order (2026-12-24).
  for (const char * n : {"tool_index", "tool_x_mm", "tool_y_mm", "tool_z_mm", "tool_rx_deg",
      "tool_ry_deg", "tool_rz_deg", "payload_mass_kg", "payload_cog_x_mm", "payload_cog_y_mm",
      "payload_cog_z_mm"})
  {
    names.push_back(n);
  }
  // Nova2sDashboard's copy of the arm hardware's last fault (2026-12-25).
  names.push_back("arm_fault_kind");
  names.push_back("arm_stop_unconfirmed");
  return names;
}
const std::vector<std::string> kStates = state_names();
enum State : std::size_t
{
  kRobotMode, kEnableStatus, kRunningStatus, kErrorStatus, kCollisionState, kSafetyState,
  kFeedbackAgeMs, kDone, kResult, kValue, kErrorId, kBusy, kAlarmIdsKnown, kAlarmIdCount,
  kAlarmId1,  // .. kAlarmId1 + kMaxAlarmIds - 1
  kToolIndex = kAlarmId1 + kMaxAlarmIds,
  kToolXMm, kToolYMm, kToolZMm, kToolRxDeg, kToolRyDeg, kToolRzDeg,
  kPayloadMassKg, kPayloadCogXMm, kPayloadCogYMm, kPayloadCogZMm,
  kArmFaultKind, kArmStopUnconfirmed,
};
constexpr std::size_t kToolStates = 11;  // kToolIndex .. kPayloadCogZMm

bool bit_low(std::uint8_t raw, int bit) {return (raw & (1u << bit)) == 0;}
}  // namespace

std::string meaning_of(std::uint8_t code)
{
  switch (code) {
    case DashboardResult::NONE: return "none";
    case DashboardResult::DONE: return "done";
    case DashboardResult::BUSY: return "another request had not finished; this one was not sent";
    case DashboardResult::INVALID: return "invalid: unknown kind, terminal outside the cell's, or a level not 0/1";
    case DashboardResult::ARM_SERVOING: return "the arm hardware is active (servoing); deactivate it first (a read goes through only while the arm is at rest with nothing of its own queued)";
    case DashboardResult::PORT_UNUSABLE: return "the command port could not be opened; the next request tries again";
    case DashboardResult::NO_FEEDBACK: return "no fresh 30004 packet";
    case DashboardResult::WRONG_STATE: return "not in the state this changes (enable from DISABLED, disable from ENABLE, clear in an alarm, request_control from POWER_OFF or DISABLED, start_drag from ENABLE, stop_drag from BACKDRIVE)";
    case DashboardResult::MOVING: return "the arm is moving";
    case DashboardResult::ALARM: return "the controller is in an alarm; clear it first";
    case DashboardResult::CONTROLLER_REFUSED: return "the controller refused it (error_id)";
    case DashboardResult::NO_ANSWER: return "no reply in time: it may or may not have run (read the state to know); the next request opens a new connection";
    case DashboardResult::NOT_REACHED: return "taken, but the mode asked for was not seen in time (value: the mode seen)";
    case DashboardResult::STILL_IN_ALARM: return "ClearError() was taken but the alarm is still there";
    case DashboardResult::MOVED_AFTER_CLEAR: return "the arm moved after ClearError(); Stop() was tried; whether it was sent and the arm stopped is unknown";
    case DashboardResult::READBACK_DIFFERS: return "the output read back is not what was set";
    case DashboardResult::CANCELLED: return "the dashboard hardware was deactivated before this started; not sent";
    case DashboardResult::NOT_ANSWERED_BY_HARDWARE: return "the hardware did not answer in time (or this controller is not active); whether it ran is unknown";
  }
  return "unknown code " + std::to_string(code);
}

CallbackReturn DashboardController::on_init()
{
  try {
    auto_declare<std::string>("dashboard", "");
    auto_declare<double>("answer_timeout_s", 0.0);
    auto_declare<double>("safety_state_rate_hz", 0.0);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration DashboardController::command_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & n : kCommands) {c.names.push_back(name_of(n));}
  return c;
}

InterfaceConfiguration DashboardController::state_interface_configuration() const
{
  InterfaceConfiguration c{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & n : kStates) {c.names.push_back(name_of(n));}
  return c;
}

CallbackReturn DashboardController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  // Its services are closed to all but the supervisor by SROS2 rules on *_controller names
  // (README): under any other name they would be open (Codex, on #2 to #4 together, round 9).
  const std::string name = node->get_name();
  const std::string suffix = "_controller";
  if (name.size() <= suffix.size() ||
    name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0)
  {
    RCLCPP_ERROR(
      node->get_logger(), "Refusing the name '%s': it must end in '_controller', the names "
      "SROS2 closes to all but the supervisor", name.c_str());
    return CallbackReturn::ERROR;
  }
  dashboard_ = node->get_parameter("dashboard").as_string();
  const double timeout_s = node->get_parameter("answer_timeout_s").as_double();
  const double rate_hz = node->get_parameter("safety_state_rate_hz").as_double();
  // No defaults: how long a power request may take is the hardware's power_timeout_ms (twice:
  // the reply, then the watch) and this must be longer, or a slow success reads as unknown.
  if (dashboard_.empty() || !(timeout_s > 0.0 && timeout_s <= 60.0) ||
    !(rate_hz > 0.0 && rate_hz <= 100.0))
  {
    RCLCPP_ERROR(
      node->get_logger(), "dashboard, answer_timeout_s (0, 60] and safety_state_rate_hz (0, 100] "
      "are required and have no default");
    return CallbackReturn::ERROR;
  }
  answer_timeout_ = std::chrono::milliseconds(static_cast<int>(timeout_s * 1000.0));
  publish_period_s_ = 1.0 / rate_hz;

  services_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  auto power = [this](Kind kind) {
      return [this, kind](
        const std::shared_ptr<nova2s_msgs::srv::Power::Request>,
        std::shared_ptr<nova2s_msgs::srv::Power::Response> response) {
               response->result = ask(kind, 0, 0.0);
             };
    };
  // Humble takes an rmw profile here; Jazzy takes rclcpp::QoS (and still the rmw one).
#if RCLCPP_VERSION_MAJOR >= 28
  const auto qos = rclcpp::ServicesQoS();
#else
  const auto qos = rmw_qos_profile_services_default;
#endif
  enable_ = node->create_service<nova2s_msgs::srv::Power>(
    "~/enable", power(Kind::kEnable), qos, services_group_);
  disable_ = node->create_service<nova2s_msgs::srv::Power>(
    "~/disable", power(Kind::kDisable), qos, services_group_);
  clear_error_ = node->create_service<nova2s_msgs::srv::Power>(
    "~/clear_error", power(Kind::kClearError), qos, services_group_);
  request_control_ = node->create_service<nova2s_msgs::srv::Power>(
    "~/request_control", power(Kind::kRequestControl), qos, services_group_);
  start_drag_ = node->create_service<nova2s_msgs::srv::Power>(
    "~/start_drag", power(Kind::kStartDrag), qos, services_group_);
  stop_drag_ = node->create_service<nova2s_msgs::srv::Power>(
    "~/stop_drag", power(Kind::kStopDrag), qos, services_group_);
  set_output_ = node->create_service<nova2s_msgs::srv::SetOutput>(
    "~/set_output",
    [this](const std::shared_ptr<nova2s_msgs::srv::SetOutput::Request> request,
    std::shared_ptr<nova2s_msgs::srv::SetOutput::Response> response) {
      response->result = ask(Kind::kSetOutput, request->terminal, request->level ? 1.0 : 0.0);
    }, qos, services_group_);
  auto read = [this](Kind kind) {
      return [this, kind](
        const std::shared_ptr<nova2s_msgs::srv::ReadSignal::Request> request,
        std::shared_ptr<nova2s_msgs::srv::ReadSignal::Response> response) {
               response->result = ask(kind, request->terminal, 0.0);
             };
    };
  read_input_ = node->create_service<nova2s_msgs::srv::ReadSignal>(
    "~/read_input", read(Kind::kReadInput), qos, services_group_);
  read_output_ = node->create_service<nova2s_msgs::srv::ReadSignal>(
    "~/read_output", read(Kind::kReadOutput), qos, services_group_);

  safety_publisher_ = node->create_publisher<nova2s_msgs::msg::SafetyState>(
    "~/safety_state", rclcpp::SystemDefaultsQoS());
  safety_ = std::make_unique<realtime_tools::RealtimePublisher<nova2s_msgs::msg::SafetyState>>(
    safety_publisher_);
  // Room for every alarm number once, so update() does not allocate for them.
  safety_->lock();
  safety_->msg_.alarm_ids.reserve(kMaxAlarmIds);
  safety_->unlock();
  return CallbackReturn::SUCCESS;
}

CallbackReturn DashboardController::on_activate(const rclcpp_lifecycle::State &)
{
  std::lock_guard<std::mutex> lock(mutex_);
  // Greater than anything the hardware has seen: what it last finished, and what the command
  // interface still holds (the hardware ignores a number not greater than the last).
  // Only numbers the hardware would take (whole, 0..2^53-1) count: a number left beyond them
  // would stop the count, as adding 1 to it changes nothing (Codex, on #2 and #3, round 7).
  auto usable = [](double v) {
      return std::isfinite(v) && v >= 0.0 && v <= kLargestSeq && std::floor(v) == v ? v : 0.0;
    };
  const double done = state(kDone);
  const double held = command_interfaces_[kCmdSeq].get_value();
  next_seq_ = std::max(usable(done), usable(held)) + 1.0;
  pending_.reset();
  ++activation_;
  published_once_ = false;
  active_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn DashboardController::on_deactivate(const rclcpp_lifecycle::State &)
{
  active_ = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pending_ && !pending_->answered) {
      pending_->answered = true;
      pending_->result.code = DashboardResult::NOT_ANSWERED_BY_HARDWARE;
    }
  }
  answered_.notify_all();
  return CallbackReturn::SUCCESS;
}

double DashboardController::state(std::size_t index) const
{
  return state_interfaces_[index].get_value();
}

DashboardResult DashboardController::ask(Kind kind, int terminal, double value)
{
  DashboardResult out;
  out.value = kNan;
  std::unique_lock<std::mutex> lock(mutex_);
  if (!active_) {
    out.code = DashboardResult::NOT_ANSWERED_BY_HARDWARE;
    out.meaning = meaning_of(out.code);
    return out;
  }
  if (pending_) {
    out.code = DashboardResult::BUSY;
    out.meaning = meaning_of(out.code);
    return out;
  }
  if (next_seq_ > kLargestSeq) {
    // The hardware takes no number beyond 2^53 - 1 (Codex, on #2 to #4 together, round 12).
    RCLCPP_ERROR(
      get_node()->get_logger(), "Request numbers are used up: recreate the dashboard hardware "
      "and this controller");
    out.code = DashboardResult::INVALID;
    out.meaning = "request numbers are used up; recreate the dashboard hardware and this controller";
    return out;
  }
  Pending p;
  p.seq = next_seq_;
  p.activation = activation_;
  next_seq_ += 1.0;
  p.kind = kind;
  p.terminal = terminal;
  p.value = value;
  pending_ = p;
  const double seq = p.seq;
  const std::uint64_t activation = p.activation;
  // Ours only while both match: after a deactivation and an activation another request may
  // stand in pending_, even with the same seq. It is never ours to read or to clear.
  auto mine = [&] {
      return pending_ && pending_->seq == seq && pending_->activation == activation;
    };
  answered_.wait_for(lock, answer_timeout_, [&] {return !mine() || pending_->answered;});
  if (mine() && pending_->answered) {
    out = pending_->result;
  } else {
    // It may have been written and may still run: unknown, never "not sent".
    out.code = DashboardResult::NOT_ANSWERED_BY_HARDWARE;
    out.error_id = 0;
  }
  if (mine()) {
    pending_.reset();
  }
  out.meaning = meaning_of(out.code);
  RCLCPP_INFO(
    get_node()->get_logger(), "Request %.0f (kind %d): %s", seq, static_cast<int>(kind),
    out.meaning.c_str());
  return out;
}

controller_interface::return_type DashboardController::update(
  const rclcpp::Time & time, const rclcpp::Duration &)
{
  // Never waits on a service: if the lock is taken, next cycle.
  std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
  if (lock.owns_lock() && pending_ && !pending_->answered) {
    if (!pending_->written) {
      // request_seq starts it, so it is written only once kind, terminal and value all are:
      // a kind left from before must never run under a new number (Codex, on #2 and #3, round 8).
      // Not written this cycle is tried again the next.
      if (put(command_interfaces_[kCmdKind], static_cast<double>(pending_->kind)) &&
        put(command_interfaces_[kCmdTerminal], pending_->terminal) &&
        put(command_interfaces_[kCmdValue], pending_->value) &&
        put(command_interfaces_[kCmdSeq], pending_->seq))
      {
        pending_->written = true;
      }
    } else if (state(kDone) == pending_->seq) {
      const double code = state(kResult);
      pending_->result.code = std::isfinite(code) && code >= 0 && code < 100 ?
        static_cast<std::uint8_t>(code) : DashboardResult::NOT_ANSWERED_BY_HARDWARE;
      pending_->result.value = state(kValue);
      const double error_id = state(kErrorId);
      pending_->result.error_id = std::isfinite(error_id) ? static_cast<int>(error_id) : 0;
      pending_->answered = true;
      lock.unlock();
      answered_.notify_all();
    } else if (state(kBusy) == pending_->seq) {
      // Refused by the hardware without being run (another request it had not finished).
      pending_->result.code = DashboardResult::BUSY;
      pending_->result.value = kNan;
      pending_->result.error_id = 0;
      pending_->answered = true;
      lock.unlock();
      answered_.notify_all();
    }
  }

  // A clock that went back (a simulation reset) publishes at once rather than waiting for it.
  if (!published_once_ || time < last_published_ ||
    (time - last_published_).seconds() >= publish_period_s_)
  {
    if (safety_ && safety_->trylock()) {
      auto & m = safety_->msg_;
      const double age_ms = state(kFeedbackAgeMs);
      const double mode = state(kRobotMode);
      m.stamp = time;
      m.fresh = std::isfinite(mode);
      m.feedback_age_s = std::isfinite(age_ms) ? age_ms / 1000.0 : kNan;
      m.robot_mode = m.fresh ? static_cast<std::uint64_t>(mode) : 0;
      m.enabled = m.fresh && state(kEnableStatus) != 0.0;
      m.running = m.fresh && state(kRunningStatus) != 0.0;
      // As the driver judges an alarm (in_alarm): ErrorStatus, or RobotMode ERROR (9)
      // (Codex, on #2 to #4 together, round 11).
      m.alarm = m.fresh && (state(kErrorStatus) != 0.0 || m.robot_mode == 9);
      m.collision_state = m.fresh ? static_cast<std::uint8_t>(state(kCollisionState)) : 0;
      const auto raw = m.fresh ? static_cast<std::uint8_t>(state(kSafetyState)) : 0;
      m.safety_state_raw = raw;
      m.readable = m.fresh && raw != 0;
      m.emergency_stop = m.readable && bit_low(raw, 0);
      m.protective_stop = m.readable && bit_low(raw, 1);
      m.reduced_mode = m.readable && bit_low(raw, 2);
      m.not_stopped = m.readable && bit_low(raw, 3);
      m.moving = m.readable && bit_low(raw, 4);
      m.system_emergency_stop = m.readable && bit_low(raw, 5);
      m.user_emergency_stop = m.readable && bit_low(raw, 6);
      // Only with an alarm, and only when the hardware read them for it: every number whole,
      // in int32, and as many as it says. Anything else says nothing.
      m.alarm_ids.clear();
      m.alarm_ids_known = false;
      const double count = state(kAlarmIdCount);
      if (m.alarm && state(kAlarmIdsKnown) == 1.0 && std::isfinite(count) && count >= 0.0 &&
        count <= static_cast<double>(kMaxAlarmIds) && std::floor(count) == count)
      {
        bool whole = true;
        for (std::size_t i = 0; i < static_cast<std::size_t>(count); ++i) {
          const double id = state(kAlarmId1 + i);
          if (!std::isfinite(id) || std::floor(id) != id || id < -2147483648.0 ||
            id > 2147483647.0)
          {
            whole = false;
            break;
          }
          m.alarm_ids.push_back(static_cast<std::int32_t>(id));
        }
        m.alarm_ids_known = whole;
        if (!whole) {m.alarm_ids.clear();}
      }
      // The tool and the load: shown only when fresh and every number is finite (and the
      // index an int8). Otherwise all 0 and tool_known false. Nothing is decided by them.
      bool tool_known = m.fresh;
      for (std::size_t i = 0; tool_known && i < kToolStates; ++i) {
        tool_known = std::isfinite(state(kToolIndex + i));
      }
      const double index = state(kToolIndex);
      tool_known = tool_known && std::floor(index) == index && index >= -128.0 && index <= 127.0;
      m.tool_known = tool_known;
      m.tool_index = tool_known ? static_cast<std::int8_t>(index) : 0;
      for (std::size_t i = 0; i < 3; ++i) {
        m.tool_position_mm[i] = tool_known ? state(kToolXMm + i) : 0.0;
        m.tool_rotation_deg[i] = tool_known ? state(kToolRxDeg + i) : 0.0;
        m.payload_cog_mm[i] = tool_known ? state(kPayloadCogXMm + i) : 0.0;
      }
      m.payload_mass_kg = tool_known ? state(kPayloadMassKg) : 0.0;
      // Whatever the feedback. A number this message does not name is OTHER, never NONE.
      const double fault = state(kArmFaultKind);
      m.arm_fault_kind = std::isfinite(fault) && std::floor(fault) == fault && fault >= 0.0 &&
        fault <= nova2s_msgs::msg::SafetyState::ARM_FAULT_OTHER ?
        static_cast<std::uint8_t>(fault) : nova2s_msgs::msg::SafetyState::ARM_FAULT_OTHER;
      m.arm_stop_unconfirmed = state(kArmStopUnconfirmed) != 0.0;
      safety_->unlockAndPublish();
      last_published_ = time;
      published_once_ = true;
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace nova2s_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  nova2s_controllers::DashboardController, controller_interface::ControllerInterface)
