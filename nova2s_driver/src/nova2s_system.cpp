#include "nova2s_driver/nova2s_system.hpp"
#include "nova2s_driver/nova2s_dashboard.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <future>
#include <limits>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "nova2s_driver/realtime.hpp"

namespace nova2s_driver
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

namespace
{
constexpr double kPi = 3.14159265358979323846;
double deg_to_rad(double deg) {return deg * kPi / 180.0;}
double rad_to_deg(double rad) {return rad * 180.0 / kPi;}

bool at_rest(const Feedback & f, double below_deg_s)
{
  if (f.running_status != 0) {return false;}
  for (double v : f.qd_actual_deg_s) {
    if (std::fabs(v) >= below_deg_s) {return false;}
  }
  return true;
}
}  // namespace

Nova2sSystem::~Nova2sSystem()
{
  end_servo_thread();
  if (active_) {stop_if_commanded("the hardware interface is being destroyed");}
  done_servoing();
  feedback_.stop();
  release_link(false);
}

DashboardLink::Result Nova2sSystem::call(const std::string & command, int timeout_ms)
{
  if (!link_) {return DashboardLink::Result{};}
  std::lock_guard<InheritingMutex> lock(link_->mutex);
  return link_->link.call(command, timeout_ms);
}

std::optional<DashboardLink::Result> Nova2sSystem::call_servoj(
  const std::string & sentence, std::uint64_t command_seq, std::uint64_t packet_seq)
{
  if (!link_) {return DashboardLink::Result{};}
  if (before_servoj_for_test_) {before_servoj_for_test_();}
  std::unique_lock<InheritingMutex> lock(link_->mutex, std::try_to_lock);
  bool waited = false;
  if (!lock.owns_lock()) {
    lock.lock();
    waited = true;
  }
  // After any wait for the port (the dashboard held it for a read) the step was judged on what
  // is now old: not sent, and the servo loop decides again at once from what is now (Codex, on #8).
  if (waited) {return std::nullopt;}
  // A late reply to a read the dashboard was lent the port for (and that it gave up on) may have
  // come since: skipped, so it does not hold this ServoJ back (design 4 (g2)). First, so that the
  // checks below are the last thing before the sentence goes out (Codex, on #8, round 3).
  if (link_->link.poisoned()) {
    link_->link.skip_late_replies();
    if (after_skip_for_test_) {after_skip_for_test_();}
  }
  if (!still_as_judged(command_seq, packet_seq)) {return std::nullopt;}
  auto & servo = link_->servo;
  servo.any_sent = true;
  servo.last_id_known = false;
  servo.last_sent_at = Clock::now();
  auto r = link_->link.call(sentence, config_.reply_timeout_ms);
  if (r.outcome == DashboardLink::Outcome::kAnswered && r.reply.error_id == 0) {
    if (auto id = queue_id_of(r.reply)) {
      servo.last_sent_id = *id;
      servo.last_id_known = true;
    }
  }
  return r;
}

bool Nova2sSystem::still_as_judged(std::uint64_t command_seq, std::uint64_t packet_seq)
{
  // The last thing before the sentence goes out, the port already held: everything at once,
  // in the one hold of mutex_ that raise_fault() and write() take too (Codex, on #8, rounds 1
  // to 5). The step must still stand on what it was judged from, the very packet and the very
  // command: a newer packet (the arm seen somewhere else, another CurrentCommandId) or a newer
  // command (a cancel, a new goal) and it is not sent, and the servo loop judges it all again
  // at once (decide_servo included) from the newest. And the arm itself: not faulted, not being
  // ended, the packet not grown old, the controller manager still writing.
  // A fault, a command or a packet that comes after this hold is let go comes after the step
  // was sent, as it may after any send: the next tick sees it.
  if (before_last_check_for_test_) {before_last_check_for_test_();}
  std::lock_guard<InheritingMutex> lock(mutex_);
  if (faulted_ || !servo_running_ || drag_seen_) {return false;}
  const auto sample = feedback_.latest();
  if (!sample || sample->seq != packet_seq) {return false;}
  if (!judge_feedback(*sample, true).empty()) {return false;}
  if (command_seq_ != command_seq) {return false;}
  return std::chrono::duration<double, std::milli>(Clock::now() - latest_command_at_).count() <=
         config_.stale_after_ms;
}

void Nova2sSystem::done_servoing()
{
  if (!link_) {return;}
  std::lock_guard<InheritingMutex> lock(link_->mutex);
  if (link_->servo_owner == this) {
    link_->servoing = false;
    link_->servo_owner = nullptr;
  }
}

void Nova2sSystem::release_link(bool close)
{
  if (!link_) {return;}
  {
    std::lock_guard<InheritingMutex> lock(link_->mutex);
    const bool mine = link_->servo_owner == this;
    if (mine) {
      link_->servoing = false;
      link_->servo_owner = nullptr;
    }
    // Another arm still servoing on this connection keeps it as it is.
    if (!mine && link_->servoing) {
      link_.reset();
      return;
    }
    if (close || link_->link.poisoned()) {link_->link.close();}
  }
  link_.reset();
}

CallbackReturn Nova2sSystem::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("Nova2sSystem." + info.name);
  std::string why;
  auto parsed = parse_config(info, &why);
  if (!parsed) {
    RCLCPP_FATAL(logger_, "Refusing to load: %s", why.c_str());
    return CallbackReturn::ERROR;
  }
  config_ = *parsed;
  if (config_.old_velocity_setting) {
    RCLCPP_WARN(
      logger_, "max_joint_velocity_deg_s is no longer a setting and is ignored: the longest step "
      "follows the URDF's velocity limit (%.1f deg/s here). Remove it from the hardware file",
      config_.largest_step_deg_s);
  }
  arm_fault_ = arm_fault_for(config_.robot_ip, config_.dashboard_port);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  position_states_rad_.fill(nan);
  velocity_states_rad_s_.fill(nan);
  position_commands_rad_.fill(nan);
  RCLCPP_INFO(
    logger_, "Nova 2s at %s (%s)", config_.robot_ip.c_str(),
    config_.read_only ? "READ ONLY: 29999 is not opened and nothing can be commanded" :
    "commanding: ServoJ on 29999");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Nova2sSystem::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (std::size_t i = 0; i < 6; ++i) {
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_states_rad_[i]);
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &velocity_states_rad_s_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> Nova2sSystem::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  // Read only: nothing to claim, so no controller can believe it is moving this arm.
  if (config_.read_only) {return out;}
  for (std::size_t i = 0; i < 6; ++i) {
    out.emplace_back(
      info_.joints[i].name, hardware_interface::HW_IF_POSITION, &position_commands_rad_[i]);
  }
  return out;
}

CallbackReturn Nova2sSystem::on_configure(const rclcpp_lifecycle::State &)
{
  {
    std::lock_guard<InheritingMutex> lock(mutex_);
    fault_.clear();
  }
  if (stop_unconfirmed_.exchange(false)) {
    // Also by the supervisor's automatic reconnect, with nobody at the arm: what this says is
    // only that the latch is gone (Codex, on #13).
    RCLCPP_WARN(
      logger_, "Configuring again after a stop that was not confirmed: whether the arm has "
      "stopped is not known. The latch is cleared; activating it again needs the arm checked "
      "at rest from new readings first (the supervisor's connection_lost check, or a person)");
  }
  faulted_ = false;
  std::string why;
  if (!feedback_.start(
      config_.robot_ip, config_.feedback_port, config_.connect_timeout_ms, &why,
      config_.stale_after_ms,
      GapReporter::to_stderr(logger_.get_name()), kFeedbackThreadPriority))
  {
    RCLCPP_ERROR(logger_, "Feedback port %u: %s", config_.feedback_port, why.c_str());
    return CallbackReturn::FAILURE;
  }
  warn_unless_realtime("the thread reading 30004", feedback_.realtime_error());
  auto sample = feedback_.wait_newer(Clock::time_point{}, config_.connect_timeout_ms);
  if (!sample) {
    RCLCPP_ERROR(
      logger_, "No whole feedback packet on %u within %d ms. %s", config_.feedback_port,
      config_.connect_timeout_ms, feedback_.last_problem().c_str());
    feedback_.stop();
    return CallbackReturn::FAILURE;
  }
  // The only thing this controller says about what it is.
  if (sample->feedback.robot_type != kNova2sRobotType) {
    RCLCPP_ERROR(
      logger_, "The controller says RobotType %u; a Nova 2s says %u. Not driving it.",
      sample->feedback.robot_type, kNova2sRobotType);
    feedback_.stop();
    return CallbackReturn::FAILURE;
  }

  if (!config_.read_only) {
    // The connection the dashboard may already hold, or a new one (shared_link.hpp).
    link_ = shared_link_for(config_.robot_ip, config_.dashboard_port);
    bool opened;
    bool not_tcp = false;
    {
      std::lock_guard<InheritingMutex> lock(link_->mutex);
      opened = open_shared_link(
        *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why,
        &not_tcp);
    }
    // Out of TCP/IP mode, configured all the same (Codex on #11): the dashboard's
    // ~/request_control is how it is left. Activation opens the link again and refuses to
    // servo a controller still out of TCP/IP mode.
    if (!opened && not_tcp) {
      RCLCPP_WARN(
        logger_, "Command port %u: not in TCP/IP control mode; the arm activates once it is",
        config_.dashboard_port);
    } else if (!opened) {
      RCLCPP_ERROR(logger_, "Command port %u: %s", config_.dashboard_port, why.c_str());
      release_link(false);
      feedback_.stop();
      return CallbackReturn::FAILURE;
    }
  }
  // Connected again: what it last faulted for is over (arm_fault.hpp).
  arm_fault_->clear();
  RCLCPP_INFO(
    logger_, "Connected: RobotType %u (Nova 2s), %s", sample->feedback.robot_type,
    robot_mode_name(sample->feedback.robot_mode).c_str());
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_servo_thread();
  release_link(false);
  feedback_.stop();
  forget_the_state();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sSystem::on_activate(const rclcpp_lifecycle::State &)
{
  auto sample = feedback_.latest();
  if (!sample) {
    RCLCPP_ERROR(logger_, "No feedback: not activating");
    return CallbackReturn::FAILURE;
  }
  std::string reason = judge_feedback(*sample, false);
  if (!reason.empty()) {
    RCLCPP_ERROR(logger_, "Not activating: %s", reason.c_str());
    return CallbackReturn::FAILURE;
  }
  position_states_rad_ = to_urdf_rad(sample->feedback.q_actual_deg);
  velocity_states_rad_s_ = to_urdf_rad(sample->feedback.qd_actual_deg_s);
  // Believed (idle_stale_after_ms) but older than stale_after_ms: not shown as the present
  // position, as read() does (Codex, on #13, round 2).
  if (Clock::now() - sample->received_at > std::chrono::milliseconds(config_.stale_after_ms)) {
    forget_the_state();
  }

  if (config_.read_only) {
    active_ = true;
    RCLCPP_INFO(logger_, "Active, READ ONLY");
    return CallbackReturn::SUCCESS;
  }
  if (stop_unconfirmed_) {
    RCLCPP_ERROR(
      logger_, "Not activating: the last Stop() was not confirmed. Look at the arm, then clean "
      "up and configure the hardware again.");
    return CallbackReturn::FAILURE;
  }

  // From here to the servo thread's start the dashboard cannot send anything (it holds this
  // mutex for a whole request), so what is judged below is what the arm is when ServoJ starts.
  if (!link_) {
    RCLCPP_ERROR(logger_, "Not activating: the command port is not open; configure again");
    return CallbackReturn::FAILURE;
  }
  std::unique_lock<InheritingMutex> link_lock(link_->mutex);
  if (link_->servoing) {
    RCLCPP_ERROR(logger_, "Not activating: another arm component servos on this controller");
    return CallbackReturn::FAILURE;
  }
  {
    // Closed or poisoned (a lost reply, the dashboard's or ours): opened anew, as any request.
    std::string why;
    if (!open_shared_link(
        *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why))
    {
      RCLCPP_ERROR(logger_, "Not activating: command port %u: %s", config_.dashboard_port, why.c_str());
      return CallbackReturn::FAILURE;
    }
  }
  // Judged from a packet that arrives after the port is open, so a reconnection's time (an
  // alarm or a pendant change during it) is not left out of what is judged.
  sample = feedback_.wait_newer(Clock::now(), config_.stale_after_ms);
  if (!sample) {
    RCLCPP_ERROR(logger_, "Not activating: no feedback packet after taking the command port");
    return CallbackReturn::FAILURE;
  }
  // About to command: judged by the commanding bound.
  reason = judge_feedback(*sample, false, true);
  if (!reason.empty()) {
    RCLCPP_ERROR(logger_, "Not activating: %s", reason.c_str());
    return CallbackReturn::FAILURE;
  }
  const Feedback & f = sample->feedback;
  position_states_rad_ = to_urdf_rad(f.q_actual_deg);
  velocity_states_rad_s_ = to_urdf_rad(f.qd_actual_deg_s);

  // Power, alarms and control mode are changed by a person, at the pendant or through the
  // dashboard's services. This component only refuses.
  if (f.error_status != 0 || f.collision_state != 0 ||
    f.robot_mode != static_cast<std::uint64_t>(RobotMode::kEnable) || f.running_status != 0)
  {
    RCLCPP_ERROR(
      logger_,
      "Not activating: the arm must be enabled, idle and without alarm, and it is %s "
      "(ErrorStatus %u, CollisionState %u, RunningStatus %u). Enable it, clear the alarm or "
      "stop what runs at the pendant (or use the dashboard's services); the arm component "
      "sends none of those.",
      robot_mode_name(f.robot_mode).c_str(), f.error_status, f.collision_state,
      f.running_status);
    return CallbackReturn::FAILURE;
  }
  for (std::size_t i = 0; i < 6; ++i) {
    const double at_deg = position_states_rad_[i] * 180.0 / kPi;
    const auto & m = config_.joints[i];
    if (at_deg < m.min_deg || at_deg > m.max_deg) {
      RCLCPP_ERROR(
        logger_, "Not activating: %s is at %.3f deg, outside its travel [%.3f, %.3f]",
        info_.joints[i].name.c_str(), at_deg, m.min_deg, m.max_deg);
      return CallbackReturn::FAILURE;
    }
  }
  link_->servoing = true;
  link_->servo_owner = this;
  link_->servo = SharedLink::Servo{};
  link_->servo.period_ms = config_.servo_period_ms;
  link_->servo.reply_timeout_ms = config_.reply_timeout_ms;
  link_->servo_faulted = false;
  link_->servo_stopping = false;
  link_lock.unlock();

  limits_ = ServoLimits{};
  limits_.period_s = config_.servo_period_ms / 1000.0;
  limits_.largest_step_deg_s = config_.largest_step_deg_s;
  limits_.max_queued = config_.max_queued_servo;
  for (const auto & m : config_.joints) {
    limits_.min_deg[m.controller_axis] = m.min_deg;
    limits_.max_deg[m.controller_axis] = m.max_deg;
  }
  // The first command is where the arm IS, so nothing jumps when a controller starts.
  position_commands_rad_ = position_states_rad_;
  reading_matcher_.reset();
  {
    std::lock_guard<InheritingMutex> lock(mutex_);
    latest_command_deg_ = f.q_actual_deg;
    path_.forget();
    bad_command_deg_.reset();
    latest_command_reading_ = ReadingMatch::kNo;
    hold_seen_ = false;
    latest_command_at_ = Clock::now();
    fault_.clear();
  }
  history_ = ServoHistory{};
  history_.last_sent_deg = f.q_actual_deg;
  faulted_ = false;
  fault_handled_ = false;
  stop_wanted_ = false;
  sent_since_activation_ = false;
  yielded_ = false;
  drag_seen_ = false;
  quiet_ = true;  // seen idle above, and nothing was sent
  servo_running_ = true;
  active_ = true;
  // Its priority first, and said from here: the servo thread writes no log before its first ServoJ.
  std::promise<int> realtime;
  auto realtime_error = realtime.get_future();
  servo_thread_ = std::thread([this, realtime = std::move(realtime)]() mutable {
        realtime.set_value(make_this_thread_realtime(kServoThreadPriority));
        servo_loop();
      });
  warn_unless_realtime("the thread sending ServoJ", realtime_error.get());
  RCLCPP_INFO(
    logger_, "Active: ServoJ every %d ms, at most %llu queued, steps up to %.3f deg/s",
    config_.servo_period_ms, static_cast<unsigned long long>(config_.max_queued_servo),
    config_.largest_step_deg_s);
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  end_servo_thread();
  stop_if_commanded("the hardware is being deactivated");
  active_ = false;
  done_servoing();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  end_servo_thread();
  stop_if_commanded("the hardware is shutting down");
  active_ = false;
  release_link(false);
  feedback_.stop();
  forget_the_state();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sSystem::on_error(const rclcpp_lifecycle::State &)
{
  end_servo_thread();
  stop_if_commanded("the hardware reported an error");
  active_ = false;
  forget_the_state();
  // After an error the connection may be out of step: closed, for the dashboard too.
  release_link(true);
  feedback_.stop();
  RCLCPP_ERROR(logger_, "Hardware in error: %s. Configure it again to use it.", fault().c_str());
  return CallbackReturn::SUCCESS;
}

void Nova2sSystem::forget_the_state()
{
  // After an error the controller manager (Humble 2.54, seen against the fake) leaves the
  // controllers ACTIVE on a hardware it has taken to unconfigured: joint_state_broadcaster
  // keeps publishing whatever these hold, with fresh stamps, and the trajectory controller
  // keeps reading them. A frozen position would read as a real one. NaN reads as none.
  const double nan = std::numeric_limits<double>::quiet_NaN();
  position_states_rad_.fill(nan);
  velocity_states_rad_s_.fill(nan);
}

return_type Nova2sSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  auto sample = feedback_.latest();
  if (!sample) {
    raise_fault("no feedback packet has arrived", true, ArmFaultKind::kCommunication);
    forget_the_state();
    return return_type::ERROR;
  }
  position_states_rad_ = to_urdf_rad(sample->feedback.q_actual_deg);
  velocity_states_rad_s_ = to_urdf_rad(sample->feedback.qd_actual_deg_s);
  reading_matcher_.saw(position_states_rad_);
  const bool commanding = active_ && !config_.read_only;
  ArmFaultKind kind = ArmFaultKind::kNone;
  std::string reason = judge_feedback(*sample, commanding, false, &kind);
  if (!reason.empty()) {
    // An alarm or a collision has already stopped the arm, and the controller refuses
    // commands in it: nothing is sent. Anything else is stopped.
    const bool alarm = kind == ArmFaultKind::kAlarm || kind == ArmFaultKind::kCollision;
    // A drag begun at the arm: the servo thread, which knows what is queued, yields to it or
    // faults, within one servo period. Nothing is sent meanwhile (still_as_judged()).
    if (in_drag(*sample, kind)) {
      {
        std::lock_guard<InheritingMutex> lock(mutex_);
        drag_seen_ = true;
      }
      wake_.notify_all();  // looked at now, not at the next period: what moves is stopped sooner
    } else {
      raise_fault(reason, !alarm, kind);
    }
  }
  if (faulted_) {
    forget_the_state();
    return return_type::ERROR;
  }
  // Not commanding, the packet older than stale_after_ms and not yet idle_stale_after_ms: no
  // error, but not shown as the arm's present position either (it may be moving at the pendant;
  // Codex, on #13). NaN reads as not known downstream.
  if (!commanding &&
    Clock::now() - sample->received_at > std::chrono::milliseconds(config_.stale_after_ms))
  {
    forget_the_state();
  }
  return return_type::OK;
}

return_type Nova2sSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (faulted_) {return return_type::ERROR;}
  if (!active_ || config_.read_only) {return return_type::OK;}
  auto command = to_controller_deg(position_commands_rad_);
  const ReadingMatch reading = reading_matcher_.classify(position_commands_rad_);
  std::unique_lock<InheritingMutex> lock(mutex_);  // the yield is made in it too
  if (yielded_) {
    // Yielded to a drag: nothing is sent until the hardware is activated again. What the
    // controller held then, and a reading (what it writes as it is deactivated), ask for
    // nothing. Anything else is a motion that would silently not happen: an error.
    if (reading != ReadingMatch::kNo) {yielded_command_deg_ = command;}
    if (command != yielded_command_deg_) {
      lock.unlock();
      raise_fault(
        "a motion was commanded after the arm was put into drag by hand; it is not sent",
        false, ArmFaultKind::kMode);
      return return_type::ERROR;
    }
  }
  // Counted when what the servo thread would judge changes: a step judged on an older count is
  // not sent (call_servoj; Codex, on #8, round 2).
  if (command != latest_command_deg_ || reading != latest_command_reading_ ||
    reading == ReadingMatch::kHeld)
  {
    ++command_seq_;
  }
  latest_command_deg_ = command;
  latest_command_reading_ = reading;
  // A hold seen here is kept for the servo thread even if the next goal moves the command on
  // before it looks (it looks every servo period, this runs every controller cycle; Codex, on #6).
  // With its position: a stop for it parks at the hold, not at where the next goal has gone.
  if (reading == ReadingMatch::kHeld) {
    hold_seen_ = true;
    hold_command_deg_ = command;
  }
  latest_command_at_ = Clock::now();
  if (!can_be_followed(command, limits_)) {bad_command_deg_ = command;}
  if (reading == ReadingMatch::kNo) {
    path_.add(latest_command_at_, command);
  } else {
    path_.clear();
  }
  return return_type::OK;
}

std::string Nova2sSystem::fault() const
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  return fault_;
}

std::array<double, 6> Nova2sSystem::to_urdf_rad(const std::array<double, 6> & controller) const
{
  std::array<double, 6> out{};
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & m = config_.joints[i];
    out[i] = deg_to_rad(controller[m.controller_axis]);
  }
  return out;
}

std::array<double, 6> Nova2sSystem::to_controller_deg(const std::array<double, 6> & urdf) const
{
  std::array<double, 6> out{};
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & m = config_.joints[i];
    out[m.controller_axis] = rad_to_deg(urdf[i]);
  }
  return out;
}

bool Nova2sSystem::in_drag(const FeedbackSample & sample, ArmFaultKind kind)
{
  return kind == ArmFaultKind::kMode &&
         sample.feedback.robot_mode == static_cast<std::uint64_t>(RobotMode::kBackdrive);
}

bool Nova2sSystem::yield_to_drag(const FeedbackSample & sample)
{
  std::string why;
  {
    std::lock_guard<InheritingMutex> lock(link_->mutex);
    why = why_still_queued(link_->servo, sample);
  }
  // CurrentCommandId says a ServoJ was begun, not that it has ended (Codex, 2026-12-31): the arm
  // must have been seen at rest before the drag. In the drag a hand moves it.
  if (why.empty() && !quiet_) {why = "the arm was not seen at rest before it";}
  if (why.empty()) {
    std::lock_guard<InheritingMutex> lock(mutex_);
    const auto & held = history_.parked ? history_.parked_command_deg : history_.last_sent_deg;
    for (std::size_t i = 0; i < 6 && latest_command_reading_ == ReadingMatch::kNo; ++i) {
      // As decide_servo() judges a command unchanged: on the angles as they are written.
      if (std::fabs(as_sent_deg(latest_command_deg_[i]) - as_sent_deg(held[i])) >=
        limits_.hold_epsilon_deg)
      {
        why = "a motion was being commanded";
      }
    }
    if (bad_command_deg_) {why = "a command that cannot be followed was written";}
    if (why.empty()) {
      // What write() compares with, from its very next call.
      yielded_command_deg_ = latest_command_deg_;
      // Nothing of ours is queued or running, so nothing is owed a Stop() — which would end the
      // drag under the person's hand (seen on the real arm, 2026-12-29).
      sent_since_activation_ = false;
      yielded_ = true;
    }
  }
  if (!why.empty()) {
    RCLCPP_ERROR(logger_, "Not yielding to the drag begun at the arm: %s", why.c_str());
    return false;
  }
  RCLCPP_WARN(
    logger_, "The arm was put into drag (BACKDRIVE) at the arm while it was held still: yielding. "
    "No ServoJ and no Stop() is sent until this hardware is activated again");
  return true;
}

std::string Nova2sSystem::judge_feedback(
  const FeedbackSample & sample, bool commanding, bool strict_age, ArmFaultKind * kind) const
{
  auto said = [kind](ArmFaultKind k, std::string why) {
      if (kind) {*kind = k;}
      return why;
    };
  if (kind) {*kind = ArmFaultKind::kNone;}
  const double age_ms =
    std::chrono::duration<double, std::milli>(Clock::now() - sample.received_at).count();
  // While commanding, as before: stale_after_ms. While not (inactive, read_only), the arm moves
  // only at the pendant and an ordinary gap in the stream is not a fault: idle_stale_after_ms
  // (2026-12-24, the user's call (A) on the nova2s reconnect contract).
  const bool strict = commanding || strict_age;
  const int limit_ms = strict ? config_.stale_after_ms : config_.idle_stale_after_ms;
  if (age_ms > limit_ms) {
    return said(ArmFaultKind::kCommunication, "the newest feedback packet is " + std::to_string(static_cast<int>(age_ms)) +
           " ms old (" + (strict ? "stale_after_ms " : "idle_stale_after_ms ") +
           std::to_string(limit_ms) + ")" +
           (feedback_.connected() ? "" : ": " + feedback_.last_problem()));
  }
  if (!commanding) {return "";}
  const Feedback & f = sample.feedback;
  if (f.error_status != 0) {
    return said(ArmFaultKind::kAlarm, "the controller reports an alarm (ErrorStatus 1)");
  }
  if (f.collision_state != 0) {
    return said(ArmFaultKind::kCollision, "the controller reports a collision");
  }
  if (f.robot_mode != static_cast<std::uint64_t>(RobotMode::kEnable) &&
    f.robot_mode != static_cast<std::uint64_t>(RobotMode::kRunning))
  {
    return said(
      ArmFaultKind::kMode, "the controller went to " + robot_mode_name(f.robot_mode) +
      " while this driver was commanding it");
  }
  return "";
}

void Nova2sSystem::note_stop_unconfirmed(bool link_up)
{
  stop_unconfirmed_ = true;
  if (link_up) {
    arm_fault_->stop_unconfirmed_with_the_link_up();
  } else {
    arm_fault_->stop_unconfirmed = true;
  }
}

void Nova2sSystem::raise_fault(const std::string & why, bool send_stop, ArmFaultKind kind)
{
  {
    std::lock_guard<InheritingMutex> lock(mutex_);
    // Before faulted_ can be seen: the dashboard never shows this fault without its kind.
    if (!faulted_) {arm_fault_->note(kind);}
    // Nothing more is lent to the dashboard's reads, from the same moment faulted_ is set, before
    // the log (without the port's mutex; Codex, on #8, rounds 2 and 6). Only by the arm that
    // servos: another component's fault says nothing of it.
    if (link_ && link_->servo_owner.load() == this) {link_->servo_faulted = true;}
    if (!faulted_) {
      fault_ = why;
      stop_wanted_ = send_stop;
      faulted_ = true;
      RCLCPP_ERROR(logger_, "%s%s", why.c_str(), send_stop ? "; stopping the arm" : "");
    }
  }
  wake_.notify_all();
}

void Nova2sSystem::end_servo_thread()
{
  {
    // In the hold still_as_judged() looks in: once this is let go, no step goes out.
    std::lock_guard<InheritingMutex> lock(mutex_);
    servo_running_ = false;
  }
  wake_.notify_all();
  if (servo_thread_.joinable()) {servo_thread_.join();}
}

void Nova2sSystem::stop_if_commanded(const std::string & because)
{
  if (!sent_since_activation_ || fault_handled_) {return;}
  // A drag read() saw and the servo thread, ended before its next look, did not judge.
  if (!faulted_) {
    auto sample = feedback_.latest();
    ArmFaultKind kind = ArmFaultKind::kNone;
    // An alarm, a collision or a lost feedback since then comes first (Codex, 2026-12-31).
    const bool well = sample && judge_feedback(*sample, true, false, &kind).empty();
    if (sample && ((well && drag_seen_) || in_drag(*sample, kind)) && yield_to_drag(*sample)) {
      return;
    }
  }
  fault_handled_ = true;
  stop_and_watch(because);
}

bool Nova2sSystem::stop_and_watch(const std::string & because)
{
  // Nothing is lent to the dashboard's reads while stopping, nor after a stop not confirmed.
  // Said only by the arm that servos.
  const bool mine = link_ && link_->servo_owner.load() == this;
  if (mine) {link_->servo_stopping = true;}
  const bool stopped = stop_and_watch_once(because);
  if (stopped && mine) {
    // Stop() took the queue away and the arm was seen at rest: nothing of ours is queued (as
    // the servo loop's resume assumes).
    std::lock_guard<InheritingMutex> lock(link_->mutex);
    link_->servo.any_sent = false;
    link_->servo_stopping = false;
    quiet_ = true;
  }
  return stopped;
}

bool Nova2sSystem::stop_and_watch_once(const std::string & because)
{
  const auto began = Clock::now();
  auto r = call("Stop()", config_.stop_timeout_ms);
  const bool accepted =
    r.outcome == DashboardLink::Outcome::kAnswered && r.reply.error_id == 0;
  // Only packets that arrived AFTER the reply count: one from before says nothing about
  // whether Stop() took the queue away (Codex, on #3).
  const auto answered_at = Clock::now();
  if (accepted) {
    RCLCPP_WARN(
      logger_, "Stop() accepted after %.0f ms (%s)", r.took_ms, because.c_str());
  } else {
    RCLCPP_ERROR(
      logger_, "Stop() was not accepted (%s): %s%s%s. Only the emergency stop and what is "
      "already queued (at most %llu ServoJ of up to %d ms each, if the controller's queue "
      "works as assumed) bound the arm now.",
      because.c_str(), outcome_name(r.outcome).c_str(),
      r.outcome == DashboardLink::Outcome::kAnswered ? ", " : "",
      r.outcome == DashboardLink::Outcome::kAnswered ?
      explain_error_id(r.reply.error_id).c_str() : "",
      static_cast<unsigned long long>(config_.max_queued_servo + 1),
      2 * config_.servo_period_ms);
  }
  // SEEN at rest, twice in a row, or it is not said to have stopped.
  const auto deadline = began + std::chrono::milliseconds(config_.stop_timeout_ms);
  auto last = answered_at;
  int at_rest_in_a_row = 0;
  // The controller was heard after the stop: any reply to Stop(), or a packet after it.
  bool heard = r.outcome == DashboardLink::Outcome::kAnswered;
  while (Clock::now() < deadline && feedback_.connected()) {
    const int left = static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count());
    auto s = feedback_.wait_newer(last, std::max(left, 1));
    if (!s) {break;}
    heard = true;
    last = s->received_at;
    at_rest_in_a_row = at_rest(s->feedback, config_.at_rest_below_deg_s) ? at_rest_in_a_row + 1 : 0;
    if (at_rest_in_a_row >= 2) {
      RCLCPP_WARN(
        logger_, "The arm is at rest, seen on 30004 %.0f ms after Stop()%s",
        std::chrono::duration<double, std::milli>(Clock::now() - began).count(),
        accepted ? "" : ", but Stop() was not accepted: what was queued may still run");
      // At rest without an accepted Stop() is not a stop: the queue may still hold motion.
      if (!accepted) {note_stop_unconfirmed(true);}
      return accepted;
    }
  }
  note_stop_unconfirmed(heard);
  RCLCPP_ERROR(
    logger_, "NOT SEEN AT REST within %d ms of Stop()%s. Whether the arm has stopped is unknown.",
    config_.stop_timeout_ms,
    feedback_.connected() ? "" : " (the feedback connection is gone, so it cannot be seen)");
  return false;
}

void Nova2sSystem::warn_unless_realtime(const char * what, int error) const
{
  if (error == 0) {return;}
  RCLCPP_WARN(
    logger_, "%s runs at ordinary priority, and may wait for a CPU when this machine is busy: "
    "real-time priority was refused (%s; needs an rtprio limit of %d or more)",
    what, std::strerror(error), kServoThreadPriority);
}

void Nova2sSystem::servo_loop()
{
  const auto period = std::chrono::milliseconds(config_.servo_period_ms);
  const ServoLimits limits = limits_;
  auto next = Clock::now();
  auto previous_send = Clock::now();  // or the activation, or the resume
  auto since_previous_s = [&] {
      return std::chrono::duration<double>(Clock::now() - previous_send).count();
    };
  while (true) {
    if (before_look_for_test_) {before_look_for_test_();}
    {
      std::unique_lock<InheritingMutex> lock(mutex_);
      wake_.wait_until(lock, next, [this] {
          return faulted_.load() || !servo_running_.load() || (drag_seen_ && !yielded_);
        });
    }
    // A fault first: a stop that is owed is sent even when the thread is being ended.
    if (faulted_) {
      if (!fault_handled_) {
        fault_handled_ = true;
        if (stop_wanted_ && sent_since_activation_) {stop_and_watch(fault());}
      }
      return;
    }
    if (!servo_running_) {return;}
    next += period;
    if (next < Clock::now()) {next = Clock::now() + period;}

    if (yielded_) {
      // Only watched: an alarm, a collision, a lost feedback, another mode or a controller
      // manager that stopped writing is still an error. The drag itself is not, nor the arm back
      // in ENABLE after it. RUNNING is: nothing of ours runs, so something else does.
      auto seen = feedback_.latest();
      ArmFaultKind kind = ArmFaultKind::kNone;
      std::string reason = seen ? judge_feedback(*seen, true, false, &kind) : "";
      if (!reason.empty() && in_drag(*seen, kind)) {reason.clear();}
      if (reason.empty() && seen &&
        seen->feedback.robot_mode == static_cast<std::uint64_t>(RobotMode::kRunning))
      {
        reason = "the controller runs something else after the drag begun at the arm";
        kind = ArmFaultKind::kMode;
      }
      Clock::time_point written_at;
      {
        std::lock_guard<InheritingMutex> lock(mutex_);
        written_at = latest_command_at_;
      }
      if (reason.empty() &&
        Clock::now() - written_at > std::chrono::milliseconds(config_.stale_after_ms))
      {
        reason = "the controller manager has not written a command for more than " +
          std::to_string(config_.stale_after_ms) + " ms (stale_after_ms)";
        kind = ArmFaultKind::kOther;
      }
      if (!reason.empty()) {raise_fault(reason, false, kind);}
      continue;
    }

    std::array<double, 6> command;
    Clock::time_point command_at;
    ReadingMatch reading = ReadingMatch::kNo;
    std::uint64_t command_seq = 0;
    std::optional<CommandPath::Step> step;  // the next point of the path, when following one
    std::array<double, 6> newest;  // what write() handed over last
    double since_s = since_previous_s();
    {
      std::lock_guard<InheritingMutex> lock(mutex_);
      command_seq = command_seq_;
      command = newest = latest_command_deg_;
      reading = latest_command_reading_;
      // The latched hold is only for stopping what was sent. With nothing sent there is
      // nothing to stop, and sending a hold the controller has since moved on from would
      // drive the arm to a superseded point (Codex, on #6): the newest command is judged.
      if (hold_seen_ && history_.any_sent) {
        command = newest = hold_command_deg_;
        reading = ReadingMatch::kHeld;
      }
      hold_seen_ = false;
      command_at = latest_command_at_;
      // Parked, the newest command says whether to resume.
      if (bad_command_deg_) {
        command = newest = *bad_command_deg_;
        reading = ReadingMatch::kNo;
        bad_command_deg_.reset();
        quiet_ = false;  // asked for: a fault, not something to yield over
      } else if (reading == ReadingMatch::kNo && !history_.parked) {
        step = path_.next(since_s, limits);
      }
      if (step) {
        command = step->command_deg;
        since_s = step->t_s;
      }
    }
    // The controller manager calls write() every cycle. A command older than stale_after_ms
    // means its loop has stopped while these threads have not: nothing it asked for then is
    // sent now, and what was sent is stopped (Codex, on #3).
    const double command_age_ms =
      std::chrono::duration<double, std::milli>(Clock::now() - command_at).count();
    if (command_age_ms > config_.stale_after_ms) {
      raise_fault(
        "the controller manager has not written a command for " +
        std::to_string(static_cast<int>(command_age_ms)) + " ms (stale_after_ms " +
        std::to_string(config_.stale_after_ms) + ")", true, ArmFaultKind::kOther);
      continue;
    }
    auto sample = feedback_.latest();
    if (!sample) {
      raise_fault("no feedback", true, ArmFaultKind::kCommunication);
      continue;
    }
    ArmFaultKind kind = ArmFaultKind::kNone;
    std::string reason = judge_feedback(*sample, true, false, &kind);
    const bool dragged = (reason.empty() && drag_seen_) || in_drag(*sample, kind);
    if (reason.empty() && drag_seen_) {
      reason = "the arm was put into drag at the arm while this driver was commanding it";
      kind = ArmFaultKind::kMode;
    }
    if (!reason.empty()) {
      if (dragged && yield_to_drag(*sample)) {continue;}
      const bool alarm = kind == ArmFaultKind::kAlarm || kind == ArmFaultKind::kCollision;
      raise_fault(reason, !alarm, kind);
      continue;
    }
    {
      std::lock_guard<InheritingMutex> lock(link_->mutex);
      quiet_ = at_rest(sample->feedback, config_.at_rest_below_deg_s) &&
        why_still_queued(link_->servo, *sample).empty();
    }
    if (step && step->behind_s > CommandPath::kMostBehindPeriods * limits.period_s) {
      raise_fault(
        "the ServoJ sent are " + std::to_string(static_cast<int>(step->behind_s * 1000.0)) +
        " ms behind the commands: the replies, this thread or the controller's queue are too slow",
        true, ArmFaultKind::kOther);
      continue;
    }
    const auto & measured = sample->feedback.q_actual_deg;
    auto decision = decide_servo(
      command, measured, history_, sample->feedback.current_command_id, since_s,
      limits, reading, at_rest(sample->feedback, config_.at_rest_below_deg_s),
      step ? step->spans_s : 0.0);
    // Resumed only once its first ServoJ is sent. Until then the arm stays parked and the newest
    // command is judged afresh: a write() may land before the sending, and judged as no longer
    // parked, the next step would be taken along the path, which still holds the points written
    // while parked: between the old place and this command (2027-01-02).
    std::optional<ServoHistory> parked;
    if (decision.action == ServoAction::kResume) {
      parked = history_;
      // Stop() emptied the queue and the arm is at rest where it was seen: start from there.
      history_ = ServoHistory{};
      history_.last_sent_deg = measured;
      previous_send = Clock::now() - period;
      decision = decide_servo(
        command, measured, history_, sample->feedback.current_command_id, since_previous_s(),
        limits, reading, at_rest(sample->feedback, config_.at_rest_below_deg_s));
      if (decision.action == ServoAction::kHold) {history_ = *parked;}
    }
    // A command that stood still, or the controller holding where the arm was read. Not a command
    // that is a reading for its first cycle: a goal may be starting there.
    if (decision.action == ServoAction::kHold && (step || reading == ReadingMatch::kHeld)) {
      std::lock_guard<InheritingMutex> lock(mutex_);
      path_.held();
    }
    if (decision.action == ServoAction::kWaitForQueue) {
      // Looked at again within the period, so the next one goes as soon as there is room: a
      // whole period later the queue could have run dry, or the path have got far ahead.
      next = Clock::now() + period / 5;
      continue;
    }
    if (decision.action == ServoAction::kHold) {
      continue;
    }
    if (decision.action == ServoAction::kStopHere) {
      // A cancelled (or preempted) goal: what was meant is a stop, not an error.
      if (!stop_and_watch(decision.why)) {
        raise_fault(
          "the arm was not seen at rest after Stop()", false, ArmFaultKind::kStopUnconfirmed);
        continue;
      }
      {
        // What led to the stop is not taken up again after it (Codex, 2026-12-27).
        std::lock_guard<InheritingMutex> lock(mutex_);
        path_.forget();
      }
      history_.parked = true;
      // The newest, not the point of the path judged: only another command resumes.
      history_.parked_command_deg = newest;
      RCLCPP_WARN(
        logger_, "Stopped where the arm was; sending nothing until the controller asks for "
        "something else");
      continue;
    }
    if (decision.action == ServoAction::kFault) {
      raise_fault(decision.why, true, ArmFaultKind::kOther);
      continue;
    }

    command = decision.command_deg;  // as written, so the next step is judged from it
    const std::string sentence = servoj_command(
      command, decision.t_s, config_.servo_aheadtime, config_.servo_gain);
    const auto previous = previous_send;
    previous_send = Clock::now();
    const bool was_quiet = quiet_;
    quiet_ = false;
    auto sent = call_servoj(sentence, command_seq, sample->seq);
    if (!sent) {
      // Not sent: judged again at once, from the newest command and packet (a fault or a stop
      // asked for meanwhile is handled at the top of the loop).
      previous_send = previous;
      quiet_ = was_quiet;
      if (parked) {history_ = *parked;}
      next = Clock::now();
      continue;
    }
    if (parked) {RCLCPP_INFO(logger_, "Resuming from the measured position");}
    {
      // After a resume the newest command was sent: the path goes on from it.
      std::lock_guard<InheritingMutex> lock(mutex_);
      path_.sent(step ? step->at : command_at);
    }
    const DashboardLink::Result & r = *sent;
    switch (r.outcome) {
      case DashboardLink::Outcome::kAnswered: {
          if (r.reply.error_id != 0) {
            raise_fault(
              "ServoJ was refused: " + explain_error_id(r.reply.error_id), true,
              ArmFaultKind::kOther);
            break;
          }
          auto id = queue_id_of(r.reply);
          sent_since_activation_ = true;
          if (!id) {
            raise_fault(
              "ServoJ's reply carries no queue id: \"" + r.said + "\"", true,
              ArmFaultKind::kOther);
            break;
          }
          // Consecutive, or something else was queued between two of ours: its motion moved
          // the place this step was judged from (Codex, on #3). ASSUMED: the controller
          // numbers every queued command by one; the bench checks it (design §7).
          if (history_.any_sent && *id != history_.last_sent_id + 1) {
            raise_fault(
              "the controller numbered this ServoJ " + std::to_string(*id) + " after " +
              std::to_string(history_.last_sent_id) +
              ": something else was queued between them", true, ArmFaultKind::kOther);
            break;
          }
          if (!history_.any_sent) {history_.first_sent_id = *id;}
          history_.last_sent_deg = command;
          history_.last_sent_id = *id;
          history_.any_sent = true;
          break;
        }
      case DashboardLink::Outcome::kTimedOut:
        // It may or may not run. Never re-sent.
        sent_since_activation_ = true;
        raise_fault(
          "no reply to ServoJ within " + std::to_string(config_.reply_timeout_ms) +
          " ms; it may or may not run", true, ArmFaultKind::kCommunication);
        break;
      case DashboardLink::Outcome::kClosed:
        sent_since_activation_ = true;
        // Closed with nothing said is a lost connection; closed after saying why (out of TCP/IP
        // mode at the pendant, ...) is the controller's choice, left to a person (Claude
        // stand-in, on the fault-kind change).
        raise_fault(
          "the controller closed the command port (said \"" + r.said + "\": " +
          explain_refusal(r.said) + ")", true,
          r.said.empty() ? ArmFaultKind::kCommunication :
          says_not_tcp(r.said) ? ArmFaultKind::kMode : ArmFaultKind::kOther);
        break;
      case DashboardLink::Outcome::kNotConnected:
        sent_since_activation_ = true;
        raise_fault("the command port is not connected", true, ArmFaultKind::kCommunication);
        break;
      default:
        sent_since_activation_ = true;
        raise_fault(
          "an unreadable reply to ServoJ: \"" + r.said + "\"", true, ArmFaultKind::kOther);
        break;
    }
  }
}

}  // namespace nova2s_driver

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nova2s_driver::Nova2sSystem, hardware_interface::SystemInterface)
