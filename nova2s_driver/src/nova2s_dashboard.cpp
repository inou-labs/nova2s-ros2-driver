#include "nova2s_driver/nova2s_dashboard.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <utility>

#include "nova2s_driver/dashboard.hpp"

namespace nova2s_driver
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using Clock = std::chrono::steady_clock;

namespace
{
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr std::uint64_t kDisabled = static_cast<std::uint64_t>(RobotMode::kDisabled);
constexpr std::uint64_t kEnabled = static_cast<std::uint64_t>(RobotMode::kEnable);
constexpr std::uint64_t kBackdrive = static_cast<std::uint64_t>(RobotMode::kBackdrive);
constexpr std::uint64_t kPoweredOff = static_cast<std::uint64_t>(RobotMode::kPowerOff);
constexpr std::uint64_t kInError = static_cast<std::uint64_t>(RobotMode::kError);

bool whole(double v) {return std::isfinite(v) && std::floor(v) == v;}
// GetErrorID() read by the worker on its own: at most this often while the numbers of an alarm
// are not known (a reply lost, unreadable, the port not lent), never in a tighter loop.
constexpr std::chrono::milliseconds kAlarmIdsRetry{1000};
// How often the worker looks for an alarm between requests.
constexpr std::chrono::milliseconds kWorkerLook{100};
constexpr double kLargestSeq = 9007199254740991.0;  // 2^53 - 1

// 0 unless `v` is exactly one of the request kinds; checked as a double, before any cast
// (a cast of 1e30 to int is undefined; Codex, on #2).
int kind_of(double v)
{
  if (!whole(v) || v < static_cast<double>(RequestKind::kEnable) ||
    v > static_cast<double>(RequestKind::kStopDrag))
  {
    return 0;
  }
  return static_cast<int>(v);
}

// RunningStatus 0 and every joint slower than `below_deg_s`.
bool still(const Feedback & f, double below_deg_s)
{
  if (f.running_status != 0) {return false;}
  for (double v : f.qd_actual_deg_s) {
    if (!(std::fabs(v) < below_deg_s)) {return false;}
  }
  return true;
}

bool in_alarm(const Feedback & f)
{
  return f.error_status != 0 || f.robot_mode == kInError;
}

std::string result_name(RequestResult r)
{
  switch (r) {
    case RequestResult::kNone: return "none";
    case RequestResult::kDone: return "done";
    case RequestResult::kBusy: return "busy";
    case RequestResult::kInvalid: return "invalid";
    case RequestResult::kArmServoing: return "the arm is servoing";
    case RequestResult::kPortUnusable: return "the command port is not usable";
    case RequestResult::kNoFeedback: return "no fresh feedback";
    case RequestResult::kWrongState: return "not from the state it changes";
    case RequestResult::kMoving: return "the arm is moving";
    case RequestResult::kAlarm: return "in an alarm";
    case RequestResult::kControllerRefused: return "refused by the controller";
    case RequestResult::kNoAnswer: return "no answer: it may or may not have run";
    case RequestResult::kNotReached: return "taken, but the mode was not seen";
    case RequestResult::kStillInAlarm: return "still in an alarm";
    case RequestResult::kMovedAfterClear: return "the arm moved after ClearError(); Stop() was tried, whether it was sent and the arm stopped is unknown";
    case RequestResult::kReadbackDiffers: return "the output read back differs";
    case RequestResult::kCancelled: return "cancelled by a deactivation before it started";
  }
  return "?";
}
}  // namespace

std::string why_still_queued(const SharedLink::Servo & servo, const FeedbackSample & sample)
{
  const Feedback & f = sample.feedback;
  if (servo.any_sent) {
    // Judged on a packet that came two servo periods after the last ServoJ went out: the packet
    // saw the arm after it, and nothing is sent while the port is held.
    if (sample.received_at - servo.last_sent_at < 2 * std::chrono::milliseconds(servo.period_ms)) {
      return "a ServoJ went out less than two servo periods before the newest packet";
    }
    if (!servo.last_id_known) {return "the last ServoJ's queue id is not known";}
    if (f.current_command_id < servo.last_sent_id) {
      return "ServoJ of ours are still queued (CurrentCommandId " +
             std::to_string(f.current_command_id) + ", last sent " +
             std::to_string(servo.last_sent_id) + ")";
    }
  }
  return "";
}

std::string why_not_lent(
  const SharedLink::Servo & servo, bool faulted, bool stopping, const FeedbackSample & sample,
  double at_rest_below_deg_s)
{
  if (faulted) {return "the arm hardware has faulted";}
  if (stopping) {return "the arm hardware is stopping the arm";}
  std::string queued = why_still_queued(servo, sample);
  if (!queued.empty()) {return queued;}
  const Feedback & f = sample.feedback;
  if (!still(f, at_rest_below_deg_s)) {return "the arm is not at rest";}
  return "";
}

Nova2sDashboard::~Nova2sDashboard()
{
  end_worker();
  feedback_.stop();
  link_.reset();
}

CallbackReturn Nova2sDashboard::on_init(const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  logger_ = rclcpp::get_logger("Nova2sDashboard." + info.name);
  std::string why;
  auto parsed = parse_dashboard_config(info, &why);
  if (!parsed) {
    RCLCPP_FATAL(logger_, "Refusing to load: %s", why.c_str());
    return CallbackReturn::ERROR;
  }
  config_ = *parsed;
  arm_fault_ = arm_fault_for(config_.robot_ip, config_.dashboard_port);
  forget_the_feedback();
  value_state_ = kNan;
  return CallbackReturn::SUCCESS;
}

void Nova2sDashboard::forget_the_feedback()
{
  robot_mode_ = enable_status_ = running_status_ = error_status_ = kNan;
  collision_state_ = safety_state_ = feedback_age_ms_ = kNan;
  alarm_ids_known_state_ = 0.0;
  alarm_id_count_state_ = 0.0;
  alarm_id_states_.fill(kNan);
  tool_states_.fill(kNan);
}

std::vector<hardware_interface::StateInterface> Nova2sDashboard::export_state_interfaces()
{
  const std::string & g = info_.name;
  std::vector<hardware_interface::StateInterface> out;
  out.emplace_back(g, "robot_mode", &robot_mode_);
  out.emplace_back(g, "enable_status", &enable_status_);
  out.emplace_back(g, "running_status", &running_status_);
  out.emplace_back(g, "error_status", &error_status_);
  out.emplace_back(g, "collision_state", &collision_state_);
  out.emplace_back(g, "safety_state", &safety_state_);
  out.emplace_back(g, "feedback_age_ms", &feedback_age_ms_);
  out.emplace_back(g, "request_done", &done_state_);
  out.emplace_back(g, "request_result", &result_state_);
  out.emplace_back(g, "request_value", &value_state_);
  out.emplace_back(g, "request_error_id", &error_id_state_);
  out.emplace_back(g, "request_busy", &busy_state_);
  out.emplace_back(g, "alarm_ids_known", &alarm_ids_known_state_);
  out.emplace_back(g, "alarm_id_count", &alarm_id_count_state_);
  for (std::size_t i = 0; i < kMaxAlarmIds; ++i) {
    out.emplace_back(g, "alarm_id_" + std::to_string(i + 1), &alarm_id_states_[i]);
  }
  for (std::size_t i = 0; i < kToolStateCount; ++i) {
    out.emplace_back(g, kToolStateNames[i], &tool_states_[i]);
  }
  out.emplace_back(g, "arm_fault_kind", &arm_fault_kind_state_);
  out.emplace_back(g, "arm_stop_unconfirmed", &arm_stop_unconfirmed_state_);
  return out;
}

std::vector<hardware_interface::CommandInterface> Nova2sDashboard::export_command_interfaces()
{
  const std::string & g = info_.name;
  std::vector<hardware_interface::CommandInterface> out;
  out.emplace_back(g, "request_seq", &seq_command_);
  out.emplace_back(g, "request_kind", &kind_command_);
  out.emplace_back(g, "request_terminal", &terminal_command_);
  out.emplace_back(g, "request_value", &value_command_);
  return out;
}

CallbackReturn Nova2sDashboard::on_configure(const rclcpp_lifecycle::State &)
{
  std::string why;
  if (!feedback_.start(
      config_.robot_ip, config_.feedback_port, config_.connect_timeout_ms, &why,
      config_.stale_after_ms,
      GapReporter::to_stderr(logger_.get_name())))
  {
    RCLCPP_ERROR(logger_, "Feedback port %u: %s", config_.feedback_port, why.c_str());
    return CallbackReturn::FAILURE;
  }
  auto sample = feedback_.wait_newer(Clock::time_point{}, config_.connect_timeout_ms);
  if (!sample || sample->feedback.robot_type != kNova2sRobotType) {
    RCLCPP_ERROR(
      logger_, "%s", sample ?
      ("The controller says RobotType " + std::to_string(sample->feedback.robot_type) +
      "; a Nova 2s says 162. Not using it.").c_str() :
      ("No whole feedback packet within the connect timeout. " + feedback_.last_problem()).c_str());
    feedback_.stop();
    return CallbackReturn::FAILURE;
  }
  link_ = shared_link_for(config_.robot_ip, config_.dashboard_port);
  bool opened;
  bool not_tcp = false;
  {
    std::lock_guard<InheritingMutex> lock(link_->mutex);
    opened = open_shared_link(
      *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why,
      &not_tcp);
  }
  // OUT OF TCP/IP MODE IS NOT A FAILURE HERE (2026-12-22, Codex on #11): ~/request_control is
  // how it is left, and it runs only on a configured dashboard. Every other request opens the
  // link again and says why it cannot.
  if (!opened && not_tcp) {
    RCLCPP_WARN(
      logger_, "Command port %u: the controller is not in TCP/IP control mode; "
      "~/request_control asks for it", config_.dashboard_port);
  } else if (!opened) {
    RCLCPP_ERROR(logger_, "Command port %u: %s", config_.dashboard_port, why.c_str());
    link_.reset();
    feedback_.stop();
    return CallbackReturn::FAILURE;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = true;
    pending_.reset();
    busy_ = false;
    reading_ids_ = false;
    ids_known_ = false;
    ids_.clear();
    ids_tried_ = false;
  }
  worker_ = std::thread([this] {worker_loop();});
  RCLCPP_INFO(
    logger_, "Dashboard of the Nova 2s at %s: %d outputs, %d inputs", config_.robot_ip.c_str(),
    config_.outputs, config_.inputs);
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_cleanup(const rclcpp_lifecycle::State &)
{
  end_worker();
  feedback_.stop();
  link_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_activate(const rclcpp_lifecycle::State &)
{
  copy_the_arm_fault();  // before the first read(): a controller started now shows it at once
  // Whatever the command interfaces hold now was not asked of this activation.
  // Only a number write() would have taken (Codex, on #2, round 6): one beyond 2^53 - 1 left
  // in the command interface would otherwise refuse every request after it.
  if (whole(seq_command_) && seq_command_ <= kLargestSeq) {
    last_seq_seen_ = std::max(last_seq_seen_, seq_command_);
  }
  std::lock_guard<std::mutex> lock(mutex_);
  accepting_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_deactivate(const rclcpp_lifecycle::State &)
{
  // Nothing taken from now on, nothing taken but not yet started will start, and what has
  // started is watched to its end before this returns (Codex, on #2).
  std::unique_lock<std::mutex> lock(mutex_);
  accepting_ = false;
  if (pending_) {
    // Said, so whoever waits for this number is answered (Codex, on #2).
    finished_seq_ = pending_->seq;
    finished_ = Outcome{RequestResult::kCancelled, kNan, 0};
    pending_.reset();
  }
  // The worker's own GetErrorID() too: nothing is sent once this returns (Codex, on #8).
  idle_.wait(lock, [this] {return !busy_ && !reading_ids_;});
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_shutdown(const rclcpp_lifecycle::State &)
{
  end_worker();
  feedback_.stop();
  link_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Nova2sDashboard::on_error(const rclcpp_lifecycle::State &)
{
  end_worker();
  feedback_.stop();
  link_.reset();
  // The controller manager may leave the dashboard's controller active on an unconfigured
  // hardware, reading these as they are (as it does the arm's, Nova2sSystem::forget_the_state):
  // the last packet's state must not read as a present one.
  forget_the_feedback();
  RCLCPP_ERROR(logger_, "Dashboard in error. Configure it again to use it.");
  return CallbackReturn::SUCCESS;
}

void Nova2sDashboard::end_worker()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = false;
    accepting_ = false;
    pending_.reset();
  }
  wake_.notify_all();
  if (worker_.joinable()) {worker_.join();}
}

void Nova2sDashboard::copy_the_arm_fault()
{
  // Not 30004's: kept while the stream is lost too, so the supervisor reads it as soon as this
  // component is back (2026-12-25, nova2s fault-kind contract).
  arm_fault_kind_state_ = static_cast<double>(arm_fault_->kind.load());
  arm_stop_unconfirmed_state_ = arm_fault_->stop_unconfirmed.load() ? 1.0 : 0.0;
}

return_type Nova2sDashboard::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  copy_the_arm_fault();
  auto sample = feedback_.latest();
  const double age_ms = sample ?
    std::chrono::duration<double, std::milli>(Clock::now() - sample->received_at).count() : kNan;
  // The stream is lost, closed or silent: no request can be judged and the state is not known.
  // ERROR, so ros2_control takes the component to unconfigured, and configuring it again opens
  // a new stream (2026-12-24, nova2s reconnect contract). The connection this component holds is
  // never reopened here.
  if (!sample || age_ms > config_.idle_stale_after_ms) {
    RCLCPP_ERROR(
      logger_, "%s", sample ?
      ("The newest feedback packet is " + std::to_string(static_cast<int>(age_ms)) +
      " ms old (idle_stale_after_ms " + std::to_string(config_.idle_stale_after_ms) + ")" +
      (feedback_.connected() ? std::string() : ": " + feedback_.last_problem())).c_str() :
      "No feedback packet has arrived");
    forget_the_feedback();
    return return_type::ERROR;
  }
  if (age_ms <= config_.stale_after_ms) {
    const Feedback & f = sample->feedback;
    robot_mode_ = static_cast<double>(f.robot_mode);
    enable_status_ = f.enable_status;
    running_status_ = f.running_status;
    error_status_ = f.error_status;
    collision_state_ = f.collision_state;
    safety_state_ = f.safety_state;
    // All or none: a tool shown with one number missing would be a tool the controller is not using.
    if (tool_and_load_finite(f)) {
      tool_states_ = {
        static_cast<double>(f.tool_index),
        f.tool_position_mm[0], f.tool_position_mm[1], f.tool_position_mm[2],
        f.tool_rotation_deg[0], f.tool_rotation_deg[1], f.tool_rotation_deg[2],
        f.payload_mass_kg, f.payload_cog_mm[0], f.payload_cog_mm[1], f.payload_cog_mm[2]};
    } else {
      tool_states_.fill(kNan);
    }
  } else {
    robot_mode_ = enable_status_ = running_status_ = error_status_ = kNan;
    collision_state_ = safety_state_ = kNan;
    tool_states_.fill(kNan);
  }
  feedback_age_ms_ = age_ms;
  // Bytes thrown away since that packet (a broken one) start a new generation at once: the
  // numbers are no longer said while that packet is still the newest (Codex, on #8, round 5).
  const bool nothing_lost_since =
    sample && sample->alarm_generation == feedback_.alarm_generation();
  std::lock_guard<std::mutex> lock(mutex_);
  // Said only for the alarm they were read in, and only while a fresh packet still shows it.
  const bool known = sample && age_ms <= config_.stale_after_ms && in_alarm(sample->feedback) &&
    nothing_lost_since && ids_known_ && ids_key_ == alarm_key(*sample);
  alarm_ids_known_state_ = known ? 1.0 : 0.0;
  alarm_id_count_state_ = known ? static_cast<double>(ids_.size()) : 0.0;
  for (std::size_t i = 0; i < kMaxAlarmIds; ++i) {
    alarm_id_states_[i] = known && i < ids_.size() ? static_cast<double>(ids_[i]) : kNan;
  }
  done_state_ = finished_seq_;
  result_state_ = static_cast<double>(finished_.result);
  value_state_ = finished_.value;
  error_id_state_ = finished_.error_id;
  busy_state_ = busy_seq_;
  return return_type::OK;
}

return_type Nova2sDashboard::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  const double seq = seq_command_;
  // Only numbers a double counts exactly: one beyond would leave no next (Codex, on #2).
  if (!whole(seq) || seq <= last_seq_seen_ || seq > kLargestSeq) {return return_type::OK;}
  last_seq_seen_ = seq;
  Request r{seq, kind_of(kind_command_), terminal_command_, value_command_};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!accepting_) {return return_type::OK;}
    if (busy_ || pending_ || reading_ids_) {
      // Not queued: a request that waits behind another would run on a state nobody judged.
      // Said apart from the results, so the one that runs is not hidden (Codex, on #2). Behind
      // the worker's own GetErrorID() too: its reply may never come, and the request would run
      // after whoever asked for it has stopped waiting (Codex, on #8, round 4).
      busy_seq_ = seq;
      return return_type::OK;
    }
    pending_ = r;
  }
  wake_.notify_all();
  return return_type::OK;
}

void Nova2sDashboard::worker_loop()
{
  while (true) {
    Request request;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait_for(lock, kWorkerLook, [this] {return !running_ || pending_.has_value();});
      if (!running_) {return;}
      if (!pending_) {
        lock.unlock();
        look_for_alarm_ids();
        continue;
      }
      request = *pending_;
      pending_.reset();
      busy_ = true;
    }
    Outcome outcome = run(request);
    RCLCPP_INFO(
      logger_, "Request %.0f (kind %d): %s", request.seq, request.kind,
      result_name(outcome.result).c_str());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      busy_ = false;
      finished_seq_ = request.seq;
      finished_ = outcome;
    }
    idle_.notify_all();
    // Also after every request, not only when none comes for kWorkerLook: requests that keep
    // coming must not keep the alarm numbers from being read (Codex, on #8, round 3). Still at
    // most once a second while they are not known.
    look_for_alarm_ids();
  }
}

bool Nova2sDashboard::at_rest(const Feedback & f) const
{
  return still(f, config_.at_rest_below_deg_s);
}

std::optional<FeedbackSample> Nova2sDashboard::fresh_sample() const
{
  // A packet that arrived after this moment, so nothing judged is older than the request.
  return feedback_.wait_newer(Clock::now(), config_.stale_after_ms);
}

bool Nova2sDashboard::still_fresh(const FeedbackSample & sample) const
{
  // Looked at again just before the sentence goes out: a pause between judging and sending
  // must not let an old reading stand for now (Codex, on #2 to #4 together, round 11).
  return Clock::now() - sample.received_at <= std::chrono::milliseconds(config_.stale_after_ms);
}

bool Nova2sDashboard::arm_servoing() const
{
  std::lock_guard<InheritingMutex> lock(link_->mutex);
  return link_->servoing;
}

Nova2sDashboard::AlarmKey Nova2sDashboard::alarm_key(const FeedbackSample & sample) const
{
  return AlarmKey{sample.alarm_generation, clears_sent_};
}

void Nova2sDashboard::keep_alarm_ids(
  AlarmKey key, std::optional<std::vector<std::int32_t>> ids)
{
  // Kept with the alarm they were read for; read() says them only while that alarm stands.
  std::lock_guard<std::mutex> lock(mutex_);
  ids_key_ = key;
  ids_known_ = ids.has_value();
  ids_ = ids ? std::move(*ids) : std::vector<std::int32_t>{};
}

std::optional<std::vector<std::int32_t>> Nova2sDashboard::read_error_ids(int timeout_ms)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ids_tried_ = true;
    ids_tried_at_ = Clock::now();
  }
  auto r = link_->link.call("GetErrorID()", timeout_ms);
  if (r.outcome != DashboardLink::Outcome::kAnswered) {
    RCLCPP_WARN(
      logger_, "GetErrorID(): %s; the alarm numbers are not known", outcome_name(r.outcome).c_str());
    return std::nullopt;
  }
  if (r.reply.error_id != 0) {
    RCLCPP_WARN(
      logger_, "GetErrorID() refused: %s; the alarm numbers are not known",
      explain_error_id(r.reply.error_id).c_str());
    return std::nullopt;
  }
  auto ids = parse_error_ids(r.reply, kMaxAlarmIds);
  if (!ids) {
    RCLCPP_ERROR(
      logger_, "GetErrorID(): a reply this driver cannot read in full (or more than %zu ids): "
      "\"%s\"; the alarm numbers are not known", kMaxAlarmIds, r.said.c_str());
  }
  return ids;
}

std::optional<int> Nova2sDashboard::lend_for_read(
  const std::optional<FeedbackSample> & sample, std::string * why)
{
  // The at-rest rule (design 4 (g2)). The servo thread waits for the port while a read holds it,
  // so a read is let through only when the arm has nothing to do: nothing of ours queued, nothing
  // sent lately, the arm at rest, and the arm component neither faulted nor stopping.
  auto refuse = [&](const std::string & reason) -> std::optional<int> {
      *why = reason;
      return std::nullopt;
    };
  // A connection that is not in step is never opened anew while the arm servos. A late reply to
  // an earlier read that has come since is skipped, first: what is judged below is the last thing
  // before the read goes out (Codex, on #8, round 3).
  if (link_->link.poisoned()) {
    link_->link.skip_late_replies();
    if (after_skip_for_test_) {after_skip_for_test_();}
  }
  if (!link_->link.connected() || link_->link.poisoned()) {
    return refuse("the command port is not in step");
  }
  // Judged on the newest packet, not the one taken before the port was: one that came since
  // (the arm moved at the pendant, say) is what the arm is now (Codex, on #8, round 4). It came
  // no earlier than that one, so after the request too.
  if (!sample) {return refuse("no fresh feedback");}
  const auto newest = feedback_.latest();
  if (!newest || newest->seq < sample->seq || !still_fresh(*newest)) {
    return refuse("no fresh feedback");
  }
  const auto & servo = link_->servo;
  std::string judged = why_not_lent(
    servo, link_->servo_faulted, link_->servo_stopping, *newest, config_.at_rest_below_deg_s);
  if (!judged.empty()) {return refuse(judged);}
  // Bounded by the servo thread's own reply timeout: the longest it may wait for the port.
  return std::max(1, std::min(config_.reply_timeout_ms, servo.reply_timeout_ms));
}

void Nova2sDashboard::look_for_alarm_ids()
{
  auto s = feedback_.latest();
  if (!s || !still_fresh(*s) || !in_alarm(s->feedback)) {return;}
  if (before_alarm_look_for_test_) {before_alarm_look_for_test_();}
  AlarmKey key;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!accepting_) {return;}
    // A request taken already goes first: it is not kept waiting behind this read (Codex, on
    // #8, round 5). Looked at again after it.
    if (pending_ || busy_) {return;}
    key = alarm_key(*s);
    if (ids_known_ && ids_key_ == key) {return;}
    if (ids_tried_ && Clock::now() - ids_tried_at_ < kAlarmIdsRetry) {return;}
    // Counted as tried even if the port is not lent below: looked at again in a second.
    ids_tried_ = true;
    ids_tried_at_ = Clock::now();
    // Taken in the same hold as accepting_: a deactivation waits for this read to end.
    reading_ids_ = true;
  }
  struct Done
  {
    Nova2sDashboard * self;
    ~Done()
    {
      {
        std::lock_guard<std::mutex> lock(self->mutex_);
        self->reading_ids_ = false;
      }
      self->idle_.notify_all();
    }
  } done{this};
  std::optional<FeedbackSample> before;
  if (arm_servoing()) {before = fresh_sample();}
  std::unique_lock<InheritingMutex> lock(link_->mutex);
  int timeout_ms = config_.reply_timeout_ms;
  if (link_->servoing) {
    std::string why;
    auto lent = lend_for_read(before, &why);
    if (!lent) {
      RCLCPP_DEBUG(logger_, "GetErrorID() not sent while the arm servos: %s", why.c_str());
      return;
    }
    timeout_ms = *lent;
  } else {
    std::string why;
    if (!open_shared_link(
        *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why))
    {
      RCLCPP_WARN(logger_, "GetErrorID() not sent: command port %u: %s", config_.dashboard_port,
        why.c_str());
      return;
    }
  }
  auto ids = read_error_ids(timeout_ms);
  lock.unlock();  // the port is not held while the numbers are checked against 30004
  keep_alarm_ids(key, still_the_same_alarm(key, std::move(ids)));
}

std::optional<std::vector<std::int32_t>> Nova2sDashboard::still_the_same_alarm(
  AlarmKey key, std::optional<std::vector<std::int32_t>> ids)
{
  // The alarm may have cleared, and another begun, while GetErrorID() was on its way, with
  // 30004 not yet showing it: the numbers are kept only if a packet that came after the reply
  // still shows the alarm they were asked for (FeedbackReader counts every packet). None within
  // stale_after_ms: not known (Codex, on #8, round 4).
  if (!ids) {return std::nullopt;}
  auto after = feedback_.wait_newer(Clock::now(), config_.stale_after_ms);
  if (!after || !in_alarm(after->feedback)) {return std::nullopt;}
  std::lock_guard<std::mutex> lock(mutex_);
  if (!(alarm_key(*after) == key)) {return std::nullopt;}
  return ids;
}

void Nova2sDashboard::read_back_alarm_ids()
{
  // Right after the ClearError() this request sent, on the port it holds (never servoing here).
  if (!link_->link.connected() || link_->link.poisoned()) {return;}
  auto s = fresh_sample();
  if (!s || !in_alarm(s->feedback)) {return;}
  AlarmKey key;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    key = alarm_key(*s);
  }
  keep_alarm_ids(key, still_the_same_alarm(key, read_error_ids(config_.reply_timeout_ms)));
}

Nova2sDashboard::Outcome Nova2sDashboard::run(const Request & request)
{
  if (request.kind == 0) {return {RequestResult::kInvalid, kNan, 0};}
  const auto kind = static_cast<RequestKind>(request.kind);
  const bool a_read = kind == RequestKind::kReadInput || kind == RequestKind::kReadOutput;
  // A read while the arm servos is judged on a packet that came after it was asked for, taken
  // before the port is: the port is then held only for the read itself.
  std::optional<FeedbackSample> before;
  if (a_read && arm_servoing()) {before = fresh_sample();}
  // Held to the last reading: the arm cannot activate in the middle of a request.
  std::unique_lock<InheritingMutex> lock(link_->mutex);
  if (link_->servoing) {
    if (!a_read) {return {RequestResult::kArmServoing, kNan, 0};}
    std::string why;
    auto lent = lend_for_read(before, &why);
    if (!lent) {
      RCLCPP_INFO(logger_, "Not reading while the arm servos: %s", why.c_str());
      return {RequestResult::kArmServoing, kNan, 0};
    }
    return io(request, kind, *lent);
  }
  if (kind == RequestKind::kRequestControl) {return request_control();}
  // After a reply that never came the old connection is not used again: a new one carries no
  // late reply. Whether the sentence ran is told by the state read from 30004.
  std::string why;
  if (!open_shared_link(
      *link_, config_.robot_ip, config_.dashboard_port, config_.connect_timeout_ms, &why))
  {
    RCLCPP_ERROR(logger_, "Command port %u: %s", config_.dashboard_port, why.c_str());
    return {RequestResult::kPortUnusable, kNan, 0};
  }
  Outcome out;
  switch (kind) {
    case RequestKind::kEnable:
    case RequestKind::kDisable:
      out = power(kind, lock);
      break;
    case RequestKind::kClearError:
      out = clear_error(lock);
      break;
    case RequestKind::kStartDrag:
    case RequestKind::kStopDrag:
      out = drag(kind == RequestKind::kStartDrag);
      break;
    default:
      out = io(request, kind, config_.reply_timeout_ms);
      break;
  }
  return out;
}

Nova2sDashboard::Outcome Nova2sDashboard::power(
  RequestKind kind, std::unique_lock<InheritingMutex> &)
{
  const bool enable = kind == RequestKind::kEnable;
  return change_mode(
    enable ? "EnableRobot()" : "DisableRobot()", enable ? kDisabled : kEnabled,
    enable ? kEnabled : kDisabled, enable, true);
}

Nova2sDashboard::Outcome Nova2sDashboard::drag(bool start)
{
  // Into drag from ENABLE at rest; out of it from BACKDRIVE, held or not (a person may still
  // have a hand on it: StopDrag() is what lets go of it). Both stay enabled.
  return change_mode(
    start ? "StartDrag()" : "StopDrag()", start ? kEnabled : kBackdrive,
    start ? kBackdrive : kEnabled, true, start);
}

Nova2sDashboard::Outcome Nova2sDashboard::change_mode(
  const std::string & sentence, std::uint64_t from, std::uint64_t wanted, bool enabled,
  bool need_rest)
{
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  const Feedback & f = s->feedback;
  if (in_alarm(f) || f.collision_state != 0) {return {RequestResult::kAlarm, kNan, 0};}
  if (f.robot_mode != from) {
    return {RequestResult::kWrongState, static_cast<double>(f.robot_mode), 0};
  }
  if (need_rest && !at_rest(f)) {return {RequestResult::kMoving, kNan, 0};}

  RCLCPP_WARN(logger_, "Sending %s, as asked", sentence.c_str());
  // Right before it goes out, after the log (Codex, on #2 to #4 together, round 12).
  if (!still_fresh(*s)) {return {RequestResult::kNoFeedback, kNan, 0};}
  auto r = link_->link.call(sentence, config_.power_timeout_ms);
  if (r.outcome != DashboardLink::Outcome::kAnswered) {
    RCLCPP_ERROR(
      logger_, "%s: %s; it may or may not have run", sentence.c_str(),
      outcome_name(r.outcome).c_str());
    return {RequestResult::kNoAnswer, kNan, 0};
  }
  if (r.reply.error_id != 0) {
    RCLCPP_ERROR(
      logger_, "%s refused: %s", sentence.c_str(), explain_error_id(r.reply.error_id).c_str());
    return {RequestResult::kControllerRefused, kNan, r.reply.error_id};
  }
  // Said by a packet that came after the reply, never by the reply.
  const auto deadline = Clock::now() + std::chrono::milliseconds(config_.power_timeout_ms);
  auto last = Clock::now();
  double seen = kNan;
  while (Clock::now() < deadline) {
    const int left_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now()).count());
    auto p = feedback_.wait_newer(last, std::max(1, std::min(left_ms, config_.stale_after_ms)));
    if (!p) {
      if (left_ms < config_.stale_after_ms) {break;}  // the window ended, not the stream
      return {RequestResult::kNoFeedback, seen, 0};
    }
    // Only what was seen within power_timeout_ms (Codex, on #2, round 4).
    if (p->received_at > deadline) {break;}
    last = p->received_at;
    seen = static_cast<double>(p->feedback.robot_mode);
    // The mode, and the rest of the same packet agreeing with it: enabled (or not) and no
    // alarm (Codex, on #2 to #4 together, round 10).
    const Feedback & g = p->feedback;
    const bool agrees = (g.enable_status != 0) == enabled && g.error_status == 0 &&
      g.collision_state == 0;
    if (g.robot_mode == wanted && agrees) {return {RequestResult::kDone, seen, 0};}
  }
  // Said as a failure and nothing more (2026-12-16, user decision: minimal first; a lockout
  // until a person confirms is for later, design doc 4 (g)).
  return {RequestResult::kNotReached, seen, 0};
}

Nova2sDashboard::Outcome Nova2sDashboard::request_control()
{
  // Outside TCP/IP mode the controller answers every other sentence "Control Mode Is Not
  // Tcp", the probe RobotMode() of open_shared_link included, so this one runs on a
  // connection of its own making. Evidence of the mode is a RobotMode() answered afterwards,
  // on a new connection (open_shared_link's probe), never RequestControl()'s own reply.
  //
  // ONE DEADLINE FOR ALL OF IT (Codex on #11): two connections with their probes and two
  // power_timeout_ms (the answer, and what is left for the probe after it). The controller's
  // answer_timeout_s is set above this (nova2s_controllers/README.md). Each step gets what is
  // left; nothing is sent once too little is.
  const auto deadline = Clock::now() +
    std::chrono::milliseconds(2 * config_.connect_timeout_ms + 2 * config_.power_timeout_ms);
  auto left_ms = [&deadline](int at_most) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now()).count();
      return static_cast<int>(std::max<long long>(0, std::min<long long>(at_most, left)));
    };
  auto judge = [this](const Feedback & f) -> std::optional<Outcome> {
      if (in_alarm(f) || f.collision_state != 0) {return Outcome{RequestResult::kAlarm, kNan, 0};}
      if (f.robot_mode != kPoweredOff && f.robot_mode != kDisabled) {
        return Outcome{RequestResult::kWrongState, static_cast<double>(f.robot_mode), 0};
      }
      // AT REST, as for any other request that changes the controller (Codex on #11).
      if (!at_rest(f)) {return Outcome{RequestResult::kMoving, static_cast<double>(f.robot_mode), 0};}
      return std::nullopt;
    };
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  const Feedback & f = s->feedback;
  if (auto no = judge(f)) {return *no;}
  // Done, with the RobotMode of a packet after the answering probe (DashboardResult.msg), or
  // NaN when none came in time (Codex on #11, round 2).
  auto mode_after_the_probe = [&]() -> Outcome {
      auto after = fresh_sample();
      return {RequestResult::kDone,
        after ? static_cast<double>(after->feedback.robot_mode) : kNan, 0};
    };
  std::string why;
  bool not_tcp = false;
  // Already in TCP/IP mode: the probe is answered, and nothing is sent. A connection opened
  // earlier says nothing of the mode now (the pendant may have taken it since): a new one is
  // opened, and its probe asked (the arm is not servoing here: run() checked, holding the mutex).
  link_->link.close();
  if (open_shared_link(
      *link_, config_.robot_ip, config_.dashboard_port, left_ms(config_.connect_timeout_ms),
      &why, &not_tcp))
  {
    RCLCPP_INFO(logger_, "Already in TCP/IP mode; RequestControl() not sent");
    return mode_after_the_probe();
  }
  // ONLY ON THE CONTROLLER'S OWN WORD that it is out of TCP/IP mode (Codex on #11): a probe
  // that timed out, was cut off or said something else may be a controller already in it.
  if (!not_tcp) {
    RCLCPP_ERROR(
      logger_, "RequestControl() not sent: the probe did not say the mode is not TCP: %s",
      why.c_str());
    return {RequestResult::kPortUnusable, kNan, 0};
  }
  // Our probe's connection just closed: the controller may still hold it and refuse this one
  // as "occupied" (nothing it is sent on it runs). That refusal alone is waited out, as
  // open_shared_link does, within the deadline; nothing else is retried.
  const int answer_ms = config_.power_timeout_ms;
  DashboardLink::Result r;
  bool sent = false;
  // Said before the last look at the arm, so nothing slow stands between that look and the
  // sentence (Codex on #11, round 2).
  RCLCPP_WARN(logger_, "Sending RequestControl(), as asked (the pendant gives up control)");
  while (true) {
    if (!link_->link.connect(
        config_.robot_ip, config_.dashboard_port, left_ms(config_.connect_timeout_ms), &why))
    {
      RCLCPP_ERROR(logger_, "Command port %u: %s", config_.dashboard_port, why.c_str());
      return {RequestResult::kPortUnusable, kNan, 0};
    }
    // Judged again on a packet newer than the probe and the new connection.
    s = fresh_sample();
    if (!s) {
      link_->link.close();
      return {RequestResult::kNoFeedback, kNan, 0};
    }
    if (auto no = judge(s->feedback)) {
      link_->link.close();
      return *no;
    }
    // Enough time left for the whole answer and the probe after it, or nothing goes out.
    if (left_ms(answer_ms + config_.connect_timeout_ms) < answer_ms + config_.connect_timeout_ms ||
      !still_fresh(*s))
    {
      link_->link.close();
      RCLCPP_ERROR(
        logger_, "RequestControl() not sent%s: too little of its time is left",
        sent ? " again after \"occupied\"" : "");
      return {RequestResult::kCancelled, kNan, 0};
    }
    sent = true;
    r = link_->link.call("RequestControl()", answer_ms);
    link_->link.close();  // its reply, answered or not, is not read again
    // Only the whole refusal of the connection, on which nothing ran, is tried again; any
    // other sentence may follow a RequestControl() that ran (Codex on #11, round 2).
    const bool occupied = r.outcome != DashboardLink::Outcome::kAnswered && says_occupied(r.said);
    if (!occupied) {break;}
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  if (r.outcome != DashboardLink::Outcome::kAnswered) {
    RCLCPP_ERROR(
      logger_, "RequestControl(): %s (the controller said \"%s\"); it may or may not have run",
      outcome_name(r.outcome).c_str(), r.said.c_str());
    return {RequestResult::kNoAnswer, kNan, 0};
  }
  if (r.reply.error_id != 0) {
    RCLCPP_ERROR(
      logger_, "RequestControl() refused: %s", explain_error_id(r.reply.error_id).c_str());
    return {RequestResult::kControllerRefused, kNan, r.reply.error_id};
  }
  if (!open_shared_link(
      *link_, config_.robot_ip, config_.dashboard_port,
      std::max(1, left_ms(config_.connect_timeout_ms)), &why))
  {
    RCLCPP_ERROR(logger_, "RequestControl() taken, but TCP/IP mode is not seen: %s", why.c_str());
    return {RequestResult::kNotReached, kNan, 0};
  }
  return mode_after_the_probe();
}

Nova2sDashboard::Watch Nova2sDashboard::watch_at_rest(
  Clock::time_point since, int window_ms, Clock::time_point answered_at,
  std::optional<Feedback> * last_seen)
{
  // Every packet since the mark (set before the sentence went out) counts, those that came
  // while the reply was awaited included (feedback_reader.hpp, SinceMark).
  const auto deadline = since + std::chrono::milliseconds(window_ms);
  auto stop_it = [&]() {
      // On a poisoned link Stop() is still the one sentence that goes out (dashboard_link.hpp).
      auto stop = link_->link.call("Stop()", config_.reply_timeout_ms);
      RCLCPP_ERROR(
        logger_, "The arm moved after ClearError(); Stop() %s. Look at the arm.",
        stop.outcome == DashboardLink::Outcome::kAnswered && stop.reply.error_id == 0 ?
        "was accepted" : "was NOT accepted");
      return Watch::kMovedAndStopTried;
    };
  // Only packets read within the window count, by when they were read (feedback_reader.hpp):
  // a look after the deadline sees the whole window and nothing past it (Codex, on #2,
  // rounds 6 to 8).
  feedback_.end_window_at(deadline);
  while (true) {
    const bool past = Clock::now() >= deadline;
    auto seen = feedback_.since_mark();
    // A motion already seen is stopped at once, whatever is still to be counted (Codex, on #2
    // and #3 together, round 5).
    if (seen.moved) {
      *last_seen = seen.last;
      return stop_it();
    }
    if (past && seen.counted_before < deadline) {
      // Something read within the window may not be counted yet (Codex, on #2, round 9):
      // wait for the reading thread to come round, or say it was not seen.
      if (Clock::now() < deadline + std::chrono::milliseconds(config_.stale_after_ms)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        continue;
      }
      *last_seen = seen.last;
      if (seen.moved) {return stop_it();}
      return Watch::kNotSeen;
    }
    *last_seen = seen.last;
    if (seen.moved) {return stop_it();}
    if (seen.longest_gap_ms > config_.stale_after_ms) {return Watch::kNotSeen;}
    if (past) {
      // Never from no packet, nor from packets that all came before the reply.
      // Nor from a packet counted after the deadline: the window was ended late (this thread
      // was held up) and what came after it is no part of the answer (Codex, on #2 and #3
      // together, round 3).
      return seen.packets > 0 && seen.last_at >= answered_at && seen.last_at <= deadline ?
             Watch::kStillAtRest : Watch::kNotSeen;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}

Nova2sDashboard::Outcome Nova2sDashboard::clear_error(std::unique_lock<InheritingMutex> &)
{
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  if (!in_alarm(s->feedback)) {
    return {RequestResult::kWrongState, static_cast<double>(s->feedback.robot_mode), 0};
  }
  if (!at_rest(s->feedback)) {return {RequestResult::kMoving, kNan, 0};}

  RCLCPP_WARN(logger_, "Sending ClearError(), as asked. It does not enable the arm.");
  // Every packet from before the sentence goes out is watched, those that come while its reply
  // is awaited too: a queue the alarm held may run as soon as it is cleared, even a motion that
  // is over before the reply, and the reply may be late or lost (Codex, on #2). The reply is
  // awaited only reply_timeout_ms: the longest a motion can go on before Stop() can be sent
  // (one command port, one sentence at a time).
  feedback_.mark(config_.at_rest_below_deg_s);
  // Right before it goes out, after the log, the mark and the wait for mutex_: judged again, in
  // full, on the newest packet (Codex, on #2 to #4 together, round 12; on #8, round 6). Only then
  // is it counted as sent.
  if (before_clear_check_for_test_) {before_clear_check_for_test_();}
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto newest = feedback_.latest();
    if (!newest || newest->seq < s->seq || !still_fresh(*newest)) {
      return {RequestResult::kNoFeedback, kNan, 0};
    }
    if (!in_alarm(newest->feedback)) {
      return {RequestResult::kWrongState, static_cast<double>(newest->feedback.robot_mode), 0};
    }
    if (!at_rest(newest->feedback)) {return {RequestResult::kMoving, kNan, 0};}
    // The numbers read before the clear are of the alarm it ends, whatever comes after.
    ++clears_sent_;
  }
  const auto sent_at = Clock::now();
  auto r = link_->link.call("ClearError()", config_.reply_timeout_ms);
  if (r.outcome == DashboardLink::Outcome::kNotConnected) {
    return {RequestResult::kPortUnusable, kNan, 0};
  }
  std::optional<Feedback> seen;
  // The window runs power_timeout_ms past the reply, whenever the reply came.
  const auto answered_at = Clock::now();
  const int window_ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
      answered_at - sent_at).count()) + config_.power_timeout_ms;
  const auto watched = watch_at_rest(sent_at, window_ms, answered_at, &seen);
  const double mode = seen ? static_cast<double>(seen->robot_mode) : kNan;
  if (watched == Watch::kMovedAndStopTried) {
    return {RequestResult::kMovedAfterClear, mode, 0};
  }
  if (watched == Watch::kNotSeen || !seen) {
    // Unwatched after a clear, answered or not: whatever it released may be moving now.
    // Stopped, once, and said as unknown (Codex, on #2, rounds 3 and 4).
    auto stop = link_->link.call("Stop()", config_.reply_timeout_ms);
    RCLCPP_ERROR(
      logger_, "30004 went quiet after ClearError() (%s); Stop() %s. Look at the arm.",
      outcome_name(r.outcome).c_str(),
      stop.outcome == DashboardLink::Outcome::kAnswered && stop.reply.error_id == 0 ?
      "was accepted" : "was NOT accepted");
    return {r.outcome == DashboardLink::Outcome::kAnswered ?
      RequestResult::kNoFeedback : RequestResult::kNoAnswer, mode, 0};
  }
  if (r.outcome != DashboardLink::Outcome::kAnswered) {
    RCLCPP_ERROR(logger_, "ClearError(): %s", outcome_name(r.outcome).c_str());
    return {RequestResult::kNoAnswer, mode, 0};
  }
  if (r.reply.error_id != 0) {
    read_back_alarm_ids();
    return {RequestResult::kControllerRefused, mode, r.reply.error_id};
  }
  // Taken and the alarm still there: said as a failure (2026-12-16, user decision, as above).
  if (in_alarm(*seen)) {
    read_back_alarm_ids();
    return {RequestResult::kStillInAlarm, mode, 0};
  }
  return {RequestResult::kDone, mode, 0};
}

Nova2sDashboard::Outcome Nova2sDashboard::io(
  const Request & request, RequestKind kind, int read_timeout_ms)
{
  const int count = kind == RequestKind::kReadInput ? config_.inputs : config_.outputs;
  if (!whole(request.terminal) || request.terminal < 1 || request.terminal > count) {
    return {RequestResult::kInvalid, kNan, 0};
  }
  const int t = static_cast<int>(request.terminal);
  auto read_level = [&](const std::string & sentence, Outcome * failed) -> std::optional<int> {
      auto r = link_->link.call(sentence, read_timeout_ms);
      if (r.outcome != DashboardLink::Outcome::kAnswered) {
        *failed = {RequestResult::kNoAnswer, kNan, 0};
        return std::nullopt;
      }
      if (r.reply.error_id != 0) {
        *failed = {RequestResult::kControllerRefused, kNan, r.reply.error_id};
        return std::nullopt;
      }
      auto v = r.reply.values.size() == 1 ? parse_number(r.reply.values[0]) : std::nullopt;
      if (!v || (*v != 0.0 && *v != 1.0)) {
        RCLCPP_ERROR(logger_, "%s: an answer that is not 0 or 1: \"%s\"", sentence.c_str(),
          r.said.c_str());
        *failed = {RequestResult::kNoAnswer, kNan, 0};
        return std::nullopt;
      }
      return static_cast<int>(*v);
    };
  Outcome failed;
  if (kind == RequestKind::kReadInput || kind == RequestKind::kReadOutput) {
    auto v = read_level(
      (kind == RequestKind::kReadInput ? "DI(" : "GetDO(") + std::to_string(t) + ")", &failed);
    if (!v) {return failed;}
    return {RequestResult::kDone, static_cast<double>(*v), 0};
  }
  // set_output: only while the arm is at rest (a signal changed mid-motion is a step nobody
  // planned), then read back.
  if (request.value != 0.0 && request.value != 1.0) {return {RequestResult::kInvalid, kNan, 0};}
  auto s = fresh_sample();
  if (!s) {return {RequestResult::kNoFeedback, kNan, 0};}
  if (!at_rest(s->feedback)) {return {RequestResult::kMoving, kNan, 0};}
  if (!still_fresh(*s)) {return {RequestResult::kNoFeedback, kNan, 0};}
  const int level = static_cast<int>(request.value);
  const std::string sentence =
    "DOInstant(" + std::to_string(t) + "," + std::to_string(level) + ")";
  auto r = link_->link.call(sentence, config_.reply_timeout_ms);
  if (r.outcome != DashboardLink::Outcome::kAnswered) {return {RequestResult::kNoAnswer, kNan, 0};}
  if (r.reply.error_id != 0) {
    return {RequestResult::kControllerRefused, kNan, r.reply.error_id};
  }
  auto v = read_level("GetDO(" + std::to_string(t) + ")", &failed);
  if (!v) {return failed;}
  if (*v != level) {return {RequestResult::kReadbackDiffers, static_cast<double>(*v), 0};}
  return {RequestResult::kDone, static_cast<double>(*v), 0};
}

}  // namespace nova2s_driver

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nova2s_driver::Nova2sDashboard, hardware_interface::SystemInterface)
