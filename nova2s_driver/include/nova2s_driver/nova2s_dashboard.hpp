// The Nova 2s's dashboard under ros2_control: power, alarm, digital IO and the safety state,
// as GPIO interfaces of their own hardware component.
//
// Why a component of its own: ros2_control offers no command interface of an INACTIVE
// hardware, and power is turned on while the arm (Nova2sSystem) is inactive: enable, then
// activate, then move. So the dashboard is a second component, kept active, on the SAME
// connection to 29999 as the arm (shared_link.hpp; the controller takes one client).
// UR's driver keeps the same split, with its dashboard client on a port of its own.
//
// A request is a handshake on the GPIO named after this component:
//
//   command  request_seq       a new whole number (greater than the last) starts a request
//            request_kind      RequestKind
//            request_terminal  for IO: the terminal, 1-based
//            request_value     for set_output: 0 or 1
//   state    request_done      the request_seq of the last request that finished (or was
//                              cancelled by a deactivation before it started)
//            request_busy      the request_seq of the last request refused because another
//                              had not finished (kept apart, so neither hides the other)
//            request_result    RequestResult of that request
//            request_value     what it read: the RobotMode seen after a power request, the
//                              level of an input or an output
//            request_error_id  the controller's ErrorID when it refused (kControllerRefused)
//   state    robot_mode, enable_status, running_status, error_status, collision_state,
//            safety_state (the 30004 byte as it came, active-low bits), feedback_age_ms.
//            NaN while no packet is fresher than stale_after_ms. With none fresher than
//            idle_stale_after_ms (the stream closed, or silent: the LAN unplugged) read()
//            returns ERROR; ros2_control takes the component to unconfigured, and configuring it
//            again opens a new stream (2026-12-24, nova2s reconnect contract).
//   state    alarm_ids_known   1 when the alarm numbers below were read by GetErrorID() during
//                              the alarm the newest packet shows (after it began and after the
//                              last ClearError() sent from here), else 0 (no alarm included)
//            alarm_id_count    how many, 0..kMaxAlarmIds (0 unless known)
//            alarm_id_1 .. alarm_id_32  the ids in the reply's order; NaN past the count
//   state    tool_index, tool_x_mm, tool_y_mm, tool_z_mm, tool_rx_deg, tool_ry_deg,
//            tool_rz_deg, payload_mass_kg, payload_cog_x_mm, payload_cog_y_mm,
//            payload_cog_z_mm (2026-12-24): the tool and the load the controller is using,
//            from the newest packet (Tool 1013, Tool[6] 1248, Load 1168, CenterX/Y/Z 1176).
//            Shown, never used to decide. ALL NaN while no packet is fresh, and while any one
//            of them in the newest packet is not finite.
//
// The requests run on this component's own thread, never in read() or write(), and each holds
// the shared link's mutex from its first check to its last reading. Nothing is sent while the
// arm is servoing, except a read (DI, GetDO, GetErrorID) that the at-rest rule lets through
// (lend_for_read, design 4 (g2)). The same thread reads GetErrorID() by itself, once an alarm is
// seen (at most once a second while it is not known) and right after a ClearError() it sent.
// EnableRobot(), DisableRobot(), ClearError(), RequestControl(), StartDrag() and StopDrag() are
// sent ONLY here, ONLY when asked. Nothing is ever re-sent.
#ifndef NOVA2S_DRIVER__NOVA2S_DASHBOARD_HPP_
#define NOVA2S_DRIVER__NOVA2S_DASHBOARD_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "nova2s_driver/arm_fault.hpp"
#include "nova2s_driver/config.hpp"
#include "nova2s_driver/feedback_reader.hpp"
#include "nova2s_driver/shared_link.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace nova2s_driver
{

enum class RequestKind : int
{
  kEnable = 1,        // EnableRobot(), from DISABLED only
  kDisable = 2,       // DisableRobot(), from ENABLE only, at rest
  kClearError = 3,    // ClearError(), in an alarm only, at rest
  kSetOutput = 4,     // DOInstant(t,v), at rest, then GetDO(t) read back
  kReadOutput = 5,    // GetDO(t)
  kReadInput = 6,     // DI(t)
  // The control mode and drag (2026-12-22, user decision: RequestControl() may be sent).
  kRequestControl = 7,  // RequestControl(), from POWER_OFF or DISABLED; said done when a
                        // RobotMode() on a new connection is answered (TCP/IP mode)
  kStartDrag = 8,       // StartDrag(), from ENABLE, at rest; done when BACKDRIVE (6) is seen
  kStopDrag = 9,        // StopDrag(), from BACKDRIVE (not at rest: a person may hold it);
                        // done when ENABLE (5) is seen
};

enum class RequestResult : int
{
  kNone = 0,
  kDone = 1,
  kBusy = 2,               // another request had not finished; this one was not started
  kInvalid = 3,            // an unknown kind, a terminal outside the cell's, a value not 0/1
  kArmServoing = 4,        // the arm component owns the port (it is active); a read is let
                           // through only by the at-rest rule (why_not_lent)
  kPortUnusable = 5,       // 29999 could not be opened (or the arm servos on a poisoned link)
  kNoFeedback = 6,         // no packet fresher than stale_after_ms
  kWrongState = 7,         // enable not from DISABLED, disable not from ENABLE, clear with no alarm
  kMoving = 8,             // the arm is not at rest
  kAlarm = 9,              // enable / disable in an alarm: clear it first
  kControllerRefused = 10, // answered with a non-zero ErrorID (request_error_id)
  kNoAnswer = 11,          // no reply in time: it may or may not have run. The port is out of
                           // step until the hardware is configured again.
  kNotReached = 12,        // taken, but the mode asked for was not seen within power_timeout_ms
  kStillInAlarm = 13,      // ClearError() taken, the alarm is still there
  kMovedAfterClear = 14,   // the arm moved after ClearError(); Stop() was tried; sent or not, stopped or not, unknown
  kReadbackDiffers = 15,   // the output read back is not what was set
  kCancelled = 16,         // taken, then the dashboard was deactivated before it started
};

// The most alarm numbers said; a reply with more is said as not known (never cut short).
constexpr std::size_t kMaxAlarmIds = 32;

// The tool and load state interfaces, in this order (nova2s_controllers' DashboardController
// reads them by these names).
constexpr std::size_t kToolStateCount = 11;
constexpr std::array<const char *, kToolStateCount> kToolStateNames = {
  "tool_index", "tool_x_mm", "tool_y_mm", "tool_z_mm", "tool_rx_deg", "tool_ry_deg",
  "tool_rz_deg", "payload_mass_kg", "payload_cog_x_mm", "payload_cog_y_mm", "payload_cog_z_mm"};

struct DashboardConfig
{
  std::string robot_ip;
  std::uint16_t dashboard_port = 29999;
  std::uint16_t feedback_port = 30004;
  int connect_timeout_ms = 0;
  int reply_timeout_ms = 0;     // IO and Stop()
  int power_timeout_ms = 0;     // the reply to a power / alarm sentence, and the watch after it
  int stale_after_ms = 0;       // a packet older than this is not shown (NaN), nor judged on
  // No packet fresher than this and read() goes to ERROR: the 30004 stream is lost (closed, or
  // silent as when the LAN is unplugged), and configuring again is what opens a new one.
  int idle_stale_after_ms = kDefaultIdleStaleMs;
  double at_rest_below_deg_s = 0.0;
  int outputs = 0;              // the controller's digital output terminals (no default)
  int inputs = 0;
};

// "" when no ServoJ of the arm's can still be queued at the controller, as `sample` shows it;
// else why not.
std::string why_still_queued(const SharedLink::Servo & servo, const FeedbackSample & sample);

// The at-rest rule (design 4 (g2)), the judgement alone: "" when a read may be lent the port
// the arm servos on, judged on `sample` (a packet that came after the read was asked for);
// else why not. `servo`, `faulted` and `stopping` are the SharedLink's, read with its mutex held.
std::string why_not_lent(
  const SharedLink::Servo & servo, bool faulted, bool stopping, const FeedbackSample & sample,
  double at_rest_below_deg_s);

std::optional<DashboardConfig> parse_dashboard_config(
  const hardware_interface::HardwareInfo & info, std::string * why);

class Nova2sDashboard : public hardware_interface::SystemInterface
{
public:
  ~Nova2sDashboard() override;

  // For the tests: run on the worker, port held, right after late replies were skipped for a
  // read while the arm servos. Set before configure only.
  void set_after_skip_for_test(std::function<void()> f) {after_skip_for_test_ = std::move(f);}
  // For the tests: run on the worker when it looks for the alarm numbers, before it takes its
  // mutex to decide. Set before configure only.
  void set_before_alarm_look_for_test(std::function<void()> f)
  {
    before_alarm_look_for_test_ = std::move(f);
  }
  // For the tests: run on the worker right before ClearError() is judged for the last time.
  void set_before_clear_check_for_test(std::function<void()> f)
  {
    before_clear_check_for_test_ = std::move(f);
  }

  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Request
  {
    double seq = 0.0;
    int kind = 0;
    double terminal = 0.0;
    double value = 0.0;
  };
  struct Outcome
  {
    RequestResult result = RequestResult::kNone;
    double value = std::numeric_limits<double>::quiet_NaN();
    int error_id = 0;
  };

  void worker_loop();
  Outcome run(const Request & request);
  Outcome power(RequestKind kind, std::unique_lock<InheritingMutex> & lock);
  Outcome drag(bool start);
  Outcome request_control();
  // Sends `sentence` (from `from`, at rest when `need_rest`) and watches 30004 for `wanted`
  // with enable_status `enabled`, within power_timeout_ms.
  Outcome change_mode(const std::string & sentence, std::uint64_t from, std::uint64_t wanted,
    bool enabled, bool need_rest);
  Outcome clear_error(std::unique_lock<InheritingMutex> & lock);
  // Watches 30004 from `since` for `window_ms`, stopping the arm at the first motion. Every
  // gap longer than stale_after_ms ends it as not seen.
  enum class Watch { kStillAtRest, kMovedAndStopTried, kNotSeen };
  Watch watch_at_rest(std::chrono::steady_clock::time_point since, int window_ms,
    std::chrono::steady_clock::time_point answered_at, std::optional<Feedback> * last_seen);
  Outcome io(const Request & request, RequestKind kind, int read_timeout_ms);
  // While the arm servos, with the port's mutex held: the reply timeout a read may use when the
  // at-rest rule lends the port for it, judged on `sample` (a packet that came after the read was
  // asked for), or nullopt with `why`.
  std::optional<int> lend_for_read(
    const std::optional<FeedbackSample> & sample, std::string * why);
  bool arm_servoing() const;  // a look, with the port's mutex taken and let go
  // GetErrorID(), with the port's mutex held on a usable link.
  std::optional<std::vector<std::int32_t>> read_error_ids(int timeout_ms);
  void look_for_alarm_ids();       // the worker, between requests
  void read_back_alarm_ids();      // after a ClearError() it sent, the port's mutex held
  // Which alarm a packet shows: the reader's alarm generation, and the ClearError() sent from
  // here (each one ends the alarm before it). With mutex_ held.
  struct AlarmKey
  {
    std::uint64_t generation = 0;
    std::uint64_t clears = 0;
    bool operator==(const AlarmKey & o) const
    {
      return generation == o.generation && clears == o.clears;
    }
  };
  AlarmKey alarm_key(const FeedbackSample & sample) const;
  void keep_alarm_ids(AlarmKey key, std::optional<std::vector<std::int32_t>> ids);
  // `ids` if a packet that came after the reply still shows the alarm `key`; else nullopt.
  std::optional<std::vector<std::int32_t>> still_the_same_alarm(
    AlarmKey key, std::optional<std::vector<std::int32_t>> ids);
  bool at_rest(const Feedback & f) const;
  std::optional<FeedbackSample> fresh_sample() const;
  bool still_fresh(const FeedbackSample & sample) const;
  void end_worker();
  // What the 30004 packets said, as none: NaN, and no alarm numbers.
  void forget_the_feedback();

  rclcpp::Logger logger_ = rclcpp::get_logger("Nova2sDashboard");
  std::function<void()> after_skip_for_test_;
  std::function<void()> before_alarm_look_for_test_;
  std::function<void()> before_clear_check_for_test_;
  DashboardConfig config_;
  FeedbackReader feedback_;
  std::shared_ptr<SharedLink> link_;

  // Interfaces (doubles, as ros2_control has them).
  double robot_mode_ = 0, enable_status_ = 0, running_status_ = 0, error_status_ = 0,
    collision_state_ = 0, safety_state_ = 0, feedback_age_ms_ = 0;
  double done_state_ = 0, result_state_ = 0, value_state_ = 0, error_id_state_ = 0,
    busy_state_ = 0;
  double seq_command_ = 0, kind_command_ = 0, terminal_command_ = 0, value_command_ = 0;
  double alarm_ids_known_state_ = 0, alarm_id_count_state_ = 0;
  std::array<double, kMaxAlarmIds> alarm_id_states_{};
  std::array<double, kToolStateCount> tool_states_{};  // in kToolStateNames' order
  // What the arm hardware at the same address last faulted for (arm_fault.hpp), copied by
  // read() whatever the feedback: ArmFaultKind's number, and 0/1 (2026-12-25).
  double arm_fault_kind_state_ = 0, arm_stop_unconfirmed_state_ = 0;
  std::shared_ptr<ArmFaultRecord> arm_fault_;  // set in on_init
  void copy_the_arm_fault();

  double last_seq_seen_ = 0.0;  // write() only

  std::thread worker_;
  std::mutex mutex_;
  std::condition_variable wake_;
  bool running_ = false;            // mutex_
  std::optional<Request> pending_;  // mutex_: the request the worker is to run or runs
  bool busy_ = false;               // mutex_
  bool accepting_ = false;          // mutex_: active; on_deactivate closes it
  std::condition_variable idle_;    // busy_ went false
  double busy_seq_ = 0.0;           // mutex_
  double finished_seq_ = 0.0;       // mutex_
  Outcome finished_;                // mutex_

  // The alarm numbers (mutex_), said only while the newest fresh packet shows the alarm they
  // were read in (AlarmKey): the reader counts a new alarm at every edge it sees, in every
  // packet (FeedbackReader::alarm_generation), and each ClearError() sent ends one.
  std::uint64_t clears_sent_ = 0;
  AlarmKey ids_key_;
  bool reading_ids_ = false;        // mutex_: the worker reads them on its own; on_deactivate waits
  bool ids_known_ = false;
  std::vector<std::int32_t> ids_;
  std::chrono::steady_clock::time_point ids_tried_at_{};  // the last GetErrorID() sent
  bool ids_tried_ = false;
};

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__NOVA2S_DASHBOARD_HPP_
