// The real Dobot Nova 2s under ros2_control. Design: docs/nova2s-driver-design.md.
//
//   JTC --write()--> [latest command] --> servo thread -- ServoJ --> 29999 (the only command port)
//   JTC <--read()--- [latest packet]  <-- reader thread <- 1440 B / 8 ms -- 30004 (read only)
//
// read() and write() never touch a socket. Never sent from here, by any path:
// EnableRobot(), DisableRobot(), ClearError(), RequestControl(). The first three are sent only
// by the dashboard (Nova2sDashboard) when asked, and never while this arm is servoing;
// RequestControl() by nothing. 29999 is shared with the dashboard (shared_link.hpp).
#ifndef NOVA2S_DRIVER__NOVA2S_SYSTEM_HPP_
#define NOVA2S_DRIVER__NOVA2S_SYSTEM_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "nova2s_driver/arm_fault.hpp"
#include "nova2s_driver/config.hpp"
#include "nova2s_driver/dashboard_link.hpp"
#include "nova2s_driver/feedback_reader.hpp"
#include "nova2s_driver/shared_link.hpp"
#include "nova2s_driver/servo_policy.hpp"
#include "nova2s_driver/realtime.hpp"
#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace nova2s_driver
{

class Nova2sSystem : public hardware_interface::SystemInterface
{
public:
  ~Nova2sSystem() override;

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

  // For the tests: why the hardware went to ERROR, or "" while it has not.
  std::string fault() const;
  // For the tests: run on the servo thread after a ServoJ is judged, before the port is taken.
  void set_before_servoj_for_test(std::function<void()> f) {before_servoj_for_test_ = std::move(f);}
  // For the tests: run on the servo thread right after late replies were skipped, port held.
  void set_after_skip_for_test(std::function<void()> f) {after_skip_for_test_ = std::move(f);}
  // For the tests: run on the servo thread right before the last checks take mutex_.
  void set_before_last_check_for_test(std::function<void()> f)
  {
    before_last_check_for_test_ = std::move(f);
  }
  // For the tests: run on the servo thread before it waits for each of its looks.
  void set_before_look_for_test(std::function<void()> f) {before_look_for_test_ = std::move(f);}
  // For the tests: a fault as read() or the servo thread raises one.
  void raise_fault_for_test(const std::string & why, ArmFaultKind kind = ArmFaultKind::kOther)
  {
    raise_fault(why, true, kind);
  }

private:
  // Controller order (J1..J6, degrees) <-> URDF order (radians).
  std::array<double, 6> to_urdf_rad(const std::array<double, 6> & controller_deg) const;
  std::array<double, 6> to_controller_deg(const std::array<double, 6> & urdf_rad) const;

  void servo_loop();
  // Says that `what` runs at ordinary priority, when `error` (realtime.hpp) is not 0.
  void warn_unless_realtime(const char * what, int error) const;
  void forget_the_state();
  // `kind` goes to the process's record for the dashboard to show (arm_fault.hpp): the first
  // fault's kind is kept, as fault_ keeps its reason.
  void raise_fault(const std::string & why, bool send_stop, ArmFaultKind kind);
  // The stop was not confirmed: latched here and in the record. `link_up`: a reply to Stop() came,
  // or a packet after it; the record then says STOP_UNCONFIRMED, not COMMUNICATION.
  void note_stop_unconfirmed(bool link_up);
  // Sends Stop() and watches 30004 until the arm is at rest. True only when Stop() was
  // accepted AND the arm was then SEEN at rest in two packets that came after the reply.
  bool stop_and_watch(const std::string & because);
  bool stop_and_watch_once(const std::string & because);
  void end_servo_thread();
  void stop_if_commanded(const std::string & because);
  // "" when `sample` may be believed, else why not. A packet older than stale_after_ms is not
  // believed while `commanding` (active and not read_only) or when `strict_age`, and one older
  // than idle_stale_after_ms is never (2026-12-24, nova2s reconnect contract). Only while
  // `commanding` are alarms, collisions and modes judged too.
  // `kind`, when given, is set to what the reason is (kNone when "").
  std::string judge_feedback(
    const FeedbackSample & sample, bool commanding, bool strict_age = false,
    ArmFaultKind * kind = nullptr) const;
  // Whether what judge_feedback() said (`kind`) is a drag (BACKDRIVE), as the drag button on the
  // arm or the pendant begins one.
  static bool in_drag(const FeedbackSample & sample, ArmFaultKind kind);
  // Servo thread only. A drag begun at the arm while it was held still is yielded to (true):
  // from then until the next activation nothing is sent, Stop() included, so the arm can be
  // moved by hand and the hardware deactivated without an error (2026-12-31, the user: the
  // button on the arm and the screen are to agree). False, and nothing changed, when a ServoJ of
  // ours may still be queued or running, or a motion was being commanded: then it is an error and
  // the arm is stopped, as before.
  bool yield_to_drag(const FeedbackSample & sample);
  // One call on the shared command port, holding its mutex for the call only.
  DashboardLink::Result call(const std::string & command, int timeout_ms);
  // A ServoJ, recorded for the dashboard's at-rest rule in the same hold of the mutex
  // (shared_link.hpp, SharedLink::servo). nullopt, and nothing sent, when the port was not
  // free at once (a read held it) or, judged again with it held, the arm has faulted, is being
  // ended, or its feedback or commands are stale: the caller decides again.
  // `command_seq`: command_seq_ when the step was judged; a newer one is not sent.
  // `packet_seq`: the 30004 packet (FeedbackSample::seq) the step was judged from; if a newer
  // one has come by the time the port is held, the step is not sent and is judged anew from it.
  std::optional<DashboardLink::Result> call_servoj(
    const std::string & sentence, std::uint64_t command_seq, std::uint64_t packet_seq);
  // Everything the step to be sent was judged on, judged again at once in one hold of mutex_,
  // the port held: the last thing before link.call().
  bool still_as_judged(std::uint64_t command_seq, std::uint64_t packet_seq);
  // The arm no longer owns the port: lets the dashboard use it again.
  void done_servoing();
  // Lets go of the shared link; closes the connection when `close` (after an error, or when it
  // is out of step), so whoever uses it next opens a new one.
  void release_link(bool close);

  rclcpp::Logger logger_ = rclcpp::get_logger("Nova2sSystem");
  DriverConfig config_;

  std::array<double, 6> position_states_rad_{};
  std::array<double, 6> velocity_states_rad_s_{};
  std::array<double, 6> position_commands_rad_{};
  ReadingMatcher reading_matcher_;  // read() and write() only (the controller manager's thread)

  FeedbackReader feedback_;
  std::shared_ptr<SharedLink> link_;  // non-null from on_configure to on_cleanup, commanding only

  std::thread servo_thread_;
  std::atomic<bool> servo_running_{false};
  std::atomic<bool> active_{false};
  std::atomic<bool> faulted_{false};
  std::atomic<bool> sent_since_activation_{false};  // a ServoJ went out (answered or not)
  std::atomic<bool> stop_wanted_{false};            // the fault asks for Stop()
  std::atomic<bool> fault_handled_{false};          // the stop owed has been dealt with
  std::atomic<bool> yielded_{false};                // see yield_to_drag()
  // read() saw a drag: no ServoJ until the servo thread has yielded to it or faulted, even if the
  // arm is back in ENABLE before it looks (Codex, 2026-12-31). Set with mutex_ held.
  std::atomic<bool> drag_seen_{false};
  std::array<double, 6> yielded_command_deg_{};  // set before yielded_; then write() only
  // The servo thread's (and, once it has ended, stop_if_commanded()'s): the last packet judged
  // before a drag showed the arm at rest with nothing of ours queued, and nothing was sent since.
  bool quiet_{true};
  // A Stop() that was refused, or after which the arm was not seen at rest. Latched: the
  // hardware is not activated again until it is configured again (Codex, on #3).
  std::atomic<bool> stop_unconfirmed_{false};
  std::shared_ptr<ArmFaultRecord> arm_fault_;  // set in on_init, for this robot_ip

  mutable InheritingMutex mutex_;  // read() and write() take it too
  // The servo thread waits on it between ticks and a fault wakes it. Per instance, with
  // mutex_: two hardware components in one process must not share one (Codex, on #3).
  std::condition_variable_any wake_;
  std::array<double, 6> latest_command_deg_{};  // controller order, handed to the servo thread
  ReadingMatch latest_command_reading_ = ReadingMatch::kNo;  // with it
  bool hold_seen_ = false;  // a kHeld since the servo thread last looked
  std::array<double, 6> hold_command_deg_{};  // the command it was, controller order
  std::chrono::steady_clock::time_point latest_command_at_{};  // when write() last ran
  ServoLimits limits_;  // from config_, set on activation, before the servo thread starts
  // A command that cannot be followed (can_be_followed) since the servo thread last looked.
  std::optional<std::array<double, 6>> bad_command_deg_;
  CommandPath path_;  // the commands that are not readings, controller order (mutex_)
  std::uint64_t command_seq_ = 0;  // counts changes of what write() hands over
  std::function<void()> before_servoj_for_test_;  // set before activation only
  std::function<void()> after_skip_for_test_;     // set before activation only
  std::function<void()> before_look_for_test_;        // set before activation only
  std::function<void()> before_last_check_for_test_;  // set before activation only
  std::string fault_;
  ServoHistory history_;  // servo thread only, once it runs
};

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__NOVA2S_SYSTEM_HPP_
