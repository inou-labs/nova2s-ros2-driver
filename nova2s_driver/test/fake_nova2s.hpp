// A FAKE Nova 2s controller on 127.0.0.1, for the tests. TEST ONLY.
//
// It plays what the driver relies on and what the real arm was seen to do: one client on
// the command port (a second is told "Connection refused, IP:Port has been occupied" and
// closed), a 1440-byte packet every 8 ms, ServoJ as a QUEUED command that moves the joints
// linearly to its target in t seconds and carries a queue id. How the real controller
// blends ServoJ, and what its CurrentCommandId says while streaming, are NOT known; the
// fake's behaviour there is an assumption the bench has to check
// (docs/nova2s-driver-design.md).
#ifndef FAKE_NOVA2S_HPP_
#define FAKE_NOVA2S_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace nova2s_driver
{

class FakeNova2s
{
public:
  struct Knobs
  {
    std::atomic<int> servoj_reply_delay_ms{0};
    // The controller's own pause (about every 50 s on the real arm): on this ServoJ (1 = the
    // first) the reply comes pause_reply_ms late and 30004 is quiet for pause_feedback_ms.
    std::atomic<int> pause_on_servoj{-1};
    std::atomic<int> pause_reply_ms{0};
    std::atomic<int> pause_feedback_ms{0};
    std::atomic<int> pauses{0};                 // how many pauses were made
    std::atomic<int> swallow_servoj_after{-1};  // answer this many ServoJ, then run but never answer
    std::atomic<int> servoj_runs_longer_ms{0};  // each ServoJ runs this much longer than its t
    std::atomic<int> servoj_error_id{0};        // answer ServoJ with this ErrorID and do not run it
    std::atomic<int> stop_reply_delay_ms{0};
    std::atomic<int> stop_error_id{0};          // refuse Stop() with this ErrorID (the queue runs on)
    std::atomic<bool> feedback_paused{false};   // stop sending packets (connection stays open)
    std::atomic<bool> not_tcp_mode{false};      // answer every sentence "Control Mode Is Not Tcp"
                                                // but RequestControl(), which ends it
    std::atomic<int> request_control_error_id{0};    // refuse RequestControl() with this
    std::atomic<bool> request_control_does_nothing{false};  // answer it, stay out of TCP mode
    std::atomic<bool> swallow_request_control{false};  // run RequestControl() but never answer
    std::atomic<bool> robot_mode_garbled{false};  // answer RobotMode() with a sentence of no meaning
    std::atomic<bool> robot_mode_empty{false};    // answer RobotMode() with no mode in the braces
    // Out of TCP mode, say a longer sentence that begins "Control Mode Is Not Tcp", in two writes.
    std::atomic<bool> not_tcp_said_in_two{false};
    // Run RequestControl(), then answer with a sentence that mentions "occupied" but is not the refusal.
    std::atomic<bool> request_control_says_occupied_after{false};
    std::atomic<int> drag_error_id{0};          // refuse StartDrag()/StopDrag() with this
    std::atomic<bool> drag_does_nothing{false}; // answer them, change nothing
    std::atomic<bool> swallow_drag{false};      // run StartDrag()/StopDrag() but never answer
    std::atomic<int> robot_type{162};
    std::atomic<int> feedback_lag_ms{0};        // report the joints as they were this long ago
    std::atomic<int> safety_state{0xff};        // offset 1420, active-low bits
    std::atomic<int> power_error_id{0};         // refuse EnableRobot()/DisableRobot() with this
    std::atomic<bool> swallow_power{false};     // run EnableRobot()/DisableRobot() but never answer
    std::atomic<bool> clear_leaves_alarm{false};  // ClearError() is taken but the alarm stays
    std::atomic<bool> clear_starts_motion{false}; // ClearError() resumes a queued motion
    std::atomic<bool> do_readback_wrong{false};   // GetDO() answers the other value
    std::atomic<int> mode_change_delay_ms{0};     // EnableRobot()/DisableRobot() take effect this late
    std::atomic<bool> swallow_clear{false};       // run ClearError() but never answer
    std::atomic<int> silence_after_clear_ms{-1};  // 30004 goes quiet this long after ClearError()
    std::atomic<int> clear_reply_delay_ms{0};
    std::atomic<int> clear_motion_ms{1000};       // how long the motion clear_starts_motion runs
    std::atomic<int> io_reply_delay_ms{0};        // DI() / GetDO() answered this late
    std::atomic<bool> swallow_error_id{false};    // never answer GetErrorID()
    std::atomic<int> error_id_reply_delay_ms{0};  // GetErrorID() answered this late
    std::atomic<int> corrupt_packets{0};          // send this many packets with a broken structure check
  };

  explicit FakeNova2s(std::uint16_t dashboard_port = 0, std::uint16_t feedback_port = 0);
  ~FakeNova2s();

  std::uint16_t dashboard_port() const {return dashboard_port_;}
  std::uint16_t feedback_port() const {return feedback_port_;}

  void set_q_deg(const std::array<double, 6> & q);
  std::array<double, 6> q_deg() const;
  void set_mode(std::uint64_t mode);   // e.g. 4 (DISABLED); 0 = the fake decides (5 or 7)
  void raise_alarm();                  // ErrorStatus 1, mode 9, the queue dropped
  void clear_alarm();                  // cleared at the pendant
  void move_by_itself(const std::array<double, 6> & target_deg, double t_s);  // a pendant jog
  void set_enabled(bool enabled);      // the pendant's enable switch (mode 5 / 4)
  void set_dragging(bool dragging);    // the drag button on the arm (mode 6 / 5)
  void set_input(int terminal, bool on);
  // What GetErrorID() says while the alarm is raised: the controller's list (the six servos'
  // lists stay empty). Default {22}.
  void set_alarm_ids(const std::vector<int> & ids);
  // GetErrorID()'s text between the braces, whatever the alarm; "" goes back to the above.
  void set_error_id_reply(const std::string & inner);
  bool output(int terminal) const;
  // The tool and the load the packets say (Tool, Tool[6], Load, CenterX/Y/Z), as set at a
  // pendant. Defaults: tool 1 at (1.5, -2.25, 120) mm, rotated (10.5, -20.25, 90) deg;
  // 0.75 kg at (4.5, -5.25, 35) mm (every part different, so a swap shows). A NaN in any of
  // them is sent as it is.
  struct Tool
  {
    std::int8_t index = 1;
    std::array<double, 3> position_mm{1.5, -2.25, 120.0};
    std::array<double, 3> rotation_deg{10.5, -20.25, 90.0};
    double payload_mass_kg = 0.75;
    std::array<double, 3> payload_cog_mm{4.5, -5.25, 35.0};
  };
  void set_tool(const Tool & tool);

  std::vector<std::string> sentences() const;
  std::size_t count(const std::string & name) const;  // sentences starting with name + "("
  bool running() const;
  std::uint64_t robot_mode() const;  // what the next packet will say

  Knobs knobs;

private:
  struct Segment
  {
    std::uint64_t id;
    std::array<double, 6> target;
    double t_s;
  };

  void accept_dashboard();
  void serve_dashboard(int fd);
  void accept_feedback();
  void simulate();
  std::string answer(const std::string & sentence, bool * reply);
  std::uint64_t mode_now() const;  // with mutex_ held

  std::uint16_t dashboard_port_ = 0;
  std::uint16_t feedback_port_ = 0;
  int dashboard_listen_ = -1;
  int feedback_listen_ = -1;
  std::atomic<bool> on_{true};
  std::atomic<int> dashboard_client_{-1};

  mutable std::mutex mutex_;
  std::array<double, 6> q_{};
  std::array<double, 6> qd_{};
  std::array<double, 6> segment_start_{};
  std::chrono::steady_clock::time_point segment_began_;
  std::deque<Segment> queue_;
  bool segment_active_ = false;
  std::uint64_t next_id_ = 100;
  std::uint64_t current_id_ = 0;
  std::uint64_t forced_mode_ = 0;
  bool alarm_ = false;
  bool enabled_ = true;
  std::chrono::steady_clock::time_point enabled_changes_at_{};
  bool enabled_next_ = true;
  bool dragging_ = false;  // BACKDRIVE while enabled
  std::atomic<int> servoj_read_{0};
  std::atomic<std::int64_t> quiet_until_ns_{0};   // steady clock; see Knobs::pause_on_servoj
  std::chrono::steady_clock::time_point silent_from_ = std::chrono::steady_clock::time_point::max();
  std::array<bool, 17> outputs_{};  // 1-based
  std::array<bool, 17> inputs_{};
  std::vector<int> alarm_ids_{22};
  Tool tool_;
  std::string error_id_reply_;
  int servoj_answered_ = 0;
  std::vector<std::string> sentences_;
  std::vector<int> feedback_clients_;
  struct Past
  {
    std::chrono::steady_clock::time_point at;
    std::array<double, 6> q, qd;
  };
  std::deque<Past> past_;

  std::vector<std::thread> threads_;
};

}  // namespace nova2s_driver

#endif  // FAKE_NOVA2S_HPP_
