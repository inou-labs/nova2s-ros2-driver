// Reads port 30004 on its own thread and keeps the latest whole packet.
//
// It sends nothing. A lost stream is not reconnected while the hardware is active: the
// packet simply gets old, and read() reports ERROR once it is older than stale_after_ms.
#ifndef NOVA2S_DRIVER__FEEDBACK_READER_HPP_
#define NOVA2S_DRIVER__FEEDBACK_READER_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "nova2s_driver/feedback.hpp"
#include "nova2s_driver/gap_reporter.hpp"
#include "nova2s_driver/realtime.hpp"
#include "nova2s_driver/tcp_socket.hpp"

namespace nova2s_driver
{

struct FeedbackSample
{
  Feedback feedback;
  std::chrono::steady_clock::time_point received_at;
  // FeedbackReader::alarm_generation() as of this packet.
  std::uint64_t alarm_generation = 0;
  // Which latest() this is: one more for every packet that became latest() (packets()). Two
  // samples with the same number are the same packet.
  std::uint64_t seq = 0;
};

class FeedbackReader
{
public:
  ~FeedbackReader();

  // A read that returns more than held_up_after_ms after the one before means this thread was
  // held up; what it then reads is history only, never latest(). Give it stale_after_ms.
  // `say_gap` is told, on a thread of its own, of every silence of kReportGapMs or more.
  // `realtime_priority`: the reading thread's SCHED_FIFO priority (realtime.hpp); 0 leaves it
  // ordinary. Refused, it reads all the same: realtime_error() says so.
  bool start(const std::string & host, std::uint16_t port, int connect_timeout_ms,
    std::string * why, int held_up_after_ms = 100, GapReporter::Say say_gap = {},
    int realtime_priority = 0);
  void stop();

  // The newest packet, or nullopt if none has come yet.
  std::optional<FeedbackSample> latest() const;
  // Waits until a packet newer than `after` arrives, up to timeout_ms.
  std::optional<FeedbackSample> wait_newer(
    std::chrono::steady_clock::time_point after, int timeout_ms) const;

  // Watching every packet from a moment on, not only the newest: whether ANY showed the arm
  // moving, and the longest silence. A motion that starts and ends between two looks at
  // latest() is still seen (Codex, on #2). `at_rest_below_deg_s` as Nova2sDashboard's.
  struct SinceMark
  {
    bool moved = false;            // RunningStatus non-zero, or a joint at or above the threshold
    double longest_gap_ms = 0.0;   // from the mark to the first packet, between packets, to now
    std::uint64_t packets = 0;
    std::optional<Feedback> last;
    std::chrono::steady_clock::time_point last_at{};  // when `last` arrived
    // The reading thread has counted everything it read before this moment.
    std::chrono::steady_clock::time_point counted_before{};
  };
  void mark(double at_rest_below_deg_s);
  // Packets read after `end` no longer count, and the silence is measured up to it.
  void end_window_at(std::chrono::steady_clock::time_point end);
  SinceMark since_mark() const;

  // Counts alarms as the reading thread sees EVERY packet, not only the newest: one more each
  // time a packet shows an alarm (ErrorStatus, or RobotMode ERROR) after one that did not, or
  // after an undecodable packet or bytes thrown away as no packet, or a silence longer than
  // held_up_after_ms, or none since start(). An alarm cleared and another raised between two looks at latest() is two.
  std::uint64_t alarm_generation() const;

  bool connected() const {return connected_.load();}
  // The errno the last start()'s realtime_priority was refused with, else 0. For start()'s caller.
  int realtime_error() const {return realtime_error_;}
  std::string last_problem() const;
  std::uint64_t packets() const {return packets_.load();}

private:
  void run();

  // Of the silence going on: when bytes last came, and how long the reading thread was away
  // since. The reading thread's own.
  struct Silence
  {
    std::chrono::steady_clock::time_point since{};
    double reader_late_ms = 0.0;  // the sum of what is known of it
  };
  Silence silence_;
  std::optional<FeedbackGap> unsaid_gap_;  // the longest the reporter has not taken yet
  std::uint64_t unsaid_gaps_ = 0;          // of how many
  GapReporter gaps_;
  TcpSocket socket_;
  std::thread thread_;
  int realtime_error_ = 0;
  std::chrono::milliseconds held_up_after_{100};
  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::atomic<std::uint64_t> packets_{0};
  mutable InheritingMutex mutex_;  // read() of the hardware takes it too
  std::optional<FeedbackSample> latest_;
  bool marking_ = false;
  double mark_threshold_deg_s_ = 0.0;
  std::chrono::steady_clock::time_point last_arrival_{};
  std::chrono::steady_clock::time_point window_start_{};  // the mark: packets read before it do not count
  std::chrono::steady_clock::time_point window_end_ = std::chrono::steady_clock::time_point::max();
  SinceMark since_mark_;
  std::string problem_;
  std::uint64_t alarm_generation_ = 0;  // mutex_
  bool alarm_seen_ = false;             // mutex_: the last packet, read in time, showed an alarm
  std::chrono::steady_clock::time_point alarm_seen_at_{};  // mutex_: when that packet was read
};

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__FEEDBACK_READER_HPP_
