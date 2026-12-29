// Says how long the 30004 stream was silent, for finding out why a connection is taken for
// lost (2026-12-30). A record only: nothing is judged or stopped by it.
//
// The words are written on a thread of their own: a write can take long (a full pipe), and on
// the reading thread that would itself make packets late. And not through the ROS log: its
// output lock is shared with raise_fault(), so a thread of ordinary priority holding it could
// keep a Stop() waiting (Codex review, 2026-12-30). to_stderr() takes no lock and is bounded.
#ifndef NOVA2S_DRIVER__GAP_REPORTER_HPP_
#define NOVA2S_DRIVER__GAP_REPORTER_HPP_

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace nova2s_driver
{

// Packets come every 8 ms; a silence at least this long is said.
constexpr double kReportGapMs = 30.0;

struct FeedbackGap
{
  double gap_ms = 0.0;        // between two reads that brought bytes, or up to the reading's end
  // How long the reading thread was surely away during it: the sum of what each read took
  // beyond the 20 ms it may wait for bytes. A lower bound (what is hidden in the 20 ms of each
  // read is not seen). Near gap_ms: this machine was late.
  double reader_late_ms = 0.0;
  double packets_at_once = 0.0;  // what was waiting when it ended, in packets (bytes / 1440)
  bool ended = true;          // false: still silent when the reading ended
};

std::string describe(const FeedbackGap & gap);

// Writes `line` whole, or nothing: false if `fd` does not take it within timeout_ms, or its
// reader is gone (no SIGPIPE). Never blocks beyond that, though others write to the same pipe:
// it writes through a non-blocking opening of its own, and leaves fd's flags alone. At most
// PIPE_BUF bytes, so a pipe takes all or none.
bool write_line_within(int fd, const std::string & line, int timeout_ms);

class GapReporter
{
public:
  using Say = std::function<void(const std::string &)>;

  ~GapReporter();
  // `at_least` apart, so a bad line does not flood the log: the gaps in between are said
  // together, as how many and the longest.
  void start(Say say, std::chrono::milliseconds at_least = std::chrono::milliseconds(1000));
  // Says what is left, then ends the thread.
  void stop();
  // `gap`: the longest of `count`.
  void add(const FeedbackGap & gap, std::uint64_t count = 1);
  // The same for the reading thread: never waits. False: not taken, try again later.
  bool try_add(const FeedbackGap & gap, std::uint64_t count = 1);
  // To stderr as "[WARN] [<unix time>] [<name>]: ...", like a ROS log line; a line stderr does
  // not take within 100 ms is dropped.
  static Say to_stderr(const std::string & name);

private:
  void run();
  void take(const FeedbackGap & gap, std::uint64_t count);  // with mutex_ held

  Say say_;
  std::chrono::milliseconds at_least_{1000};
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_ = false;     // mutex_
  std::uint64_t waiting_ = 0;  // mutex_: gaps that ended, not said yet
  FeedbackGap longest_;       // mutex_: of those
  std::optional<FeedbackGap> at_close_;  // mutex_: the one still going on at the end
  std::thread thread_;
};

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__GAP_REPORTER_HPP_
