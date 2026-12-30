#include "nova2s_driver/feedback_reader.hpp"

#include <algorithm>
#include <cmath>
#include <future>
#include <optional>
#include <utility>

#include "nova2s_driver/realtime.hpp"

namespace nova2s_driver
{

FeedbackReader::~FeedbackReader() {stop();}

bool FeedbackReader::start(
  const std::string & host, std::uint16_t port, int connect_timeout_ms, std::string * why,
  int held_up_after_ms, GapReporter::Say say_gap, int realtime_priority)
{
  stop();
  held_up_after_ = std::chrono::milliseconds(held_up_after_ms);
  {
    // Nothing from a previous connection may answer for this one: a packet kept from before
    // would pass the RobotType check for whatever is on the end now (Codex, on #3).
    std::lock_guard<InheritingMutex> lock(mutex_);
    latest_.reset();
    problem_.clear();
    alarm_seen_ = false;  // nothing is known of the alarm before this connection
  }
  if (!socket_.connect(host, port, connect_timeout_ms, why)) {return false;}
  connected_ = true;
  running_ = true;
  gaps_.start(std::move(say_gap));
  std::promise<int> realtime;
  auto realtime_error = realtime.get_future();
  thread_ = std::thread([this, realtime_priority, realtime = std::move(realtime)]() mutable {
        realtime.set_value(
          realtime_priority > 0 ? make_this_thread_realtime(realtime_priority) : 0);
        run();
        if (unsaid_gap_) {gaps_.add(*unsaid_gap_, unsaid_gaps_);}
        // Still silent at the end: a stream that never came back is said too.
        const double silent_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - silence_.since).count();
        if (silent_ms >= kReportGapMs) {
          gaps_.add(FeedbackGap{silent_ms, silence_.reader_late_ms, 0.0, false});
        }
      });
  realtime_error_ = realtime_error.get();
  return true;
}

void FeedbackReader::stop()
{
  running_ = false;
  if (thread_.joinable()) {thread_.join();}
  gaps_.stop();
  socket_.close();
  connected_ = false;
}

std::optional<FeedbackSample> FeedbackReader::latest() const
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  return latest_;
}

std::optional<FeedbackSample> FeedbackReader::wait_newer(
  std::chrono::steady_clock::time_point after, int timeout_ms) const
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  while (std::chrono::steady_clock::now() < deadline) {
    auto sample = latest();
    if (sample && sample->received_at > after) {return sample;}
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return std::nullopt;
}

std::uint64_t FeedbackReader::alarm_generation() const
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  return alarm_generation_;
}

std::string FeedbackReader::last_problem() const
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  return problem_;
}

void FeedbackReader::run()
{
  std::vector<std::uint8_t> buffer;
  buffer.reserve(4 * kFeedbackBytes);
  std::uint8_t chunk[4096];
  // When the last read returned. A read that returns much later than that means this thread
  // was held up (scheduling, a busy machine): what it then reads is a backlog, and even its
  // newest packet may be old, e.g. the arm at rest before a motion after which the stream
  // stopped. Such a batch is history only, never latest(); the next read on time is (Codex,
  // on #2 and #3 together, rounds 2 and 3). The bound is stale_after_ms, the freshness the
  // callers ask for.
  auto last_returned = std::chrono::steady_clock::now();
  // When the first byte still in `buffer` arrived. A packet whose beginning came more than
  // held_up_after_ before its end is old by the time it is whole: history only, never latest()
  // nor the watch's `last` (Codex, on #2 and #3 together, round 4).
  auto partial_since = last_returned;
  bool held_up = false;
  silence_ = Silence{last_returned, 0.0};
  unsaid_gap_.reset();
  unsaid_gaps_ = 0;
  bool any_bytes = false;  // the wait for the first packet is no gap
  constexpr int kReadWaitMs = 20;
  // Bytes that never stop coming must not keep this thread running: it is above the one that sends
  // ServoJ and Stop() (realtime.hpp), which would not run on this CPU (Codex review, 2026-12-30).
  // After this long without a wait the drain is cut, and the thread sleeps.
  constexpr auto kRunAtMost = std::chrono::milliseconds(4);
  constexpr auto kRest = std::chrono::milliseconds(1);
  auto running_since = last_returned;  // when it last waited
  while (running_) {
    {
      // All read so far is counted: whatever comes next is read from now on.
      std::lock_guard<InheritingMutex> lock(mutex_);
      since_mark_.counted_before = std::chrono::steady_clock::now();
    }
    std::size_t n = 0;
    // Short, so stop() is never kept waiting; staleness is judged by the reader of latest().
    const auto asked = std::chrono::steady_clock::now();
    auto io = socket_.receive(chunk, sizeof(chunk), &n, kReadWaitMs);
    const auto returned = std::chrono::steady_clock::now();
    if (returned - asked >= kRest) {running_since = returned;}
    // Kept across reads that time out: the batch read next is still the backlog (Codex, on #2
    // and #3 together, round 5).
    held_up = held_up || returned - last_returned > held_up_after_;
    silence_.reader_late_ms += std::max(
      0.0,
      std::chrono::duration<double, std::milli>(returned - last_returned).count() - kReadWaitMs);
    last_returned = returned;
    if (io == TcpSocket::Io::kTimedOut) {continue;}
    if (io != TcpSocket::Io::kOk) {
      std::lock_guard<InheritingMutex> lock(mutex_);
      problem_ = io == TcpSocket::Io::kClosed ?
        "the controller closed the feedback connection (30004)" :
        "reading the feedback connection (30004) failed";
      connected_ = false;
      return;
    }
    // Packets are counted chunk by chunk, each stamped when the read that completed it
    // returned: a backlog read after a stall keeps its gap (Codex, on #2, round 10).
    std::optional<Feedback> newest;
    std::chrono::steady_clock::time_point newest_at{};  // when the read that completed it returned
    std::uint64_t newest_generation = 0;
    std::string why;
    std::size_t just_read = 0;
    auto consume = [&](std::chrono::steady_clock::time_point arrived) {
        if (buffer.size() == just_read) {partial_since = arrived;}
        while (true) {
          auto start = find_feedback(buffer.data(), buffer.size());
          // Bytes thrown away are a packet not read: whatever it said of the alarm is unknown,
          // so the next alarm is a new one (Codex, on #8, round 2).
          // A new generation at once, not only at the next alarm: whatever was read for the
          // alarm before is no longer said for it (Codex, on #8, round 5).
          auto discarded = [&] {
              std::lock_guard<InheritingMutex> lock(mutex_);
              alarm_seen_ = false;
              ++alarm_generation_;
            };
          if (start < 0) {
            // Keep a tail that may be the beginning of a packet.
            if (buffer.size() > kFeedbackBytes) {
              buffer.erase(
                buffer.begin(), buffer.end() - static_cast<std::ptrdiff_t>(kFeedbackBytes));
              discarded();
            }
            return;
          }
          if (start > 0) {discarded();}
          auto decoded = decode_feedback(buffer.data() + start, buffer.size() - start, &why);
          buffer.erase(
            buffer.begin(), buffer.begin() + start + static_cast<std::ptrdiff_t>(kFeedbackBytes));
          // Old: its read was held up, or it was long in coming. Seen for motion only; it is
          // no present state and ends no silence (Codex, on #2 and #3 together, round 6).
          const bool spread_out = held_up || arrived - partial_since > held_up_after_;
          // What is left came in this read, after the packet's end.
          partial_since = arrived;
          std::lock_guard<InheritingMutex> lock(mutex_);
          if (!decoded) {
            problem_ = why;
            alarm_seen_ = false;  // a packet whose alarm is unknown ends what is known
            ++alarm_generation_;
            continue;
          }
          {
            // Every packet, the old included: an alarm that comes after a packet without one,
            // or after a silence, is a new one (Codex, on #8).
            const bool alarming = decoded->error_status != 0 ||
              decoded->robot_mode == static_cast<std::uint64_t>(RobotMode::kError);
            const bool after_silence = arrived - alarm_seen_at_ > held_up_after_;
            if (alarming && (!alarm_seen_ || after_silence)) {++alarm_generation_;}
            alarm_seen_ = alarming;
            alarm_seen_at_ = arrived;
          }
          if (!spread_out) {
            newest = decoded;
            newest_at = arrived;
            newest_generation = alarm_generation_;
          }
          // Content, count, time and gap together, and only packets read within the window.
          // Read before the mark (and handled after it, this thread having paused) is no part
          // of the watch (Codex, on #2 to #4 together, round 9).
          if (marking_ && arrived >= window_start_ && arrived <= window_end_) {
            bool moving = decoded->running_status != 0;
            for (double v : decoded->qd_actual_deg_s) {
              if (!(std::fabs(v) < mark_threshold_deg_s_)) {moving = true;}
            }
            since_mark_.moved = since_mark_.moved || moving;
            if (!spread_out) {
              ++since_mark_.packets;
              since_mark_.last = *decoded;
              since_mark_.last_at = arrived;
            }
            since_mark_.longest_gap_ms = std::max(
              since_mark_.longest_gap_ms,
              std::chrono::duration<double, std::milli>(arrived - last_arrival_).count());
            // An old packet does not end a silence.
            if (!spread_out) {last_arrival_ = arrived;}
          }
        }
      };
    // The silence bytes ended, first read or drain (a pause in the middle of a drain is one
    // too); said once the batch is read, with how much came at once.
    std::size_t at_once = 0;
    std::optional<FeedbackGap> gap;
    auto end_gap = [&] {
        if (!gap) {return;}
        gap->packets_at_once = static_cast<double>(at_once) / static_cast<double>(kFeedbackBytes);
        if (!unsaid_gap_ || gap->gap_ms > unsaid_gap_->gap_ms) {unsaid_gap_ = gap;}
        ++unsaid_gaps_;
        gap.reset();
      };
    auto bytes_came = [&](std::chrono::steady_clock::time_point at, std::size_t bytes) {
        const double silent_ms =
          std::chrono::duration<double, std::milli>(at - silence_.since).count();
        if (any_bytes && silent_ms >= kReportGapMs) {
          end_gap();
          at_once = 0;
          gap = FeedbackGap{silent_ms, silence_.reader_late_ms, 0.0, true};
        }
        at_once += bytes;
        any_bytes = true;
        silence_ = Silence{at, 0.0};
      };
    bytes_came(returned, n);
    just_read = n;
    buffer.insert(buffer.end(), chunk, chunk + n);
    // Stamped when its read returned, not when it is looked at: a pause in between makes a
    // packet older, never newer (Codex, on #2 and #3 together, round 7).
    consume(returned);
    // DRAIN what is already waiting before believing anything. After this thread was late
    // (scheduling, a busy machine) the socket holds a backlog, and its oldest packets would
    // otherwise be stamped "now" and read as the arm's present state (Codex, on #3).
    // Only the newest whole packet becomes latest(); anything older is history.
    bool cut = false;
    while (running_) {
      cut = std::chrono::steady_clock::now() - running_since > kRunAtMost;
      if (cut) {break;}
      std::size_t more = 0;
      auto drained = socket_.receive(chunk, sizeof(chunk), &more, 0);
      const auto drained_at = std::chrono::steady_clock::now();
      if (drained != TcpSocket::Io::kOk) {break;}
      // Held up between two reads of the drain too: the rest of the batch is history (Codex,
      // on #2 and #3 together, round 8).
      held_up = held_up || drained_at - last_returned > held_up_after_;
      // It does not wait, so all of the time since the last read is this thread's.
      silence_.reader_late_ms +=
        std::chrono::duration<double, std::milli>(drained_at - last_returned).count();
      last_returned = drained_at;
      bytes_came(drained_at, more);
      just_read = more;
      buffer.insert(buffer.end(), chunk, chunk + more);
      consume(drained_at);
    }
    end_gap();
    last_returned = std::chrono::steady_clock::now();
    // A pause since those bytes is this thread's, too.
    silence_.reader_late_ms =
      std::chrono::duration<double, std::milli>(last_returned - silence_.since).count();
    // Cut, there may be newer ones unread: what was read is no present state.
    const bool history_only = held_up || cut;
    // And so is the rest, until a drain has reached the end (Codex review, 2026-12-30).
    held_up = cut;
    if (newest && !history_only) {
      std::lock_guard<InheritingMutex> lock(mutex_);
      // Stamped when its read returned, not now: a pause between that and here makes it older,
      // never newer (Codex, on #2 and #3 together, round 6).
      latest_ = FeedbackSample{*newest, newest_at, newest_generation, ++packets_};
    }
    // After last_returned: a pause in here counts as being held up, so what piles up meanwhile
    // does not pass for new (Codex review, 2026-12-30). It never waits for the reporter; not
    // taken, it is offered again after the next read.
    if (unsaid_gap_ && gaps_.try_add(*unsaid_gap_, unsaid_gaps_)) {
      unsaid_gap_.reset();
      unsaid_gaps_ = 0;
    }
    if (std::chrono::steady_clock::now() - running_since > kRunAtMost) {
      std::this_thread::sleep_for(kRest);
      running_since = std::chrono::steady_clock::now();
    }
  }
}

void FeedbackReader::mark(double at_rest_below_deg_s)
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  marking_ = true;
  window_start_ = std::chrono::steady_clock::now();
  mark_threshold_deg_s_ = at_rest_below_deg_s;
  last_arrival_ = std::chrono::steady_clock::now();
  window_end_ = std::chrono::steady_clock::time_point::max();
  const auto counted = since_mark_.counted_before;
  since_mark_ = SinceMark{};
  since_mark_.counted_before = counted;
}

void FeedbackReader::end_window_at(std::chrono::steady_clock::time_point end)
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  window_end_ = end;
}

FeedbackReader::SinceMark FeedbackReader::since_mark() const
{
  std::lock_guard<InheritingMutex> lock(mutex_);
  SinceMark out = since_mark_;
  out.longest_gap_ms = std::max(
    out.longest_gap_ms,
    std::chrono::duration<double, std::milli>(
      std::min(std::chrono::steady_clock::now(), window_end_) - last_arrival_).count());
  return out;
}

}  // namespace nova2s_driver
