#include "nova2s_driver/gap_reporter.hpp"

#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <utility>

namespace nova2s_driver
{

std::string describe(const FeedbackGap & gap)
{
  char text[256];
  if (gap.ended) {
    std::snprintf(
      text, sizeof(text),
      "30004 was silent for %.0f ms (the reading thread was away for at least %.0f ms of it; "
      "%.1f packets came at once after it)",
      gap.gap_ms, gap.reader_late_ms, gap.packets_at_once);
  } else {
    std::snprintf(
      text, sizeof(text),
      "30004 had been silent for %.0f ms when its reading ended (the reading thread "
      "was away for at least %.0f ms of it)", gap.gap_ms, gap.reader_late_ms);
  }
  return text;
}

namespace
{
// Writes without blocking, whatever fd's own flags are. As ::write().
ssize_t write_at_once(int fd, const std::string & line)
{
  struct stat st;
  if (::fstat(fd, &st) != 0) {return -1;}
  if (S_ISSOCK(st.st_mode)) {
    return ::send(fd, line.data(), line.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
  }
  // A file does not fill up as a pipe does, and an opening of its own would have its own offset.
  if (S_ISREG(st.st_mode)) {return ::write(fd, line.data(), line.size());}
  // fd's flags are shared with everyone who holds it (the ROS log's stderr): not changed.
  const std::string path = "/proc/self/fd/" + std::to_string(fd);
  const int own = ::open(path.c_str(), O_WRONLY | O_NONBLOCK | O_CLOEXEC | O_NOCTTY);
  if (own < 0) {return -1;}
  const ssize_t written = ::write(own, line.data(), line.size());
  const int error = errno;
  ::close(own);
  errno = error;
  return written;
}
}  // namespace

bool write_line_within(int fd, const std::string & line, int timeout_ms)
{
  if (line.size() > PIPE_BUF) {return false;}
  // A pipe whose reader is gone raises SIGPIPE, which ends the process: held off this thread,
  // and taken back if this write raised it.
  sigset_t pipe_signal;
  sigset_t before;
  sigset_t pending;
  sigemptyset(&pipe_signal);
  sigaddset(&pipe_signal, SIGPIPE);
  sigpending(&pending);
  const bool pending_before = sigismember(&pending, SIGPIPE) == 1;
  if (pthread_sigmask(SIG_BLOCK, &pipe_signal, &before) != 0) {return false;}
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  ssize_t written = -1;
  while (true) {
    written = write_at_once(fd, line);
    if (written >= 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {break;}
    if (std::chrono::steady_clock::now() >= deadline) {break;}
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  if (written < 0 && errno == EPIPE && !pending_before) {
    const timespec now{0, 0};
    sigtimedwait(&pipe_signal, nullptr, &now);
  }
  pthread_sigmask(SIG_SETMASK, &before, nullptr);
  return written == static_cast<ssize_t>(line.size());
}

GapReporter::Say GapReporter::to_stderr(const std::string & name)
{
  return [name](const std::string & text) {
           const double now_s = std::chrono::duration<double>(
             std::chrono::system_clock::now().time_since_epoch()).count();
           char stamp[32];
           std::snprintf(stamp, sizeof(stamp), "%.9f", now_s);
           write_line_within(
             STDERR_FILENO, "[WARN] [" + std::string(stamp) + "] [" + name + "]: " + text + "\n",
             100);
         };
}

GapReporter::~GapReporter()
{
  stop();
}

void GapReporter::start(Say say, std::chrono::milliseconds at_least)
{
  stop();
  if (!say) {return;}
  say_ = std::move(say);
  at_least_ = at_least;
  stopping_ = false;
  waiting_ = 0;
  at_close_.reset();
  thread_ = std::thread([this] {run();});
}

void GapReporter::stop()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_all();
  if (thread_.joinable()) {thread_.join();}
}

void GapReporter::add(const FeedbackGap & gap, std::uint64_t count)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    take(gap, count);
  }
  wake_.notify_all();
}

bool GapReporter::try_add(const FeedbackGap & gap, std::uint64_t count)
{
  {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock) {return false;}
    take(gap, count);
  }
  wake_.notify_all();
  return true;
}

void GapReporter::take(const FeedbackGap & gap, std::uint64_t count)
{
  if (!gap.ended) {
    at_close_ = gap;
    return;
  }
  if (waiting_ == 0 || gap.gap_ms > longest_.gap_ms) {longest_ = gap;}
  waiting_ += count;
}

void GapReporter::run()
{
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    wake_.wait(lock, [this] {return stopping_ || waiting_ > 0 || at_close_;});
    if (waiting_ > 0) {
      std::string text = describe(longest_);
      if (waiting_ > 1) {
        text += "; the longest of " + std::to_string(waiting_) + " silences since the last such line";
      }
      waiting_ = 0;
      lock.unlock();
      say_(text);
      lock.lock();
    }
    if (at_close_) {
      const std::string text = describe(*at_close_);
      at_close_.reset();
      lock.unlock();
      say_(text);
      lock.lock();
    }
    if (stopping_ && waiting_ == 0 && !at_close_) {return;}
    wake_.wait_for(lock, at_least_, [this] {return stopping_;});
  }
}

}  // namespace nova2s_driver
