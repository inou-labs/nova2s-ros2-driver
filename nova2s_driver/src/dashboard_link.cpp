#include "nova2s_driver/dashboard_link.hpp"

#include "nova2s_driver/dashboard.hpp"

#include <algorithm>
#include <chrono>

namespace nova2s_driver
{

// How long "Control Mode Is Not Tcp" must stand with nothing after it to be the whole answer.
constexpr long long kNotTcpQuietMs = 100;


std::string outcome_name(DashboardLink::Outcome outcome)
{
  switch (outcome) {
    case DashboardLink::Outcome::kAnswered: return "answered";
    case DashboardLink::Outcome::kTimedOut: return "no reply in time";
    case DashboardLink::Outcome::kClosed: return "connection closed";
    case DashboardLink::Outcome::kUnreadable: return "unreadable reply";
    case DashboardLink::Outcome::kNotConnected: return "not connected";
  }
  return "?";
}

bool DashboardLink::connect(
  const std::string & host, std::uint16_t port, int timeout_ms, std::string * why)
{
  close();
  return socket_.connect(host, port, timeout_ms, why);
}

void DashboardLink::close()
{
  socket_.close();
  buffer_.clear();
  unanswered_.clear();
  overflowed_ = false;
}

bool DashboardLink::take_in(const std::uint8_t * data, std::size_t n)
{
  if (buffer_.size() + n > kMaxBufferedBytes) {
    buffer_.clear();
    overflowed_ = true;
    return false;
  }
  buffer_.append(reinterpret_cast<const char *>(data), n);
  return true;
}

std::size_t DashboardLink::skip_late_replies()
{
  if (!socket_.is_open()) {return 0;}
  // Bounded in time and in bytes (Codex, on #8): a controller that keeps sending must not keep
  // the port, and the Stop() that may wait for it, held. Whatever is left unread leaves the link
  // out of step, as before.
  const auto deadline = std::chrono::steady_clock::now() + kSkipLateRepliesFor;
  std::size_t taken = 0;
  while (taken < kSkipLateRepliesBytes && std::chrono::steady_clock::now() < deadline) {
    std::uint8_t chunk[2048];
    std::size_t n = 0;
    const std::size_t room = std::min(sizeof(chunk), kSkipLateRepliesBytes - taken);
    if (socket_.receive(chunk, room, &n, 0) != TcpSocket::Io::kOk) {break;}
    taken += n;
    if (!take_in(chunk, n)) {return taken;}
  }
  auto end = buffer_.find(';');
  while (!unanswered_.empty() && end != std::string::npos) {
    auto reply = parse_reply(buffer_.substr(0, end + 1), nullptr);
    if (!reply) {break;}
    auto late = std::find_if(
      unanswered_.begin(), unanswered_.end(),
      [&](const std::string & earlier) {return answers(*reply, earlier);});
    if (late == unanswered_.end()) {break;}
    unanswered_.erase(late);
    buffer_.erase(0, end + 1);
    end = buffer_.find(';');
  }
  return taken;
}

DashboardLink::Result DashboardLink::call(const std::string & command, int timeout_ms)
{
  using clock = std::chrono::steady_clock;
  const auto began = clock::now();
  Result result;
  auto finish = [&](Outcome outcome) {
      result.outcome = outcome;
      result.took_ms =
        std::chrono::duration<double, std::milli>(clock::now() - began).count();
      if (outcome == Outcome::kTimedOut || outcome == Outcome::kUnreadable) {
        unanswered_.push_back(command);
      }
      return result;
    };

  if (!socket_.is_open()) {return finish(Outcome::kNotConnected);}
  // Once out of step, only a stop goes out on this link.
  if (poisoned() && command != "Stop()") {
    result.said = "the link is out of step after an unanswered command";
    result.outcome = Outcome::kNotConnected;
    return result;
  }

  const auto sent = socket_.send_all(command + "\n", timeout_ms);
  if (sent != TcpSocket::Io::kOk) {
    // Perhaps PART of the sentence went out. Anything written after it, Stop() included,
    // would be glued onto that half line and read as another command; the connection is
    // closed so nothing is (Codex, on #3).
    result.said = buffer_;
    socket_.close();
    return finish(sent == TcpSocket::Io::kTimedOut ? Outcome::kTimedOut : Outcome::kClosed);
  }

  const auto deadline = began + std::chrono::milliseconds(timeout_ms);
  while (true) {
    auto end = buffer_.find(';');
    while (end != std::string::npos) {
      std::string frame = buffer_.substr(0, end + 1);
      buffer_.erase(0, end + 1);
      result.said = frame;
      std::string why;
      auto reply = parse_reply(frame, &why);
      if (!reply) {return finish(Outcome::kUnreadable);}
      if (answers(*reply, command)) {
        result.reply = *reply;
        return finish(Outcome::kAnswered);
      }
      auto late = std::find_if(
        unanswered_.begin(), unanswered_.end(),
        [&](const std::string & earlier) {return answers(*reply, earlier);});
      if (late == unanswered_.end()) {return finish(Outcome::kUnreadable);}
      unanswered_.erase(late);  // the late reply to an earlier command: skipped, not used
      end = buffer_.find(';');
    }
    // A controller out of TCP/IP mode says so without the ';' that ends a reply. Once that
    // whole sentence is here nothing else is coming: said at once (unreadable, so the link is
    // out of step as after a lost reply) rather than after the whole timeout (Codex on #11).
    // Only once nothing more follows for a moment: a sentence that merely BEGINS so, split
    // across two reads, is something else (Codex on #11, round 2).
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
      deadline - clock::now()).count();
    const bool so_far_not_tcp = says_not_tcp(buffer_);
    if (left <= 0) {
      result.said = buffer_;
      return finish(Outcome::kTimedOut);
    }
    std::uint8_t chunk[2048];
    std::size_t n = 0;
    const int wait_ms = so_far_not_tcp ?
      static_cast<int>(std::min<long long>(left, kNotTcpQuietMs)) : static_cast<int>(left);
    auto io = socket_.receive(chunk, sizeof(chunk), &n, wait_ms);
    if (io == TcpSocket::Io::kTimedOut) {
      if (so_far_not_tcp) {
        result.said = buffer_;
        return finish(Outcome::kUnreadable);
      }
      continue;
    }
    if (io != TcpSocket::Io::kOk) {
      result.said = buffer_;
      socket_.close();
      return finish(Outcome::kClosed);
    }
    if (!take_in(chunk, n)) {
      result.said = "more than " + std::to_string(kMaxBufferedBytes) + " bytes and no reply";
      return finish(Outcome::kUnreadable);
    }
  }
}

}  // namespace nova2s_driver
