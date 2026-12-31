#include "fake_nova2s.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "nova2s_driver/dashboard.hpp"
#include "nova2s_driver/feedback.hpp"

namespace nova2s_driver
{

namespace
{
int listen_on(std::uint16_t port, std::uint16_t * bound)
{
  int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  int one = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (::bind(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0 || ::listen(fd, 8) != 0) {
    ::close(fd);
    throw std::runtime_error("fake Nova 2s: cannot listen on 127.0.0.1:" + std::to_string(port));
  }
  socklen_t length = sizeof(a);
  ::getsockname(fd, reinterpret_cast<sockaddr *>(&a), &length);
  *bound = ntohs(a.sin_port);
  return fd;
}

int accept_within(int listen_fd, int timeout_ms)
{
  pollfd p{listen_fd, POLLIN, 0};
  if (::poll(&p, 1, timeout_ms) <= 0) {return -1;}
  return ::accept4(listen_fd, nullptr, nullptr, SOCK_CLOEXEC);
}

void send_text(int fd, const std::string & text)
{
  ::send(fd, text.data(), text.size(), MSG_NOSIGNAL);
}
}  // namespace

FakeNova2s::FakeNova2s(std::uint16_t dashboard_port, std::uint16_t feedback_port)
{
  dashboard_listen_ = listen_on(dashboard_port, &dashboard_port_);
  feedback_listen_ = listen_on(feedback_port, &feedback_port_);
  threads_.emplace_back([this] {accept_dashboard();});
  threads_.emplace_back([this] {accept_feedback();});
  threads_.emplace_back([this] {simulate();});
}

FakeNova2s::~FakeNova2s()
{
  on_ = false;
  for (auto & t : threads_) {t.join();}
  ::close(dashboard_listen_);
  ::close(feedback_listen_);
  for (int fd : feedback_clients_) {::close(fd);}
}

void FakeNova2s::set_q_deg(const std::array<double, 6> & q)
{
  std::lock_guard<std::mutex> lock(mutex_);
  q_ = q;
}

std::array<double, 6> FakeNova2s::q_deg() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return q_;
}

void FakeNova2s::set_mode(std::uint64_t mode)
{
  std::lock_guard<std::mutex> lock(mutex_);
  forced_mode_ = mode;
}

void FakeNova2s::raise_alarm()
{
  std::lock_guard<std::mutex> lock(mutex_);
  alarm_ = true;
  queue_.clear();
  segment_active_ = false;
  qd_.fill(0.0);
}

void FakeNova2s::clear_alarm()
{
  std::lock_guard<std::mutex> lock(mutex_);
  alarm_ = false;
}

void FakeNova2s::move_by_itself(const std::array<double, 6> & target, double t_s)
{
  std::lock_guard<std::mutex> lock(mutex_);
  queue_.push_back(Segment{next_id_++, target, t_s});
}

void FakeNova2s::set_enabled(bool enabled)
{
  std::lock_guard<std::mutex> lock(mutex_);
  enabled_ = enabled;
  enabled_next_ = enabled;
}

void FakeNova2s::set_dragging(bool dragging)
{
  std::lock_guard<std::mutex> lock(mutex_);
  dragging_ = dragging;
}

void FakeNova2s::set_input(int terminal, bool on)
{
  std::lock_guard<std::mutex> lock(mutex_);
  inputs_.at(static_cast<std::size_t>(terminal)) = on;
}

void FakeNova2s::set_alarm_ids(const std::vector<int> & ids)
{
  std::lock_guard<std::mutex> lock(mutex_);
  alarm_ids_ = ids;
}

void FakeNova2s::set_tool(const Tool & tool)
{
  std::lock_guard<std::mutex> lock(mutex_);
  tool_ = tool;
}

void FakeNova2s::set_error_id_reply(const std::string & inner)
{
  std::lock_guard<std::mutex> lock(mutex_);
  error_id_reply_ = inner;
}

bool FakeNova2s::output(int terminal) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return outputs_.at(static_cast<std::size_t>(terminal));
}

std::vector<std::string> FakeNova2s::sentences() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return sentences_;
}

std::size_t FakeNova2s::count(const std::string & name) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return static_cast<std::size_t>(std::count_if(
           sentences_.begin(), sentences_.end(),
           [&](const std::string & s) {return s.rfind(name + "(", 0) == 0;}));
}

bool FakeNova2s::running() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return segment_active_ || !queue_.empty();
}

void FakeNova2s::accept_dashboard()
{
  std::vector<std::thread> clients;
  while (on_) {
    int fd = accept_within(dashboard_listen_, 20);
    if (fd < 0) {continue;}
    if (dashboard_client_.load() >= 0) {
      // What the real controller does to a second client (seen on 2026-09-13).
      send_text(fd, "Connection refused, IP:Port has been occupied\t");
      ::close(fd);
      continue;
    }
    dashboard_client_ = fd;
    clients.emplace_back([this, fd] {serve_dashboard(fd);});
  }
  for (auto & t : clients) {t.join();}
}

void FakeNova2s::serve_dashboard(int fd)
{
  std::string buffer;
  char chunk[1024];
  while (on_) {
    pollfd p{fd, POLLIN, 0};
    if (::poll(&p, 1, 20) <= 0) {continue;}
    ssize_t n = ::recv(fd, chunk, sizeof(chunk), 0);
    if (n <= 0) {break;}
    buffer.append(chunk, static_cast<std::size_t>(n));
    std::size_t end;
    while ((end = buffer.find('\n')) != std::string::npos) {
      std::string sentence = buffer.substr(0, end);
      buffer.erase(0, end + 1);
      if (!sentence.empty() && sentence.back() == '\r') {sentence.pop_back();}
      bool reply = true;
      int delay_ms = 0;
      if (sentence.rfind("ServoJ(", 0) == 0) {
        delay_ms = knobs.servoj_reply_delay_ms;
        if (++servoj_read_ == knobs.pause_on_servoj) {
          delay_ms = knobs.pause_reply_ms;
          quiet_until_ns_ = (std::chrono::steady_clock::now().time_since_epoch() +
            std::chrono::milliseconds(knobs.pause_feedback_ms)).count();
          ++knobs.pauses;
        }
      }
      if (sentence == "Stop()") {delay_ms = knobs.stop_reply_delay_ms;}
      if (sentence == "ClearError()") {delay_ms = knobs.clear_reply_delay_ms;}
      if (sentence == "GetErrorID()") {delay_ms = knobs.error_id_reply_delay_ms;}
      if (sentence.rfind("DI(", 0) == 0 || sentence.rfind("GetDO(", 0) == 0) {
        delay_ms = knobs.io_reply_delay_ms;
      }
      std::string text = answer(sentence, &reply);
      if (!reply) {continue;}
      if (delay_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
      }
      if (knobs.not_tcp_said_in_two && text == "Control Mode Is Not Tcp") {
        send_text(fd, text);
        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        send_text(fd, ", operation prohibited");
        continue;
      }
      send_text(fd, text);
    }
  }
  ::close(fd);
  dashboard_client_ = -1;
}

std::string FakeNova2s::answer(const std::string & sentence, bool * reply)
{
  std::lock_guard<std::mutex> lock(mutex_);
  sentences_.push_back(sentence);
  if (sentence == "RequestControl()") {
    if (knobs.request_control_error_id != 0) {
      return std::to_string(knobs.request_control_error_id.load()) + ",{},RequestControl();";
    }
    if (!knobs.request_control_does_nothing) {knobs.not_tcp_mode = false;}
    if (knobs.swallow_request_control) {
      *reply = false;
      return "";
    }
    if (knobs.request_control_says_occupied_after) {return "Mode change: port occupied by TCP";}
    return "0,{},RequestControl();";
  }
  if (sentence == "RobotMode()" && knobs.robot_mode_garbled) {return "Something Else Entirely";}
  if (knobs.not_tcp_mode) {return "Control Mode Is Not Tcp";}
  if (sentence == "RobotMode()" && knobs.robot_mode_empty) {return "0,{},RobotMode();";}
  if (sentence == "StartDrag()" || sentence == "StopDrag()") {
    if (knobs.drag_error_id != 0) {
      return std::to_string(knobs.drag_error_id.load()) + ",{}," + sentence + ";";
    }
    if (!knobs.drag_does_nothing) {dragging_ = sentence == "StartDrag()";}
    if (knobs.swallow_drag) {
      *reply = false;
      return "";
    }
    return "0,{}," + sentence + ";";
  }
  if (sentence == "RobotMode()") {
    std::uint64_t mode = mode_now();
    return "0,{" + std::to_string(mode) + "},RobotMode();";
  }
  if (sentence == "Stop()") {
    if (knobs.stop_error_id != 0) {
      return std::to_string(knobs.stop_error_id.load()) + ",{},Stop();";
    }
    queue_.clear();
    segment_active_ = false;
    qd_.fill(0.0);
    return "0,{},Stop();";
  }
  if (sentence == "EnableRobot()" || sentence == "DisableRobot()") {
    const bool on = sentence == "EnableRobot()";
    if (knobs.power_error_id != 0) {
      return std::to_string(knobs.power_error_id.load()) + ",{}," + sentence + ";";
    }
    enabled_next_ = on;
    dragging_ = false;
    enabled_changes_at_ = std::chrono::steady_clock::now() +
      std::chrono::milliseconds(knobs.mode_change_delay_ms.load());
    if (knobs.mode_change_delay_ms == 0) {enabled_ = on;}
    if (knobs.swallow_power) {
      *reply = false;
      return "";
    }
    return "0,{}," + sentence + ";";
  }
  if (sentence == "ClearError()") {
    if (!knobs.clear_leaves_alarm) {alarm_ = false;}
    if (knobs.clear_starts_motion) {
      auto target = q_;
      target[0] += 5.0;
      queue_.push_back(Segment{next_id_++, target, knobs.clear_motion_ms / 1000.0});
    }
    if (knobs.silence_after_clear_ms >= 0) {
      silent_from_ = std::chrono::steady_clock::now() +
        std::chrono::milliseconds(knobs.silence_after_clear_ms.load());
    }
    if (knobs.swallow_clear) {
      *reply = false;
      return "";
    }
    return "0,{},ClearError();";
  }
  if (sentence == "GetErrorID()") {
    if (knobs.swallow_error_id) {
      *reply = false;
      return "";
    }
    // As V4 answers: the controller's list, then one list for each of the six servos.
    std::string inner = error_id_reply_;
    if (inner.empty()) {
      inner = "[[";
      if (alarm_) {
        for (std::size_t i = 0; i < alarm_ids_.size(); ++i) {
          inner += (i ? "," : "") + std::to_string(alarm_ids_[i]);
        }
      }
      inner += "],[],[],[],[],[],[]]";
    }
    return "0,{" + inner + "},GetErrorID();";
  }
  auto terminal_of = [&](const std::string & s, std::size_t at) -> int {
      auto n = parse_number(s.substr(at, s.find_first_of(",)", at) - at));
      return n ? static_cast<int>(*n) : -1;
    };
  if (sentence.rfind("DOInstant(", 0) == 0) {
    int t = terminal_of(sentence, 10);
    auto comma = sentence.find(',');
    int v = terminal_of(sentence, comma + 1);
    if (t < 1 || t > 16 || (v != 0 && v != 1)) {return "-6,{}," + sentence + ";";}
    outputs_[static_cast<std::size_t>(t)] = v == 1;
    return "0,{}," + sentence + ";";
  }
  if (sentence.rfind("GetDO(", 0) == 0) {
    int t = terminal_of(sentence, 6);
    if (t < 1 || t > 16) {return "-6,{}," + sentence + ";";}
    bool v = outputs_[static_cast<std::size_t>(t)] != knobs.do_readback_wrong.load();
    return std::string("0,{") + (v ? "1" : "0") + "}," + sentence + ";";
  }
  if (sentence.rfind("DI(", 0) == 0) {
    int t = terminal_of(sentence, 3);
    if (t < 1 || t > 16) {return "-6,{}," + sentence + ";";}
    return std::string("0,{") + (inputs_[static_cast<std::size_t>(t)] ? "1" : "0") + "}," +
           sentence + ";";
  }
  if (sentence.rfind("ServoJ(", 0) == 0) {
    if (!enabled_) {return "-1,{}," + sentence + ";";}
    if (knobs.servoj_error_id != 0) {
      return std::to_string(knobs.servoj_error_id.load()) + ",{}," + sentence + ";";
    }
    if (alarm_) {return "-2,{}," + sentence + ";";}
    auto open = sentence.find('(');
    auto close = sentence.rfind(')');
    std::string inner = sentence.substr(open + 1, close - open - 1);
    std::array<double, 6> target{};
    double t_s = 0.1;
    std::size_t start = 0;
    for (int i = 0; i < 9; ++i) {
      auto comma = inner.find(',', start);
      std::string arg = inner.substr(start, comma - start);
      auto eq = arg.find('=');
      if (i < 6) {
        target[i] = parse_number(arg).value_or(NAN);
      } else if (eq != std::string::npos && arg.substr(0, eq) == "t") {
        t_s = parse_number(arg.substr(eq + 1)).value_or(0.1);
      }
      if (comma == std::string::npos) {break;}
      start = comma + 1;
    }
    std::uint64_t id = next_id_++;
    queue_.push_back(Segment{id, target, t_s + knobs.servoj_runs_longer_ms / 1000.0});
    const int swallow_after = knobs.swallow_servoj_after;
    if (swallow_after >= 0 && servoj_answered_ >= swallow_after) {
      *reply = false;  // it runs, and nobody is told
      return "";
    }
    ++servoj_answered_;
    return "0,{" + std::to_string(id) + "}," + sentence + ";";
  }
  return "-10000,{}," + sentence + ";";
}

void FakeNova2s::accept_feedback()
{
  auto next = std::chrono::steady_clock::now();
  std::uint8_t packet[kFeedbackBytes];
  while (on_) {
    int fd = accept_within(feedback_listen_, 0);
    if (fd >= 0) {
      std::lock_guard<std::mutex> lock(mutex_);
      feedback_clients_.push_back(fd);
    }
    next += std::chrono::milliseconds(8);
    std::this_thread::sleep_until(next);
    if (knobs.feedback_paused) {continue;}
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::chrono::steady_clock::now() >= silent_from_) {continue;}
      if (std::chrono::steady_clock::now().time_since_epoch().count() < quiet_until_ns_) {
        continue;
      }
    }
    Feedback f;
    std::vector<int> clients;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const bool moving = segment_active_ || !queue_.empty();
      f.robot_mode = mode_now();
      f.enable_status = enabled_ ? 1 : 0;
      f.safety_state = static_cast<std::uint8_t>(knobs.safety_state.load());
      f.q_actual_deg = q_;
      f.qd_actual_deg_s = qd_;
      const auto now = std::chrono::steady_clock::now();
      past_.push_back(Past{now, q_, qd_});
      const auto lag = std::chrono::milliseconds(knobs.feedback_lag_ms.load());
      while (past_.size() > 1 && past_[1].at <= now - lag) {past_.pop_front();}
      if (lag.count() > 0) {
        f.q_actual_deg = past_.front().q;
        f.qd_actual_deg_s = past_.front().qd;
      }
      f.running_status = moving ? 1 : 0;
      f.error_status = alarm_ ? 1 : 0;
      f.robot_type = static_cast<std::uint8_t>(knobs.robot_type.load());
      f.current_command_id = current_id_;
      f.tool_index = tool_.index;
      f.tool_position_mm = tool_.position_mm;
      f.tool_rotation_deg = tool_.rotation_deg;
      f.payload_mass_kg = tool_.payload_mass_kg;
      f.payload_cog_mm = tool_.payload_cog_mm;
      clients = feedback_clients_;
    }
    encode_feedback(f, packet);
    if (knobs.corrupt_packets > 0) {
      --knobs.corrupt_packets;
      packet[48] ^= 0xff;  // the structure check: no packet to a reader
    }
    for (int c : clients) {
      ::send(c, packet, sizeof(packet), MSG_NOSIGNAL | MSG_DONTWAIT);
    }
  }
}

std::uint64_t FakeNova2s::robot_mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_now();
}

std::uint64_t FakeNova2s::mode_now() const
{
  if (forced_mode_) {return forced_mode_;}
  if (alarm_) {return 9;}
  if (!enabled_) {return 4;}
  if (dragging_) {return 6;}
  return (segment_active_ || !queue_.empty()) ? 7 : 5;
}

void FakeNova2s::simulate()
{
  while (on_) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    std::lock_guard<std::mutex> lock(mutex_);
    auto now = std::chrono::steady_clock::now();
    if (enabled_ != enabled_next_ && now >= enabled_changes_at_) {enabled_ = enabled_next_;}
    if (!segment_active_) {
      if (queue_.empty()) {
        qd_.fill(0.0);
        continue;
      }
      segment_active_ = true;
      segment_start_ = q_;
      segment_began_ = now;
      current_id_ = queue_.front().id;
    }
    const Segment & s = queue_.front();
    double elapsed = std::chrono::duration<double>(now - segment_began_).count();
    double fraction = std::min(1.0, elapsed / s.t_s);
    for (std::size_t i = 0; i < 6; ++i) {
      q_[i] = segment_start_[i] + (s.target[i] - segment_start_[i]) * fraction;
      qd_[i] = fraction < 1.0 ? (s.target[i] - segment_start_[i]) / s.t_s : 0.0;
    }
    if (fraction >= 1.0) {
      queue_.pop_front();
      segment_active_ = false;
    }
  }
}

}  // namespace nova2s_driver
