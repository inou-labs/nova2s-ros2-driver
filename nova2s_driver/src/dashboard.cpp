#include "nova2s_driver/dashboard.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <regex>

namespace nova2s_driver
{

namespace
{
std::string trim(const std::string & s)
{
  auto b = s.find_first_not_of(" \t\r\n");
  if (b == std::string::npos) {return "";}
  auto e = s.find_last_not_of(" \t\r\n");
  return s.substr(b, e - b + 1);
}

std::vector<std::string> split_commas(const std::string & inner)
{
  std::vector<std::string> out;
  if (trim(inner).empty()) {return out;}
  std::size_t start = 0;
  while (true) {
    auto comma = inner.find(',', start);
    out.push_back(trim(inner.substr(start, comma - start)));
    if (comma == std::string::npos) {break;}
    start = comma + 1;
  }
  return out;
}

std::string lower(std::string s)
{
  std::transform(
    s.begin(), s.end(), s.begin(),
    [](unsigned char c) {return static_cast<char>(std::tolower(c));});
  return s;
}

struct Call
{
  std::string name;
  std::vector<std::string> args;
};

Call split_call(const std::string & text)
{
  auto open = text.find('(');
  if (open == std::string::npos) {return {lower(trim(text)), {}};}
  auto close = text.rfind(')');
  std::string inner = text.substr(
    open + 1, (close == std::string::npos || close < open) ? std::string::npos : close - open - 1);
  return {lower(trim(text.substr(0, open))), split_commas(inner)};
}

// "t=0.04" -> ("t", "0.04"); "12.5" -> ("", "12.5")
std::pair<std::string, std::string> named(const std::string & arg)
{
  auto eq = arg.find('=');
  if (eq == std::string::npos) {return {"", arg};}
  return {lower(trim(arg.substr(0, eq))), trim(arg.substr(eq + 1))};
}

std::string fixed(double value, int decimals)
{
  char buf[64];
  auto result = std::to_chars(buf, buf + sizeof(buf), value, std::chars_format::fixed, decimals);
  return std::string(buf, result.ptr);
}
}  // namespace

std::optional<double> parse_number(const std::string & text)
{
  std::string t = trim(text);
  if (t.empty()) {return std::nullopt;}
  const char * first = t.data();
  if (*first == '+') {++first;}
  double value = 0.0;
  auto result = std::from_chars(first, t.data() + t.size(), value);
  if (result.ec != std::errc() || result.ptr != t.data() + t.size()) {return std::nullopt;}
  if (!std::isfinite(value)) {return std::nullopt;}
  return value;
}

std::optional<Reply> parse_reply(const std::string & raw, std::string * why)
{
  auto refuse = [&](const std::string & reason) -> std::optional<Reply> {
      if (why) {*why = reason + ": \"" + raw + "\"";}
      return std::nullopt;
    };
  std::string text = trim(raw);
  if (!text.empty() && text.back() == ';') {text.pop_back();}
  auto open = text.find('{');
  if (open == std::string::npos) {return refuse("no {…} in it");}
  auto close = text.find('}', open + 1);
  if (close == std::string::npos) {return refuse("no {…} in it");}

  std::string head = trim(text.substr(0, open));
  if (!head.empty() && head.back() == ',') {head.pop_back();}
  // Checked: an ErrorID too large for an int is unreadable, not an exception in the servo
  // thread (Codex, on #3).
  int error_id = 0;
  auto parsed = std::from_chars(head.data(), head.data() + head.size(), error_id);
  if (head.empty() || parsed.ec != std::errc() || parsed.ptr != head.data() + head.size()) {
    return refuse("ErrorID is not an integer");
  }

  Reply reply;
  reply.error_id = error_id;
  reply.inside_braces = text.substr(open + 1, close - open - 1);
  reply.values = split_commas(reply.inside_braces);
  std::string echo = trim(text.substr(close + 1));
  if (!echo.empty() && echo.front() == ',') {echo = trim(echo.substr(1));}
  // The echo is ONE command and ends where it ends: a reply with something after it is one
  // this driver cannot read in full, and so does not act on.
  static const std::regex one_command("^[A-Za-z][A-Za-z0-9_]*\\([^()]*\\)$");
  if (!echo.empty() && !std::regex_match(echo, one_command)) {
    return refuse("the echoed command is not one command");
  }
  reply.echo = echo;
  return reply;
}

bool answers(const Reply & reply, const std::string & command)
{
  Call asked = split_call(command);
  Call said = split_call(reply.echo);
  if (asked.name != said.name || asked.args.size() != said.args.size()) {return false;}
  for (std::size_t i = 0; i < asked.args.size(); ++i) {
    auto [mine_name, mine_value] = named(asked.args[i]);
    auto [their_name, their_value] = named(said.args[i]);
    if (mine_name != their_name) {return false;}
    auto mine = parse_number(mine_value);
    auto theirs = parse_number(their_value);
    if (mine && theirs) {
      // A hair for the controller's own rounding of what it echoes, not for another number.
      if (std::fabs(*mine - *theirs) > 1e-6) {return false;}
    } else if (mine_value != their_value) {
      return false;
    }
  }
  return true;
}

std::string servoj_command(
  const std::array<double, 6> & joints_deg, double t_s, double aheadtime, double gain)
{
  std::string s = "ServoJ(";
  for (std::size_t i = 0; i < 6; ++i) {
    s += fixed(joints_deg[i], 4);
    s += ",";
  }
  s += "t=" + fixed(t_s, 3) + ",aheadtime=" + fixed(aheadtime, 1) + ",gain=" + fixed(gain, 1) +
    ")";
  return s;
}

std::optional<unsigned long long> queue_id_of(const Reply & reply)
{
  if (reply.values.size() != 1) {return std::nullopt;}
  const std::string & text = reply.values[0];
  unsigned long long id = 0;
  auto parsed = std::from_chars(text.data(), text.data() + text.size(), id);
  if (text.empty() || parsed.ec != std::errc() || parsed.ptr != text.data() + text.size()) {
    return std::nullopt;  // not digits, or too large: no queue id
  }
  return id;
}

std::optional<std::vector<std::int32_t>> parse_error_ids(const Reply & reply, std::size_t max_ids)
{
  // The text as it came, not as split_commas trimmed it: a tab or a line break is refused
  // (Codex, on #8, round 3).
  const std::string & text = reply.inside_braces;
  for (char c : text) {
    if (!(c == '[' || c == ']' || c == ',' || c == '-' || c == ' ' ||
      std::isdigit(static_cast<unsigned char>(c))))
    {
      return std::nullopt;
    }
  }
  std::size_t at = 0;
  auto skip_spaces = [&] {while (at < text.size() && text[at] == ' ') {++at;}};
  auto take = [&](char c) {
      skip_spaces();
      if (at < text.size() && text[at] == c) {
        ++at;
        return true;
      }
      return false;
    };
  std::vector<std::int32_t> ids;
  if (!take('[')) {return std::nullopt;}
  // One list per source, at least the controller's.
  do {
    if (!take('[')) {return std::nullopt;}
    if (!take(']')) {
      do {
        skip_spaces();
        const std::size_t begin = at;
        if (at < text.size() && text[at] == '-') {++at;}
        while (at < text.size() && std::isdigit(static_cast<unsigned char>(text[at]))) {++at;}
        std::int32_t id = 0;
        auto parsed = std::from_chars(text.data() + begin, text.data() + at, id);
        if (at == begin || parsed.ec != std::errc() || parsed.ptr != text.data() + at) {
          return std::nullopt;  // no number, or one too large for an int32
        }
        if (ids.size() >= max_ids) {return std::nullopt;}  // more than said: not cut short
        ids.push_back(id);
      } while (take(','));
      if (!take(']')) {return std::nullopt;}
    }
  } while (take(','));
  if (!take(']')) {return std::nullopt;}
  skip_spaces();
  if (at != text.size()) {return std::nullopt;}
  return ids;
}

namespace
{
std::string plainly(const std::string & said)
{
  std::string plain;
  bool space = false;
  for (char c : trim(said)) {
    if (std::isspace(static_cast<unsigned char>(c))) {
      space = true;
      continue;
    }
    if (space && !plain.empty()) {plain += ' ';}
    space = false;
    plain += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  if (!plain.empty() && plain.back() == ';') {plain.pop_back();}
  return plain;
}
}  // namespace

bool says_not_tcp(const std::string & said)
{
  return plainly(said) == "control mode is not tcp";
}

bool says_occupied(const std::string & said)
{
  return plainly(said) == "connection refused, ip:port has been occupied";
}

bool carries_a_robot_mode(const Reply & reply)
{
  if (reply.values.size() != 1) {return false;}
  const std::string & text = reply.values[0];
  int mode = 0;
  auto parsed = std::from_chars(text.data(), text.data() + text.size(), mode);
  return !text.empty() && parsed.ec == std::errc() && parsed.ptr == text.data() + text.size();
}

std::string explain_refusal(const std::string & said)
{
  const std::string plain = plainly(said);
  if (plain == "connection refused, ip:port has been occupied") {
    return "the command port (29999) is already held by something else. It takes ONE client: "
           "close the other program (DobotStudio Pro, Inou Robot Studio's nova2s adapter, "
           "Dobot's ROS driver) and start again.";
  }
  if (plain == "control mode is not tcp") {
    return "the controller is NOT IN TCP/IP CONTROL MODE and does nothing it is sent. A person "
           "switches it at the machine, or the dashboard's ~/request_control asks for it.";
  }
  return "a sentence this driver has no reading for. It is the controller's own words.";
}

std::string explain_error_id(int error_id)
{
  switch (error_id) {
    case 0: return "accepted";
    case -1: return "the command was not executed (-1)";
    case -2: return "the controller is in an alarm and refuses commands (-2)";
    case -3: return "the emergency stop is pressed (-3)";
    case -4: return "the arm is powered off (-4)";
    case -5: return "a script is running (-5)";
    case -7: return "a script is paused (-7)";
    case -8: return "the controller's TCP licence has expired (-8)";
    case -10000:
      return "the controller does not know this command (-10000). For ServoJ this means the "
             "firmware predates V4.5.0, where ServoJ came back";
    case -20000: return "wrong number of parameters (-20000)";
    default:
      if (error_id <= -30000 && error_id > -70000) {
        return "a parameter's type or range was refused (" + std::to_string(error_id) + ")";
      }
      return "ErrorID " + std::to_string(error_id) + ", which this driver has no reading for";
  }
}

}  // namespace nova2s_driver
