// The command port (29999): sentences, replies, and what a refusal means.
//
// Reply grammar, quoted from the interface document §2.2:
//   "ErrorID,{value,...,valuen},命令名称(Param1,...,Paramn);"
// ErrorID 0 means the controller TOOK the sentence. It never means the arm moved.
#ifndef NOVA2S_DRIVER__DASHBOARD_HPP_
#define NOVA2S_DRIVER__DASHBOARD_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace nova2s_driver
{

struct Reply
{
  int error_id = 0;
  std::vector<std::string> values;  // the bracketed values, unparsed
  std::string inside_braces;        // what came between the braces, as it came
  std::string echo;                 // the command echoed back, without ';'
};

// Strict on purpose: a reply that cannot be read in full is not acted on.
std::optional<Reply> parse_reply(const std::string & raw, std::string * why);

// Whether `reply` answers `command`: same name, same number of arguments, and arguments
// equal numerically (a controller may echo 50.0 for 50). The protocol has no request id;
// the echo is the only correlation there is, and it cannot tell two identical commands apart.
bool answers(const Reply & reply, const std::string & command);

// ServoJ(J1,...,J6,t=…,aheadtime=…,gain=…) — angles in DEGREES, controller axis order.
std::string servoj_command(
  const std::array<double, 6> & joints_deg, double t_s, double aheadtime, double gain);

// The queue id a queued command's reply carries ({ResultID}), or nullopt.
std::optional<unsigned long long> queue_id_of(const Reply & reply);

// The alarm numbers in GetErrorID()'s reply, flat and in the reply's order: the controller's
// list first, then each joint servo's, duplicates kept. V4 replies
//   ErrorID,{[[id,...],[id,...],...]},GetErrorID();
// Strict: inside the braces (as they came, Reply::inside_braces) only '[', ']', ',', '-', digits
// and spaces (no tab, no line break), one outer list of lists
// of integers that fit an int32. Anything else, or more than `max_ids` ids, is nullopt (never
// cut short). The ErrorID and the echo are the caller's (DashboardLink, answers()).
std::optional<std::vector<std::int32_t>> parse_error_ids(const Reply & reply, std::size_t max_ids);

// What a sentence that is not a reply means, where this driver knows. Matched whole.
std::string explain_refusal(const std::string & said);
// Whether the controller said it is not in TCP/IP control mode ("Control Mode Is Not Tcp",
// any case and spacing): the one answer that says which mode it is in.
bool says_not_tcp(const std::string & said);
// Whether the controller refused the connection because 29999 is held ("Connection refused,
// IP:Port has been occupied", matched whole): the one refusal on which nothing ran.
bool says_occupied(const std::string & said);
// Whether a RobotMode() reply carries one RobotMode, a whole number (Codex on #11, round 2).
bool carries_a_robot_mode(const Reply & reply);

// What a non-zero ErrorID means (interface document chapter 5), for the log.
std::string explain_error_id(int error_id);

// Locale-independent number parsing for replies.
std::optional<double> parse_number(const std::string & text);

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__DASHBOARD_HPP_
