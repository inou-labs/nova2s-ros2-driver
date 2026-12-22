#include "nova2s_driver/shared_link.hpp"

#include <algorithm>
#include <chrono>
#include <map>
#include <string>
#include <thread>
#include <utility>

#include "nova2s_driver/dashboard.hpp"

namespace nova2s_driver
{

namespace
{
constexpr std::chrono::milliseconds kOccupiedRetry{50};
}  // namespace

std::shared_ptr<SharedLink> shared_link_for(const std::string & host, std::uint16_t port)
{
  static std::mutex registry_mutex;
  static std::map<std::pair<std::string, std::uint16_t>, std::weak_ptr<SharedLink>> registry;
  std::lock_guard<std::mutex> lock(registry_mutex);
  auto & slot = registry[{host, port}];
  if (auto existing = slot.lock()) {return existing;}
  auto made = std::make_shared<SharedLink>();
  slot = made;
  return made;
}

bool open_shared_link(
  SharedLink & shared, const std::string & host, std::uint16_t port, int timeout_ms,
  std::string * why, bool * not_tcp)
{
  if (not_tcp) {*not_tcp = false;}
  if (shared.link.connected() && !shared.link.poisoned()) {return true;}
  if (shared.servoing) {
    if (why) {*why = "the arm is servoing on a connection that is not usable; it has to stop first";}
    return false;
  }
  // Closing our old connection and opening a new one at once, the controller may not have
  // let the old one go and refuse the new as "occupied". That refusal (our own old
  // connection, nothing sent on it) is waited out within timeout_ms; nothing else is retried.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
  DashboardLink::Result r;
  // Each step gets what is left of the one timeout_ms (Codex, on #2, round 7).
  auto left_ms = [&deadline] {
      return std::max(1, static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
               deadline - std::chrono::steady_clock::now()).count()));
    };
  while (true) {
    if (!shared.link.connect(host, port, left_ms(), why)) {return false;}
    r = shared.link.call("RobotMode()", left_ms());
    const bool occupied = r.outcome != DashboardLink::Outcome::kAnswered && says_occupied(r.said);
    if (!occupied || std::chrono::steady_clock::now() + kOccupiedRetry >= deadline) {break;}
    shared.link.close();
    std::this_thread::sleep_for(kOccupiedRetry);
  }
  // An answer with no RobotMode in it says nothing of the port (Codex on #11, round 2).
  const bool unusable = r.outcome == DashboardLink::Outcome::kAnswered && r.reply.error_id == 0 &&
    !carries_a_robot_mode(r.reply);
  if (r.outcome != DashboardLink::Outcome::kAnswered || r.reply.error_id != 0 || unusable) {
    if (not_tcp) {*not_tcp = r.outcome != DashboardLink::Outcome::kAnswered && says_not_tcp(r.said);}
    if (why) {
      *why = unusable ? "RobotMode() was answered without a RobotMode: \"" + r.said + "\"" :
        "RobotMode() got " + outcome_name(r.outcome) + " (" +
        (r.outcome == DashboardLink::Outcome::kAnswered ?
        explain_error_id(r.reply.error_id) : std::string("-")) + "); the controller said " +
        (r.said.empty() ? std::string("nothing") : "\"" + r.said + "\"") + ", " +
        explain_refusal(r.said);
    }
    shared.link.close();
    return false;
  }
  return true;
}

}  // namespace nova2s_driver
