// The one connection to the command port (29999), shared by the hardware components of one
// controller in one process.
//
// A Nova 2s takes ONE client on 29999 and everything goes through it: ServoJ, Stop(), power,
// alarms and IO (a second client is told "IP:Port has been occupied" and closed). So the arm
// (Nova2sSystem) and the dashboard (Nova2sDashboard, power / alarm / IO) cannot each open
// their own, the way UR's driver keeps its dashboard client apart from the motion interface.
// They share this one, found by host and port, inside the controller manager's process.
//
// Who may use it when:
// - `mutex` is held for every call, and by the dashboard for the whole of one request
//   (its command, and watching 30004 for what it changed), so a request and the arm's
//   activation never interleave.
// - `servoing` is true from the arm's activation until it has stopped after deactivation.
//   While it is true the servo thread owns the port, and the dashboard refuses every request
//   but one kind: a READ (DI, GetDO, GetErrorID), and only by the at-rest rule (`servo` below,
//   docs/nova2s-driver-design.md 4 (g2)).
#ifndef NOVA2S_DRIVER__SHARED_LINK_HPP_
#define NOVA2S_DRIVER__SHARED_LINK_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "nova2s_driver/dashboard_link.hpp"
#include "nova2s_driver/realtime.hpp"

namespace nova2s_driver
{

struct SharedLink
{
  InheritingMutex mutex;  // the thread that sends ServoJ and Stop() waits for the dashboard here
  DashboardLink link;     // guarded by mutex
  bool servoing = false;  // guarded by mutex
  // Which arm component servos: only it may say it has stopped. Another arm on the same
  // controller is not activated while one servos (Codex, on #2). Guarded by mutex.
  // Atomic so an arm can tell, without the mutex, whether it is the one (its read() never
  // waits on the port); written with the mutex held.
  std::atomic<const void *> servo_owner{nullptr};

  // What the servoing arm has sent, for the at-rest rule (the dashboard's reads while it
  // servos). Written by the arm with `mutex` held, in the same hold as the ServoJ it records,
  // so whoever holds `mutex` sees every ServoJ that has gone out. Guarded by mutex.
  struct Servo
  {
    int period_ms = 0;          // the arm's servo_period_ms
    int reply_timeout_ms = 0;   // the arm's reply_timeout_ms: the longest a read may make it wait
    bool any_sent = false;      // a ServoJ went out since the activation (or since a confirmed Stop())
    bool last_id_known = false; // and the controller's reply gave its queue id
    std::uint64_t last_sent_id = 0;
    std::chrono::steady_clock::time_point last_sent_at{};  // when the last one went out
  } servo;
  // Set by the arm WITHOUT `mutex` (its read() never waits on the port): it has faulted, or it
  // is stopping the arm. Nothing is lent while either is set. Cleared at its activation.
  std::atomic<bool> servo_faulted{false};
  std::atomic<bool> servo_stopping{false};
};

// The link for host:port, made on first use and gone when the last holder lets go
// (closing the connection).
std::shared_ptr<SharedLink> shared_link_for(const std::string & host, std::uint16_t port);

// With `shared.mutex` held: makes `shared.link` a usable connection, reusing the one that is
// open and in step, or opening a new one and asking RobotMode() (a question that changes
// nothing) to learn that this is the controller's one client in TCP/IP control mode.
// A link that is closed, or poisoned by a reply that never came, is opened anew (a new
// connection carries no late reply), as the UR driver's dashboard client reconnects. Never
// while the arm is servoing. False with `why` otherwise, and `not_tcp` (when given) true only
// when the probe was refused with "Control Mode Is Not Tcp" — the one failure that says the
// controller is out of TCP/IP mode rather than slow, gone or saying something else.
bool open_shared_link(
  SharedLink & shared, const std::string & host, std::uint16_t port, int timeout_ms,
  std::string * why, bool * not_tcp = nullptr);

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__SHARED_LINK_HPP_
