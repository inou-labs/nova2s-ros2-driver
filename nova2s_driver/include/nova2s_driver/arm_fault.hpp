// What the arm hardware (Nova2sSystem) last faulted for, kept per controller address (robot_ip and dashboard_port) for as long
// as the process lives, and read by the dashboard hardware (Nova2sDashboard), which hands it to
// the dashboard controller's SafetyState (2026-12-25, nova2s fault-kind contract). The supervisor
// reconnects a lost arm hardware by itself only when this says `kCommunication`.
//
// Separate from SharedLink: that one is let go by both components after an error, and this has
// to outlive them until the arm hardware is configured again.
#ifndef NOVA2S_DRIVER__ARM_FAULT_HPP_
#define NOVA2S_DRIVER__ARM_FAULT_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

namespace nova2s_driver
{

// The numbers are SafetyState's ARM_FAULT_* (nova2s_msgs): keep them equal.
enum class ArmFaultKind : std::uint8_t
{
  kNone = 0,
  kCommunication = 1,   // 30004 lost or stale, ServoJ unanswered, the command port closed
  kAlarm = 2,           // ErrorStatus
  kCollision = 3,       // CollisionState
  kMode = 4,            // the controller left Enable/Running while commanded
  kStopUnconfirmed = 5, // a stop asked for with the link up, and the arm not seen at rest
  kOther = 6,           // anything else
};

struct ArmFaultRecord
{
  std::atomic<std::uint8_t> kind{static_cast<std::uint8_t>(ArmFaultKind::kNone)};
  std::atomic<bool> stop_unconfirmed{false};

  // The first fault since the arm hardware was last configured is kept.
  void note(ArmFaultKind k)
  {
    std::uint8_t none = static_cast<std::uint8_t>(ArmFaultKind::kNone);
    kind.compare_exchange_strong(none, static_cast<std::uint8_t>(k));
  }
  // A stop not confirmed while the link was seen up (a reply came, or a packet after it): not a lost
  // connection, whatever was said first (Claude stand-in, on the fault-kind change). An alarm, a
  // collision, a mode or OTHER already said is kept.
  void stop_unconfirmed_with_the_link_up()
  {
    stop_unconfirmed = true;
    for (auto from : {ArmFaultKind::kNone, ArmFaultKind::kCommunication}) {
      std::uint8_t expected = static_cast<std::uint8_t>(from);
      if (kind.compare_exchange_strong(
          expected, static_cast<std::uint8_t>(ArmFaultKind::kStopUnconfirmed)))
      {
        return;
      }
    }
  }
  void clear()
  {
    kind = static_cast<std::uint8_t>(ArmFaultKind::kNone);
    stop_unconfirmed = false;
  }
};

// One record per controller address, never freed (a few bytes per address).
std::shared_ptr<ArmFaultRecord> arm_fault_for(const std::string & host, std::uint16_t port);

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__ARM_FAULT_HPP_
