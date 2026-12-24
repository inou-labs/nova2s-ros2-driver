// The 8 ms feedback packet on port 30004 (Dobot TCP/IP protocol V4, chapter 4).
//
// Offsets are the vendor's table (V4.6.5 interface document, 实时反馈端口), which sums to
// 1440 bytes. Inou Robot Studio's Nova 2s adapter reads the same packet from the same
// machine (arm-server/nova2s-feedback.ts); MessageSize, the structure check at 48 and
// RobotType 162 were seen there on the real arm. QActual / QDActual have NOT been compared
// with GetAngle() on the real arm yet (docs/nova2s-driver-design.md, bench step 2).
#ifndef NOVA2S_DRIVER__FEEDBACK_HPP_
#define NOVA2S_DRIVER__FEEDBACK_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>

namespace nova2s_driver
{

constexpr std::size_t kFeedbackBytes = 1440;
// The controller writes this at offset 48 of every packet. The vendor's demos find a packet
// boundary with it; here it is also the evidence that the far end is a Dobot controller.
constexpr std::uint64_t kFeedbackCheck = 0x0123456789abcdefULL;
// 162 is 新款 Nova 2S in the vendor's RobotType table, and the arm in the cell answers 162.
constexpr std::uint8_t kNova2sRobotType = 162;

namespace feedback_at
{
constexpr std::size_t kMessageSize = 0;         // uint16
constexpr std::size_t kRobotMode = 24;          // uint64
constexpr std::size_t kTestValue = 48;          // uint64
constexpr std::size_t kQActual = 432;           // double x 6, degrees
constexpr std::size_t kQdActual = 480;          // double x 6, degrees per second
constexpr std::size_t kEnableStatus = 1026;     // char
constexpr std::size_t kRunningStatus = 1028;    // char
constexpr std::size_t kErrorStatus = 1029;      // char
constexpr std::size_t kToolIndex = 1013;        // int8, 工具坐标系编号 (which tool is active)
constexpr std::size_t kRobotType = 1031;        // char
constexpr std::size_t kCollisionState = 1038;   // char
constexpr std::size_t kCurrentCommandId = 1112; // uint64
// The tool and the load the controller is using (shown, never used to decide). From the
// vendor's table, as Inou Robot Studio's adapter reads them (arm-server/nova2s-feedback.ts,
// toolIn). NOT checked on the real arm.
constexpr std::size_t kLoad = 1168;             // double, kg
constexpr std::size_t kCenter = 1176;           // double x 3 (CenterX/Y/Z), mm
constexpr std::size_t kToolValue = 1248;        // double x 6 (Tool[6]): x y z mm, then rx ry rz deg
// 安全状態: eight active-low bits (SafetyStateBit). From the vendor's 二次开发 notes, as Inou
// Robot Studio's adapter reads it (arm-server/nova2s-feedback.ts). NOT checked on the real arm.
constexpr std::size_t kSafetyState = 1420;      // char
}  // namespace feedback_at

// RobotMode values (interface document §3.8).
enum class RobotMode : std::uint64_t
{
  kInit = 1,
  kBrakeOpen = 2,
  kPowerOff = 3,
  kDisabled = 4,
  kEnable = 5,
  kBackdrive = 6,
  kRunning = 7,
  kSingleMove = 8,
  kError = 9,
  kPause = 10,
  kCollision = 11,
};

// SafetyState (offset 1420). Each bit is ACTIVE-LOW: the condition holds when the bit is 0.
// All eight bits 0 reads as nothing at all (an emergency stop that is also "not stopped"),
// which a firmware that leaves the byte empty also sends, so it is treated as unreadable.
enum class SafetyStateBit : std::uint8_t
{
  kEmergencyStop = 0,
  kProtectiveStop = 1,
  kReducedMode = 2,
  kNotStopped = 3,
  kMoving = 4,
  kSystemEmergencyStop = 5,
  kUserEmergencyStop = 6,
};

std::string robot_mode_name(std::uint64_t mode);

// One packet, as the controller sent it. Axis order is the CONTROLLER's (J1..J6); the
// mapping to URDF joints is configuration (config.hpp), never assumed here.
struct Feedback
{
  std::uint64_t robot_mode = 0;
  std::array<double, 6> q_actual_deg{};
  std::array<double, 6> qd_actual_deg_s{};
  std::uint8_t enable_status = 0;
  std::uint8_t running_status = 0;
  std::uint8_t error_status = 0;
  std::uint8_t robot_type = 0;
  std::uint8_t collision_state = 0;
  std::uint64_t current_command_id = 0;
  std::uint8_t safety_state = 0xff;  // all bits high: no stop in force
  // The tool and the load, as they came: a number that is not finite is kept, not refused
  // (the joints still count), and tool_and_load_finite() says whether they can be shown.
  std::int8_t tool_index = 0;
  std::array<double, 3> tool_position_mm{};   // Tool[0..2], from the flange
  // Tool[3..5]. The vendor does not publish the order the rotations are applied in.
  std::array<double, 3> tool_rotation_deg{};
  double payload_mass_kg = 0.0;               // Load
  std::array<double, 3> payload_cog_mm{};     // CenterX/Y/Z
};

// True only when every tool and load number in `f` is finite.
bool tool_and_load_finite(const Feedback & f);

// Reads one whole packet starting at `bytes`. Refuses (nullopt, with `why`) anything that is
// not exactly a packet: the declared size, the structure check, and six finite joint angles.
std::optional<Feedback> decode_feedback(
  const std::uint8_t * bytes, std::size_t size, std::string * why);

// Where a whole packet starts inside a stream, or -1 while there is not one. Both the
// declared size AND the structure check, never one: two bytes that happen to read 1440 are
// a coincidence any payload can contain.
std::ptrdiff_t find_feedback(const std::uint8_t * bytes, std::size_t size);

// Writes `feedback` as a packet (for the fake controller in the tests).
void encode_feedback(const Feedback & feedback, std::uint8_t * out /* kFeedbackBytes */);

}  // namespace nova2s_driver

#endif  // NOVA2S_DRIVER__FEEDBACK_HPP_
