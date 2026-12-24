#include "nova2s_driver/feedback.hpp"

#include <cmath>
#include <cstring>

namespace nova2s_driver
{

static_assert(
  __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__,
  "the 30004 packet is little-endian and is read here with memcpy");

namespace
{
template<typename T>
T at(const std::uint8_t * bytes, std::size_t offset)
{
  T value;
  std::memcpy(&value, bytes + offset, sizeof(T));
  return value;
}

template<typename T>
void put(std::uint8_t * bytes, std::size_t offset, T value)
{
  std::memcpy(bytes + offset, &value, sizeof(T));
}
}  // namespace

std::string robot_mode_name(std::uint64_t mode)
{
  switch (mode) {
    case 1: return "INIT (1)";
    case 2: return "BRAKE_OPEN (2)";
    case 3: return "POWEROFF (3)";
    case 4: return "DISABLED (4)";
    case 5: return "ENABLE (5)";
    case 6: return "BACKDRIVE (6)";
    case 7: return "RUNNING (7)";
    case 8: return "SINGLE_MOVE (8)";
    case 9: return "ERROR (9)";
    case 10: return "PAUSE (10)";
    case 11: return "COLLISION (11)";
    default: return "an unlisted mode (" + std::to_string(mode) + ")";
  }
}

std::optional<Feedback> decode_feedback(
  const std::uint8_t * bytes, std::size_t size, std::string * why)
{
  auto refuse = [why](const std::string & reason) -> std::optional<Feedback> {
      if (why) {*why = reason;}
      return std::nullopt;
    };
  if (size < kFeedbackBytes) {
    return refuse(
      "a feedback packet is 1440 bytes and this is " + std::to_string(size));
  }
  const auto declared = at<std::uint16_t>(bytes, feedback_at::kMessageSize);
  if (declared != kFeedbackBytes) {
    return refuse("the packet declares " + std::to_string(declared) + " bytes, not 1440");
  }
  if (at<std::uint64_t>(bytes, feedback_at::kTestValue) != kFeedbackCheck) {
    return refuse(
      "the packet does not carry the controller's structure check at offset 48, so what is "
      "on the end of this port is not a Dobot controller");
  }
  Feedback f;
  f.robot_mode = at<std::uint64_t>(bytes, feedback_at::kRobotMode);
  for (std::size_t i = 0; i < 6; ++i) {
    f.q_actual_deg[i] = at<double>(bytes, feedback_at::kQActual + 8 * i);
    f.qd_actual_deg_s[i] = at<double>(bytes, feedback_at::kQdActual + 8 * i);
    // A wrong offset or a garbled packet reads as a plausible number rather than an error;
    // what can be refused is refused. No Nova 2s joint turns more than two revolutions.
    if (!std::isfinite(f.q_actual_deg[i]) || std::fabs(f.q_actual_deg[i]) > 720.0) {
      return refuse("QActual[" + std::to_string(i) + "] is not a joint angle");
    }
    if (!std::isfinite(f.qd_actual_deg_s[i])) {
      return refuse("QDActual[" + std::to_string(i) + "] is not a number");
    }
  }
  f.enable_status = at<std::uint8_t>(bytes, feedback_at::kEnableStatus);
  f.running_status = at<std::uint8_t>(bytes, feedback_at::kRunningStatus);
  f.error_status = at<std::uint8_t>(bytes, feedback_at::kErrorStatus);
  f.robot_type = at<std::uint8_t>(bytes, feedback_at::kRobotType);
  f.collision_state = at<std::uint8_t>(bytes, feedback_at::kCollisionState);
  f.safety_state = at<std::uint8_t>(bytes, feedback_at::kSafetyState);
  f.current_command_id = at<std::uint64_t>(bytes, feedback_at::kCurrentCommandId);
  f.tool_index = at<std::int8_t>(bytes, feedback_at::kToolIndex);
  for (std::size_t i = 0; i < 3; ++i) {
    f.tool_position_mm[i] = at<double>(bytes, feedback_at::kToolValue + 8 * i);
    f.tool_rotation_deg[i] = at<double>(bytes, feedback_at::kToolValue + 8 * (3 + i));
    f.payload_cog_mm[i] = at<double>(bytes, feedback_at::kCenter + 8 * i);
  }
  f.payload_mass_kg = at<double>(bytes, feedback_at::kLoad);
  return f;
}

bool tool_and_load_finite(const Feedback & f)
{
  for (std::size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(f.tool_position_mm[i]) || !std::isfinite(f.tool_rotation_deg[i]) ||
      !std::isfinite(f.payload_cog_mm[i]))
    {
      return false;
    }
  }
  return std::isfinite(f.payload_mass_kg);
}

std::ptrdiff_t find_feedback(const std::uint8_t * bytes, std::size_t size)
{
  for (std::size_t start = 0; start + kFeedbackBytes <= size; ++start) {
    if (at<std::uint16_t>(bytes + start, feedback_at::kMessageSize) != kFeedbackBytes) {
      continue;
    }
    if (at<std::uint64_t>(bytes + start, feedback_at::kTestValue) == kFeedbackCheck) {
      return static_cast<std::ptrdiff_t>(start);
    }
  }
  return -1;
}

void encode_feedback(const Feedback & f, std::uint8_t * out)
{
  std::memset(out, 0, kFeedbackBytes);
  put<std::uint16_t>(out, feedback_at::kMessageSize, static_cast<std::uint16_t>(kFeedbackBytes));
  put<std::uint64_t>(out, feedback_at::kTestValue, kFeedbackCheck);
  put<std::uint64_t>(out, feedback_at::kRobotMode, f.robot_mode);
  for (std::size_t i = 0; i < 6; ++i) {
    put<double>(out, feedback_at::kQActual + 8 * i, f.q_actual_deg[i]);
    put<double>(out, feedback_at::kQdActual + 8 * i, f.qd_actual_deg_s[i]);
  }
  put<std::uint8_t>(out, feedback_at::kEnableStatus, f.enable_status);
  put<std::uint8_t>(out, feedback_at::kRunningStatus, f.running_status);
  put<std::uint8_t>(out, feedback_at::kErrorStatus, f.error_status);
  put<std::uint8_t>(out, feedback_at::kRobotType, f.robot_type);
  put<std::uint8_t>(out, feedback_at::kCollisionState, f.collision_state);
  put<std::uint8_t>(out, feedback_at::kSafetyState, f.safety_state);
  put<std::uint64_t>(out, feedback_at::kCurrentCommandId, f.current_command_id);
  put<std::int8_t>(out, feedback_at::kToolIndex, f.tool_index);
  for (std::size_t i = 0; i < 3; ++i) {
    put<double>(out, feedback_at::kToolValue + 8 * i, f.tool_position_mm[i]);
    put<double>(out, feedback_at::kToolValue + 8 * (3 + i), f.tool_rotation_deg[i]);
    put<double>(out, feedback_at::kCenter + 8 * i, f.payload_cog_mm[i]);
  }
  put<double>(out, feedback_at::kLoad, f.payload_mass_kg);
}

}  // namespace nova2s_driver
