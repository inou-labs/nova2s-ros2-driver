// The driver's ArmFaultKind and SafetyState's ARM_FAULT_* are the same numbers: the dashboard
// hardware hands the number through as it is (2026-12-25, nova2s fault-kind contract).
#include <gtest/gtest.h>

#include <cstdint>

#include "nova2s_driver/arm_fault.hpp"
#include "nova2s_msgs/msg/safety_state.hpp"

using nova2s_driver::ArmFaultKind;
using Msg = nova2s_msgs::msg::SafetyState;

static_assert(static_cast<std::uint8_t>(ArmFaultKind::kNone) == Msg::ARM_FAULT_NONE);
static_assert(static_cast<std::uint8_t>(ArmFaultKind::kCommunication) == Msg::ARM_FAULT_COMMUNICATION);
static_assert(static_cast<std::uint8_t>(ArmFaultKind::kAlarm) == Msg::ARM_FAULT_ALARM);
static_assert(static_cast<std::uint8_t>(ArmFaultKind::kCollision) == Msg::ARM_FAULT_COLLISION);
static_assert(static_cast<std::uint8_t>(ArmFaultKind::kMode) == Msg::ARM_FAULT_MODE);
static_assert(
  static_cast<std::uint8_t>(ArmFaultKind::kStopUnconfirmed) == Msg::ARM_FAULT_STOP_UNCONFIRMED);
static_assert(static_cast<std::uint8_t>(ArmFaultKind::kOther) == Msg::ARM_FAULT_OTHER);

TEST(ArmFaultNumbers, AreSafetyStates) {SUCCEED();}
