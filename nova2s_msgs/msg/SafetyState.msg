# The Nova 2s's own state, from the newest 30004 packet, as the dashboard hardware reads it.
# Shown, never used to decide: stopping is the controller's and the external safeguards'.
builtin_interfaces/Time stamp
# false while no packet is fresher than the hardware's stale_after_ms: every field below
# then says nothing.
bool fresh
float64 feedback_age_s
uint64 robot_mode
bool enabled
bool running
# ErrorStatus non-zero, or RobotMode ERROR (9): as the driver refuses power requests.
bool alarm
uint8 collision_state
# SafetyState (offset 1420) as it came, and its active-low bits read. When all eight bits are
# 0 the byte is unreadable (a firmware that leaves it empty sends that too): `readable` false.
uint8 safety_state_raw
bool readable
bool emergency_stop
bool protective_stop
bool reduced_mode
bool not_stopped
bool moving
bool system_emergency_stop
bool user_emergency_stop
# The alarm numbers, from GetErrorID() on 29999, read by the dashboard hardware during THIS
# alarm (after it began and after the last ClearError() the dashboard sent).
# alarm_ids_known false: nothing was read for this alarm (not yet, a lost or unreadable reply,
# more than 32 ids, or the port could not be lent), or there is no alarm (`alarm` false; then
# alarm_ids is empty too). Never a guess.
bool alarm_ids_known
# Every id in the reply, in its order (the controller's list first, then each joint servo's),
# duplicates kept. Empty unless alarm_ids_known. Look them up in Dobot's alarm tables.
int32[] alarm_ids
# The tool and the load the controller is using (2026-12-24), from the same packet: set at the
# pendant, shown here, never used to decide anything. Offsets from the vendor's table
# (Tool 1013, Tool[6] 1248, Load 1168, CenterX/Y/Z 1176); NOT checked on the real arm.
# tool_known false: `fresh` is false, or a number of them in the packet is not finite; every
# field below is then 0 and says nothing.
bool tool_known
# Tool (int8): the number of the tool coordinate system in use.
int8 tool_index
# Tool[0..2]: the tool centre point from the flange, mm.
float64[3] tool_position_mm
# Tool[3..5], deg. The vendor does not publish the order the rotations are applied in.
float64[3] tool_rotation_deg
# Load, kg.
float64 payload_mass_kg
# CenterX/Y/Z: the load's centre of gravity, mm.
float64[3] payload_cog_mm
# What the arm hardware (Nova2sSystem) at the same controller address last faulted for, kept in
# the driver's process from the fault until the arm hardware is configured again (2026-12-25).
# Not from 30004: set whatever `fresh` says. The supervisor reconnects a lost arm hardware by
# itself only when it says COMMUNICATION; anything else is left to a person.
uint8 ARM_FAULT_NONE=0
# 30004 lost or older than its limit, a ServoJ unanswered, or the command port closed (or not
# connected) with nothing said.
uint8 ARM_FAULT_COMMUNICATION=1
uint8 ARM_FAULT_ALARM=2
uint8 ARM_FAULT_COLLISION=3
# The controller left Enable/Running while the driver was commanding it, or closed the command
# port saying it is out of TCP/IP mode.
uint8 ARM_FAULT_MODE=4
# A stop not confirmed while the controller was still heard (a reply to Stop(), or a packet after
# it): from a cancelled goal, or after a fault first said as COMMUNICATION (it then becomes this).
uint8 ARM_FAULT_STOP_UNCONFIRMED=5
uint8 ARM_FAULT_OTHER=6
uint8 arm_fault_kind
# A Stop() since that configure was refused, or the arm was not seen at rest after it. With
# COMMUNICATION only when nothing was heard after the Stop() (the link down: it did not arrive).
bool arm_stop_unconfirmed
