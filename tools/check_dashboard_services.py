#!/usr/bin/env python3
"""End to end, against the FAKE controller only: ros2_control_node with the arm
(Nova2sSystem) and the dashboard (Nova2sDashboard) on one shared 29999, and the dashboard
controller's services. Run by tools/check-dashboard-services.sh inside a container with no
network. Exits 0 only when every step said what it should.

Never point this at a real arm: it sends EnableRobot()/DisableRobot()/DOInstant().
"""
import math
import os
import signal
import sys
import time

import rclpy
from controller_manager_msgs.srv import (ListControllers, ListHardwareComponents,
                                         SetHardwareComponentState, SwitchController)
from nova2s_msgs.msg import DashboardResult, SafetyState
from nova2s_msgs.srv import Power, ReadSignal, SetOutput
from lifecycle_msgs.msg import State
from rclpy.node import Node

CONTROLLER = "/nova2s_dashboard_controller"


class Check(Node):
    def __init__(self):
        super().__init__("check_dashboard_services")
        self.safety = None
        self.create_subscription(SafetyState, CONTROLLER + "/safety_state", self._on_safety, 10)
        self.failures = []

    def _on_safety(self, msg):
        self.safety = msg

    def call(self, srv_type, name, request, timeout_s=10.0):
        client = self.create_client(srv_type, name)
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"{name} is not offered")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_s)
        if not future.done():
            raise RuntimeError(f"{name} did not answer")
        return future.result()

    def expect(self, what, result, code):
        ok = result.code == code
        print(f"{'ok  ' if ok else 'FAIL'} {what}: {result.code} ({result.meaning}) value={result.value}")
        if not ok:
            self.failures.append(what)

    def wait_safety(self, what, timeout_s):
        """The first safety_state, from now on, for which what(msg) holds; None if none came."""
        self.safety = None
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.safety is not None and what(self.safety):
                return self.safety
        return None

    def power(self, which):
        return self.call(Power, f"{CONTROLLER}/{which}", Power.Request()).result

    def arm(self, active):
        return self.hardware("nova2s", active)

    def hardware(self, name, active, timeout_s=10.0):
        req = SetHardwareComponentState.Request()
        req.name = name
        req.target_state.id = State.PRIMARY_STATE_ACTIVE if active else State.PRIMARY_STATE_INACTIVE
        req.target_state.label = "active" if active else "inactive"
        r = self.call(SetHardwareComponentState, "/controller_manager/set_hardware_component_state", req,
                      timeout_s)
        return r.ok

    def hardware_states(self):
        r = self.call(ListHardwareComponents, "/controller_manager/list_hardware_components",
                      ListHardwareComponents.Request())
        return {c.name: c.state.label for c in r.component}

    def wait_hardware(self, what, timeout_s):
        """The hardware states once what(states) holds, or the last seen."""
        deadline = time.monotonic() + timeout_s
        states = {}
        while time.monotonic() < deadline:
            states = self.hardware_states()
            if what(states):
                return states
            time.sleep(0.1)
        return states

    def ensure_dashboard_controller_active(self):
        r = self.call(ListControllers, "/controller_manager/list_controllers", ListControllers.Request())
        now = {c.name: c.state for c in r.controller}.get(CONTROLLER.lstrip("/"))
        if now == "active":
            return True
        req = SwitchController.Request()
        req.activate_controllers = [CONTROLLER.lstrip("/")]
        req.strictness = SwitchController.Request.STRICT
        return self.call(SwitchController, "/controller_manager/switch_controller", req).ok

    def check(self, what, ok, detail=""):
        print(f"{'ok  ' if ok else 'FAIL'} {what}{': ' + str(detail) if detail != '' else ''}")
        if not ok:
            self.failures.append(what)
        return ok


def only_loopback():
    """True only where the one network is loopback: no other host's node can be reached."""
    try:
        return sorted(os.listdir("/sys/class/net")) == ["lo"]
    except OSError:
        return False


def reconnect(node):
    """The LAN unplugged and plugged back (2026-12-24, nova2s reconnect contract): the fake is
    stopped (SIGSTOP: it still listens, sends nothing, as an unplugged controller), then goes on
    (SIGCONT). Both hardware components go to ERROR and so unconfigured, configuring them fails
    while it is silent (and they stay unconfigured, never finalized), and once it sends again the
    supervisor's order brings them back: the dashboard, then the arm to inactive."""
    fake = int(os.environ["NOVA2S_FAKE_PID"])
    unconfigured = ("unconfigured",)
    os.kill(fake, signal.SIGSTOP)
    try:
        states = node.wait_hardware(
            lambda s: s.get("nova2s") in unconfigured and s.get("nova2s_dashboard") in unconfigured, 10.0)
        node.check("both components unconfigured after the stream fell silent",
                   states.get("nova2s") in unconfigured and states.get("nova2s_dashboard") in unconfigured,
                   states)
        ok = node.hardware("nova2s_dashboard", True, 20.0)
        node.check("the dashboard is not configured while the stream is silent", not ok)
        ok = node.hardware("nova2s", False, 20.0)
        node.check("the arm is not configured while the stream is silent", not ok)
        states = node.hardware_states()
        node.check("both still unconfigured (not finalized): they can be tried again",
                   states.get("nova2s") in unconfigured and states.get("nova2s_dashboard") in unconfigured,
                   states)
    finally:
        os.kill(fake, signal.SIGCONT)
    node.check("the dashboard configured and activated again", node.hardware("nova2s_dashboard", True, 20.0))
    # Back first, the dashboard says why the arm went (2026-12-25): a lost connection, which is
    # the one case the supervisor reconnects the arm by itself.
    node.check("the dashboard controller active before the arm", node.ensure_dashboard_controller_active())
    s = node.wait_safety(lambda m: m.arm_fault_kind != SafetyState.ARM_FAULT_NONE, 10.0)
    node.check("safety_state says the arm went for a lost connection",
               s is not None and s.arm_fault_kind == SafetyState.ARM_FAULT_COMMUNICATION,
               f"arm_fault_kind={s.arm_fault_kind}" if s is not None else "none")
    node.check("the arm configured again, to inactive", node.hardware("nova2s", False, 20.0))
    s = node.wait_safety(lambda m: m.arm_fault_kind == SafetyState.ARM_FAULT_NONE, 10.0)
    node.check("and the kind is cleared once the arm is configured", s is not None)
    states = node.hardware_states()
    node.check("dashboard active and arm inactive",
               states.get("nova2s_dashboard") == "active" and states.get("nova2s") == "inactive", states)
    node.check("the dashboard controller active", node.ensure_dashboard_controller_active())
    s = node.wait_safety(lambda m: m.fresh and m.readable, 10.0)
    node.check("safety_state fresh again", s is not None,
               f"mode={s.robot_mode}" if s is not None else "none")
    node.expect("read_input after the reconnect",
                node.call(ReadSignal, CONTROLLER + "/read_input", ReadSignal.Request(terminal=1)).result,
                DashboardResult.DONE)
    node.expect("enable after the reconnect", node.power("enable"), DashboardResult.DONE)
    node.check("the arm activates again on the new connection", node.arm(True))
    node.check("and deactivates", node.arm(False))


def main():
    # Checked here too, not only in check-dashboard-services.sh: run on its own, this still
    # refuses where a real arm's dashboard could answer (Codex, on #2 to #4 together, round 10).
    if not only_loopback():
        print("refusing: a network besides loopback (run it through tools/check-dashboard-services.sh)",
              file=sys.stderr)
        return 2
    rclpy.init()
    node = Check()
    try:
        deadline = time.monotonic() + 15.0
        while node.safety is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.safety is None:
            node.failures.append("safety_state was never published")
        else:
            s = node.safety
            print(f"safety_state: fresh={s.fresh} mode={s.robot_mode} raw={s.safety_state_raw} "
                  f"readable={s.readable} protective_stop={s.protective_stop}")
            if not (s.fresh and s.readable and not s.protective_stop and s.robot_mode == 5):
                node.failures.append("safety_state did not say a fresh, enabled, unstopped arm")
            # No alarm: no numbers claimed.
            if s.alarm_ids_known or list(s.alarm_ids):
                node.failures.append("safety_state claimed alarm numbers without an alarm")
            # The fake's tool and load (FakeNova2s::Tool's defaults), as the packet said them.
            got = (s.tool_known, s.tool_index, list(s.tool_position_mm), list(s.tool_rotation_deg),
                   s.payload_mass_kg, list(s.payload_cog_mm))
            want = (True, 1, [1.5, -2.25, 120.0], [10.5, -20.25, 90.0], 0.75, [4.5, -5.25, 35.0])
            ok = got == want
            print(f"{'ok  ' if ok else 'FAIL'} tool and load in safety_state: {got}")
            if not ok:
                node.failures.append(f"safety_state did not say the fake's tool and load {want}: {got}")

        # The arm starts inactive: the dashboard may speak.
        node.expect("disable", node.power("disable"), DashboardResult.DONE)
        node.expect("disable again (not from ENABLE)", node.power("disable"), DashboardResult.WRONG_STATE)
        node.expect("clear with no alarm", node.power("clear_error"), DashboardResult.WRONG_STATE)
        # Already in TCP/IP mode (the fake is): nothing to send, and said done (2026-12-22).
        node.expect("request_control while in TCP/IP mode", node.power("request_control"), DashboardResult.DONE)
        node.expect("start_drag while disabled", node.power("start_drag"), DashboardResult.WRONG_STATE)
        activated = node.arm(True)
        print(f"{'ok  ' if not activated else 'FAIL'} activating a disabled arm is refused: {not activated}")
        if activated:
            node.failures.append("a disabled arm was activated")
        node.expect("enable", node.power("enable"), DashboardResult.DONE)
        node.expect("request_control while enabled", node.power("request_control"), DashboardResult.WRONG_STATE)
        node.expect("start_drag", node.power("start_drag"), DashboardResult.DONE)
        node.expect("stop_drag", node.power("stop_drag"), DashboardResult.DONE)
        node.expect("stop_drag again (not in drag)", node.power("stop_drag"), DashboardResult.WRONG_STATE)

        req = SetOutput.Request(terminal=2, level=True)
        node.expect("set_output 2 on", node.call(SetOutput, CONTROLLER + "/set_output", req).result,
                    DashboardResult.DONE)
        r = node.call(ReadSignal, CONTROLLER + "/read_output", ReadSignal.Request(terminal=2)).result
        node.expect("read_output 2", r, DashboardResult.DONE)
        if r.value != 1.0:
            node.failures.append("read_output 2 did not read 1")
        node.expect("read_input 9 (outside the cell's 8)",
                    node.call(ReadSignal, CONTROLLER + "/read_input", ReadSignal.Request(terminal=9)).result,
                    DashboardResult.INVALID)

        # The arm servoing: the dashboard sends nothing but a read, and that only while the arm is
        # at rest with nothing of its own queued (no controller claims the arm here, so it is).
        ok = node.arm(True)
        print(f"{'ok  ' if ok else 'FAIL'} activating the enabled arm: {ok}")
        if not ok:
            node.failures.append("the enabled arm did not activate")
        node.expect("disable while servoing", node.power("disable"), DashboardResult.ARM_SERVOING)
        node.expect("set_output while servoing",
                    node.call(SetOutput, CONTROLLER + "/set_output", SetOutput.Request(terminal=2, level=False)).result,
                    DashboardResult.ARM_SERVOING)
        node.expect("read_input while servoing, at rest",
                    node.call(ReadSignal, CONTROLLER + "/read_input", ReadSignal.Request(terminal=1)).result,
                    DashboardResult.DONE)
        r = node.call(ReadSignal, CONTROLLER + "/read_output", ReadSignal.Request(terminal=2)).result
        node.expect("read_output while servoing, at rest", r, DashboardResult.DONE)
        if r.value != 1.0:
            node.failures.append("read_output 2 while servoing did not read 1")
        ok = node.arm(False)
        print(f"{'ok  ' if ok else 'FAIL'} deactivating the arm: {ok}")
        if not ok:
            node.failures.append("the arm did not deactivate")
        node.expect("disable after the arm stopped", node.power("disable"), DashboardResult.DONE)

        # An alarm on the fake (SIGUSR1): its numbers reach ~/safety_state as the controller said
        # them, in order and a repeated one kept; after the clear, none.
        os.kill(int(os.environ["NOVA2S_FAKE_PID"]), signal.SIGUSR1)
        expected_ids = [22, 7, 22]  # NOVA2S_FAKE_ERROR_ID_REPLY in check-dashboard-services.sh
        s = node.wait_safety(lambda m: m.alarm and m.alarm_ids_known, 10.0)
        got = list(s.alarm_ids) if s else None
        ok = s is not None and got == expected_ids
        print(f"{'ok  ' if ok else 'FAIL'} alarm numbers in safety_state: {got}")
        if not ok:
            node.failures.append(f"safety_state did not say the alarm numbers {expected_ids}: {got}")
        node.expect("clear the alarm", node.power("clear_error"), DashboardResult.DONE)
        s = node.wait_safety(lambda m: not m.alarm, 10.0)
        ok = s is not None and not s.alarm_ids_known and list(s.alarm_ids) == []
        print(f"{'ok  ' if ok else 'FAIL'} no alarm numbers after the clear: "
              f"{(s.alarm_ids_known, list(s.alarm_ids)) if s else None}")
        if not ok:
            node.failures.append("safety_state still said alarm numbers after the clear")

        # A tool number that is not finite (SIGUSR2: Tool[0] NaN): the packet still counts,
        # the tool and the load say nothing.
        os.kill(int(os.environ["NOVA2S_FAKE_PID"]), signal.SIGUSR2)
        s = node.wait_safety(lambda m: m.fresh and not m.tool_known, 10.0)
        ok = (s is not None and s.tool_index == 0 and list(s.tool_position_mm) == [0.0] * 3
              and list(s.tool_rotation_deg) == [0.0] * 3 and s.payload_mass_kg == 0.0
              and list(s.payload_cog_mm) == [0.0] * 3)
        print(f"{'ok  ' if ok else 'FAIL'} an unreadable tool reads as not known: "
              f"{(s.tool_known, s.tool_index, list(s.tool_position_mm)) if s else None}")
        if not ok:
            node.failures.append("safety_state said a tool with a number that is not finite")

        reconnect(node)
    except Exception as e:  # noqa: BLE001 - the check reports, never hides
        node.failures.append(str(e))
    print("FAILURES: " + ", ".join(node.failures) if node.failures else "ALL OK")
    node.destroy_node()
    rclpy.shutdown()
    return 1 if node.failures else 0


if __name__ == "__main__":
    sys.exit(main())
