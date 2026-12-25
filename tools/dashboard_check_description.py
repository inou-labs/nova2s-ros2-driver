#!/usr/bin/env python3
"""Prints the robot description for check-dashboard-services.sh: the arm and the dashboard
of ONE fake Nova 2s on 127.0.0.1, sharing its command port. Test values, not a cell's.

    dashboard_check_description.py <dashboard_port> <feedback_port> [--without-alarm-ids]

--without-alarm-ids: as a description written before the alarm numbers were added (no
alarm_ids_known, alarm_id_count, alarm_id_1..32, nor the tool and load interfaces of
2026-12-24), which must still start."""
import sys

dp, fp = sys.argv[1], sys.argv[2]
common = {"robot_ip": "127.0.0.1", "dashboard_port": dp, "feedback_port": fp,
          "connect_timeout_ms": "2000", "stale_after_ms": "50"}
arm = dict(common, read_only="false", servo_period_ms="40", servo_aheadtime="50", servo_gain="500",
           max_queued_servo="2", max_joint_velocity_deg_s="30", at_rest_below_deg_s="0.5",
           reply_timeout_ms="40", stop_timeout_ms="1000")
dash = dict(common, reply_timeout_ms="200", power_timeout_ms="1000", at_rest_below_deg_s="0.5",
            outputs="8", inputs="8")


def params(d):
    return "".join(f'<param name="{k}">{v}</param>' for k, v in d.items())


chain = '<link name="base_link"/>'
joints = ""
for i in range(1, 7):
    parent = "base_link" if i == 1 else f"link{i - 1}"
    chain += (f'<link name="link{i}"/><joint name="joint{i}" type="revolute"><parent link="{parent}"/>'
              f'<child link="link{i}"/><axis xyz="0 0 1"/>'
              '<limit lower="-6.28" upper="6.28" effort="1" velocity="1"/></joint>')
    joints += (f'<joint name="joint{i}"><param name="controller_axis">{i}</param>'
               '<param name="direction">1</param><param name="min_deg">-150</param>'
               '<param name="max_deg">150</param><command_interface name="position"/>'
               '<state_interface name="position"/><state_interface name="velocity"/></joint>')
# What the dashboard exports, declared as a description should (nova2s_driver/README.md).
commands = ["request_kind", "request_terminal", "request_value", "request_seq"]
states = ["robot_mode", "enable_status", "running_status", "error_status", "collision_state",
          "safety_state", "feedback_age_ms", "request_done", "request_result", "request_value",
          "request_error_id", "request_busy"]
if "--without-alarm-ids" not in sys.argv[3:]:
    states += ["alarm_ids_known", "alarm_id_count"] + [f"alarm_id_{i}" for i in range(1, 33)]
    states += ["tool_index", "tool_x_mm", "tool_y_mm", "tool_z_mm", "tool_rx_deg", "tool_ry_deg",
               "tool_rz_deg", "payload_mass_kg", "payload_cog_x_mm", "payload_cog_y_mm",
               "payload_cog_z_mm", "arm_fault_kind", "arm_stop_unconfirmed"]
gpio = ('<gpio name="nova2s_dashboard">'
        + "".join(f'<command_interface name="{n}"/>' for n in commands)
        + "".join(f'<state_interface name="{n}"/>' for n in states) + '</gpio>')
print(f'<?xml version="1.0"?><robot name="fake_nova2s">{chain}'
      f'<ros2_control name="nova2s" type="system"><hardware>'
      f'<plugin>nova2s_driver/Nova2sSystem</plugin>{params(arm)}</hardware>{joints}</ros2_control>'
      f'<ros2_control name="nova2s_dashboard" type="system"><hardware>'
      f'<plugin>nova2s_driver/Nova2sDashboard</plugin>{params(dash)}</hardware>{gpio}</ros2_control>'
      '</robot>')
