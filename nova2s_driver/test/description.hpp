// A ros2_control description for the tests, written the way the xacro writes it.
#ifndef DESCRIPTION_HPP_
#define DESCRIPTION_HPP_

#include <map>
#include <string>

#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_info.hpp"

namespace nova2s_driver
{

using ParamMap = std::map<std::string, std::string>;

inline ParamMap commanding_params(int dashboard_port, int feedback_port)
{
  return {
    {"robot_ip", "127.0.0.1"},
    {"dashboard_port", std::to_string(dashboard_port)},
    {"feedback_port", std::to_string(feedback_port)},
    {"read_only", "false"},
    {"servo_period_ms", "40"},
    {"servo_aheadtime", "50"},
    {"servo_gain", "500"},
    {"max_queued_servo", "2"},
    {"at_rest_below_deg_s", "0.5"},
    {"reply_timeout_ms", "40"},
    {"stale_after_ms", "50"},
    {"stop_timeout_ms", "1000"},
    {"connect_timeout_ms", "2000"},
  };
}

// axes[i] for joint i+1.
inline hardware_interface::HardwareInfo description(
  const ParamMap & hardware, const int (&axes)[6] = {1, 2, 3, 4, 5, 6},
  bool velocity_state = true,
  bool command_interface = true)
{
  std::string urdf =
    "<?xml version=\"1.0\"?><robot name=\"nova2s\"><link name=\"base_link\"/>";
  // Jazzy's parser reads the URDF's own links and joints too (it refuses a description without them),
  // so the tests carry a bare chain. Its limits are wider than the ros2_control params' travel,
  // which is what the driver judges by.
  // Its velocity limit is 20 deg/s, so the longest step is 30 deg/s x t.
  for (int i = 0; i < 6; ++i) {
    const std::string n = std::to_string(i + 1);
    const std::string parent = i == 0 ? "base_link" : "link" + std::to_string(i);
    urdf += "<link name=\"link" + n + "\"/><joint name=\"joint" + n + "\" type=\"revolute\">"
      "<parent link=\"" + parent + "\"/><child link=\"link" + n + "\"/><axis xyz=\"0 0 1\"/>"
      "<limit lower=\"-6.28\" upper=\"6.28\" effort=\"1\" velocity=\"0.3490658503988659\"/></joint>";
  }
  urdf +=
    "<ros2_control name=\"nova2s\" type=\"system\"><hardware>"
    "<plugin>nova2s_driver/Nova2sSystem</plugin>";
  for (const auto & [k, v] : hardware) {urdf += "<param name=\"" + k + "\">" + v + "</param>";}
  urdf += "</hardware>";
  for (int i = 0; i < 6; ++i) {
    urdf += "<joint name=\"joint" + std::to_string(i + 1) + "\">"
      "<param name=\"controller_axis\">" + std::to_string(axes[i]) + "</param>"
      "<param name=\"min_deg\">-150</param><param name=\"max_deg\">150</param>" +
      std::string(command_interface ? "<command_interface name=\"position\"/>" : "") +
      "<state_interface name=\"position\"/>";
    if (velocity_state) {urdf += "<state_interface name=\"velocity\"/>";}
    urdf += "</joint>";
  }
  urdf += "</ros2_control></robot>";
  return hardware_interface::parse_control_resources_from_urdf(urdf).at(0);
}

}  // namespace nova2s_driver

#endif  // DESCRIPTION_HPP_
