#include "nova2s_driver/config.hpp"

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <sstream>

#include "nova2s_driver/dashboard.hpp"
#include "nova2s_driver/nova2s_dashboard.hpp"

namespace nova2s_driver
{

namespace
{
using Params = std::unordered_map<std::string, std::string>;

struct Reader
{
  const Params & params;
  std::string where;
  std::string problem;

  std::optional<std::string> text(const std::string & key)
  {
    auto it = params.find(key);
    if (it == params.end() || it->second.empty()) {
      fail(key + " is required and has no default");
      return std::nullopt;
    }
    if (it->second.rfind("FILL_IN", 0) == 0) {
      fail(key + " still says " + it->second);
      return std::nullopt;
    }
    return it->second;
  }

  std::optional<double> number(const std::string & key, double low, double high)
  {
    auto t = text(key);
    if (!t) {return std::nullopt;}
    auto n = parse_number(*t);
    if (!n) {
      fail(key + " is not a number: \"" + *t + "\"");
      return std::nullopt;
    }
    if (*n < low || *n > high) {
      fail(key + " is " + *t + ", outside [" + trim_number(low) + ", " + trim_number(high) + "]");
      return std::nullopt;
    }
    return n;
  }

  std::optional<int> integer(const std::string & key, int low, int high)
  {
    auto n = number(key, low, high);
    if (!n) {return std::nullopt;}
    if (std::floor(*n) != *n) {
      fail(key + " must be a whole number");
      return std::nullopt;
    }
    return static_cast<int>(*n);
  }

  // A whole number that may be left out (absent or empty, as the xacro writes a key the
  // hardware file does not have): `fallback` then.
  std::optional<int> integer_or(const std::string & key, int low, int high, int fallback)
  {
    auto it = params.find(key);
    if (it == params.end() || it->second.empty()) {return fallback;}
    return integer(key, low, high);
  }

  // idle_stale_after_ms: how old a packet may be while nothing is commanded. Not below
  // stale_after_ms, the bound while commanding (2026-12-24, nova2s reconnect contract).
  int idle_stale(int stale_after_ms)
  {
    // Left out: never below stale_after_ms either, so a description with a long
    // stale_after_ms (up to 1000) loads as it did (Codex, on #13).
    auto v = integer_or(
      "idle_stale_after_ms", 9, kMaxIdleStaleMs, std::max(kDefaultIdleStaleMs, stale_after_ms));
    if (!v) {return 0;}
    if (problem.empty() && *v < stale_after_ms) {
      fail(
        "idle_stale_after_ms is " + std::to_string(*v) + ", below stale_after_ms (" +
        std::to_string(stale_after_ms) + ")");
      return 0;
    }
    return *v;
  }

  std::optional<bool> boolean(const std::string & key)
  {
    auto t = text(key);
    if (!t) {return std::nullopt;}
    if (*t == "true" || *t == "True") {return true;}
    if (*t == "false" || *t == "False") {return false;}
    fail(key + " must be true or false, not \"" + *t + "\"");
    return std::nullopt;
  }

  std::uint16_t port(const std::string & key, std::uint16_t vendor_default)
  {
    auto it = params.find(key);
    if (it == params.end() || it->second.empty()) {return vendor_default;}
    auto n = parse_number(it->second);
    if (!n || *n < 1 || *n > 65535 || std::floor(*n) != *n) {
      fail(key + " is not a port: \"" + it->second + "\"");
      return vendor_default;
    }
    return static_cast<std::uint16_t>(*n);
  }

  void fail(const std::string & what)
  {
    if (problem.empty()) {problem = where + what;}
  }

  static std::string trim_number(double v)
  {
    std::string s = std::to_string(v);
    s.erase(s.find_last_not_of('0') + 1);
    if (!s.empty() && s.back() == '.') {s.pop_back();}
    return s;
  }
};

const tinyxml2::XMLElement * urdf_joint(
  const tinyxml2::XMLDocument & urdf, const std::string & name)
{
  const auto * robot = urdf.RootElement();
  const auto * joint = robot ? robot->FirstChildElement("joint") : nullptr;
  while (joint && !joint->Attribute("name", name.c_str())) {
    joint = joint->NextSiblingElement("joint");
  }
  return joint;
}

// The URDF's velocity limit of this joint, in deg/s, or nothing when it does not say a usable
// one (Dobot's own file says 0; more than a turn a second is degrees written as radians).
std::optional<double> velocity_limit_deg_s(
  const tinyxml2::XMLDocument & urdf, const std::string & name)
{
  const auto * joint = urdf_joint(urdf, name);
  const auto * limit = joint ? joint->FirstChildElement("limit") : nullptr;
  const char * velocity = limit ? limit->Attribute("velocity") : nullptr;
  const auto rad_s = velocity ? parse_number(velocity) : std::nullopt;
  if (!rad_s || *rad_s <= 0.0 || *rad_s > 2.0 * M_PI) {return std::nullopt;}
  return *rad_s * 180.0 / M_PI;
}

// Why the URDF does not turn this joint the way the controller counts it, or empty. The driver
// hands angles across unchanged, so a URDF with Dobot's own axes (0 0 -1) would have every
// planner compute the motion of a mirrored arm, and nothing later could notice.
std::string axis_problem(const tinyxml2::XMLDocument & urdf, const std::string & name)
{
  const auto * joint = urdf_joint(urdf, name);
  if (!joint) {return "is not a joint of the URDF";}
  if (!joint->Attribute("type", "revolute")) {return "is not a revolute joint in the URDF";}
  const auto * axis = joint->FirstChildElement("axis");
  const char * xyz = axis ? axis->Attribute("xyz") : nullptr;
  double x = 0.0, y = 0.0, z = 0.0;
  if (xyz) {
    std::istringstream in{xyz};
    in >> x >> y >> z;
    std::string rest;
    const bool three_numbers = in && !(in >> rest);
    if (three_numbers && std::abs(x) < 1e-6 && std::abs(y) < 1e-6 && std::abs(z - 1.0) < 1e-6) {
      return "";
    }
  }
  return "turns about \"" + std::string(xyz ? xyz : "") + "\" in the URDF, and the real Nova 2s "
         "turns about 0 0 1 (Dobot's own URDF says 0 0 -1, the wrong way)";
}
}  // namespace

std::optional<DriverConfig> parse_config(
  const hardware_interface::HardwareInfo & info, std::string * why)
{
  auto refuse = [why](const std::string & reason) -> std::optional<DriverConfig> {
      if (why) {*why = reason;}
      return std::nullopt;
    };

  if (info.joints.size() != 6) {
    return refuse(
      "a Nova 2s has six joints and the description declares " +
      std::to_string(info.joints.size()));
  }

  DriverConfig c;
  Reader hw{info.hardware_parameters, "<hardware> ", ""};
  if (auto v = hw.text("robot_ip")) {c.robot_ip = *v;}
  c.dashboard_port = hw.port("dashboard_port", 29999);
  c.feedback_port = hw.port("feedback_port", 30004);
  if (auto v = hw.boolean("read_only")) {c.read_only = *v;}
  if (auto v = hw.integer("stale_after_ms", 9, 1000)) {c.stale_after_ms = *v;}
  if (auto v = hw.integer("connect_timeout_ms", 100, 30000)) {c.connect_timeout_ms = *v;}
  c.idle_stale_after_ms = hw.idle_stale(c.stale_after_ms);

  if (!c.read_only) {
    // ServoJ's own ranges (interface document §3.91), and t >= 0.004 s.
    if (auto v = hw.integer("servo_period_ms", 8, 1000)) {c.servo_period_ms = *v;}
    if (auto v = hw.number("servo_aheadtime", 20.0, 100.0)) {c.servo_aheadtime = *v;}
    if (auto v = hw.number("servo_gain", 200.0, 1000.0)) {c.servo_gain = *v;}
    if (auto v = hw.integer("max_queued_servo", 1, 10)) {
      c.max_queued_servo = static_cast<std::uint64_t>(*v);
    }
    // Not a setting since 2027-01-02: the URDF's velocity limit decides (below). A file from
    // before may still say it, and the xacro writes it empty when the file does not.
    const auto old_limit = hw.params.find("max_joint_velocity_deg_s");
    c.old_velocity_setting = old_limit != hw.params.end() && !old_limit->second.empty();
    if (auto v = hw.number("at_rest_below_deg_s", 0.001, 10.0)) {c.at_rest_below_deg_s = *v;}
    if (auto v = hw.integer("reply_timeout_ms", 1, 1000)) {c.reply_timeout_ms = *v;}
    if (auto v = hw.integer("stop_timeout_ms", 100, 10000)) {c.stop_timeout_ms = *v;}
  }
  if (!hw.problem.empty()) {return refuse(hw.problem);}

  tinyxml2::XMLDocument urdf;
  if (urdf.Parse(info.original_xml.c_str()) != tinyxml2::XML_SUCCESS) {
    return refuse("the description's URDF cannot be read, so the joints' axes are unknown");
  }
  std::set<std::size_t> axes;
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & joint = info.joints[i];
    Reader j{joint.parameters, "<joint name=\"" + joint.name + "\"> ", ""};
    auto axis = j.integer("controller_axis", 1, 6);
    if (!j.problem.empty()) {return refuse(j.problem);}
    const std::string turned = axis_problem(urdf, joint.name);
    if (!turned.empty()) {return refuse(j.where + turned);}
    // There is no sign to set (2026-12-30): the URDF turns each joint the way the controller
    // counts it. A file from before may still say 1. A -1 was the correction for Dobot's
    // reversed URDF: with the corrected one it would turn the arm the wrong way.
    const auto old_sign = joint.parameters.find("direction");
    const auto sign = old_sign == joint.parameters.end() ?
      std::optional<double>{1.0} : parse_number(old_sign->second);
    if (!sign || *sign != 1.0) {
      return refuse(
        j.where + "direction is no longer a setting (got \"" + old_sign->second + "\"): remove "
        "it, and use a URDF whose joint axes are 0 0 1");
    }
    if (!axes.insert(static_cast<std::size_t>(*axis)).second) {
      return refuse(j.where + "controller_axis " + std::to_string(*axis) + " is used twice");
    }
    c.joints[i] = JointMap{static_cast<std::size_t>(*axis - 1)};
    if (!c.read_only) {
      auto low = j.number("min_deg", -720.0, 720.0);
      auto high = j.number("max_deg", -720.0, 720.0);
      if (!j.problem.empty()) {return refuse(j.problem);}
      if (!(*low < *high)) {return refuse(j.where + "min_deg must be below max_deg");}
      c.joints[i].min_deg = *low;
      c.joints[i].max_deg = *high;
      const auto limit = velocity_limit_deg_s(urdf, joint.name);
      if (!limit) {
        return refuse(
          j.where + "has no usable velocity limit in the URDF (<limit velocity>, rad/s, above 0 "
          "and at most 6.28): how long a step may be is taken from it");
      }
      // The fastest joint's. Each joint's own limit is the supervisor's to hold.
      c.largest_step_deg_s = std::fmax(c.largest_step_deg_s, kStepMargin * *limit);
    }

    if (c.read_only) {
      // Read only offers nothing to command, and ros2_control insists that what the
      // description declares is what the hardware exports.
      if (!joint.command_interfaces.empty()) {
        return refuse(
          j.where + "declares a command interface, and read_only offers none (the xacro "
          "leaves it out when hardware_file says read_only: true)");
      }
    } else if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != "position")
    {
      return refuse(j.where + "needs exactly one command interface, position");
    }
    std::set<std::string> states;
    for (const auto & si : joint.state_interfaces) {states.insert(si.name);}
    if (states != std::set<std::string>{"position", "velocity"}) {
      return refuse(j.where + "must have exactly the position and velocity state interfaces");
    }
  }
  return c;
}

std::optional<DashboardConfig> parse_dashboard_config(
  const hardware_interface::HardwareInfo & info, std::string * why)
{
  auto refuse = [why](const std::string & reason) -> std::optional<DashboardConfig> {
      if (why) {*why = reason;}
      return std::nullopt;
    };
  if (!info.joints.empty() || !info.sensors.empty()) {
    return refuse("the dashboard has no joints or sensors; the arm is a component of its own");
  }
  DashboardConfig c;
  Reader hw{info.hardware_parameters, "<hardware> ", ""};
  if (auto v = hw.text("robot_ip")) {c.robot_ip = *v;}
  c.dashboard_port = hw.port("dashboard_port", 29999);
  c.feedback_port = hw.port("feedback_port", 30004);
  if (auto v = hw.integer("connect_timeout_ms", 100, 30000)) {c.connect_timeout_ms = *v;}
  if (auto v = hw.integer("reply_timeout_ms", 1, 1000)) {c.reply_timeout_ms = *v;}
  if (auto v = hw.integer("power_timeout_ms", 100, 10000)) {c.power_timeout_ms = *v;}
  if (auto v = hw.integer("stale_after_ms", 9, 1000)) {c.stale_after_ms = *v;}
  c.idle_stale_after_ms = hw.idle_stale(c.stale_after_ms);
  if (auto v = hw.number("at_rest_below_deg_s", 0.001, 10.0)) {c.at_rest_below_deg_s = *v;}
  // How many terminals the control box has is not published for the model, only per box.
  if (auto v = hw.integer("outputs", 0, 64)) {c.outputs = *v;}
  if (auto v = hw.integer("inputs", 0, 64)) {c.inputs = *v;}
  if (!hw.problem.empty()) {return refuse(hw.problem);}
  return c;
}

}  // namespace nova2s_driver
