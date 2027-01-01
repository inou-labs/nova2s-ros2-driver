#include <gtest/gtest.h>

#include "description.hpp"
#include "nova2s_driver/config.hpp"

using namespace nova2s_driver;

TEST(Config, ReadsACompleteDescription)
{
  std::string why;
  auto c = parse_config(
    description(commanding_params(1, 2), {6, 5, 4, 3, 2, 1}), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_FALSE(c->read_only);
  EXPECT_EQ(c->servo_period_ms, 40);
  EXPECT_EQ(c->joints[0].controller_axis, 5u);
  EXPECT_EQ(c->dashboard_port, 1);
}

// The sign was the correction for Dobot's reversed URDF. A file that still carries it would turn
// the arm the wrong way with the corrected one, so it must not start.
TEST(Config, RefusesASignLeftFromBefore)
{
  auto info = description(commanding_params(1, 2));
  std::string why;
  for (const char * same : {"1", "1.0"}) {
    info.joints[1].parameters["direction"] = same;
    EXPECT_TRUE(parse_config(info, &why)) << why;
  }
  for (const char * old : {"-1", "0", ""}) {
    info.joints[1].parameters["direction"] = old;
    EXPECT_FALSE(parse_config(info, &why)) << old;
    EXPECT_NE(why.find("direction"), std::string::npos) << why;
  }
}

// Dobot's own URDF: with it every planner computes a mirrored arm, read only or not.
TEST(Config, RefusesAUrdfThatTurnsAJointTheWrongWay)
{
  const std::string right = "<axis xyz=\"0 0 1\"/>";
  for (const char * wrong : {"<axis xyz=\"0 0 -1\"/>", "<axis xyz=\"0 1 0\"/>",
      "<axis xyz=\"0 0 1 -1\"/>", ""})
  {
    auto info = description(commanding_params(1, 2));
    const auto at = info.original_xml.rfind(right);  // joint6 alone
    ASSERT_NE(at, std::string::npos);
    info.original_xml.replace(at, right.size(), wrong);
    std::string why;
    EXPECT_FALSE(parse_config(info, &why)) << wrong;
    EXPECT_NE(why.find("joint6"), std::string::npos) << why;
    EXPECT_NE(why.find("0 0 1"), std::string::npos) << why;
  }
  // Read only too: it would show a mirrored arm.
  auto params = commanding_params(1, 2);
  params["read_only"] = "true";
  auto info = description(params, {1, 2, 3, 4, 5, 6}, true, false);
  std::string why;
  EXPECT_TRUE(parse_config(info, &why)) << why;
  info.original_xml.replace(info.original_xml.find(right), right.size(), "<axis xyz=\"0 0 -1\"/>");
  EXPECT_FALSE(parse_config(info, &why));
  info = description(commanding_params(1, 2));
  info.original_xml.replace(info.original_xml.find("revolute"), 8, "prismatic");
  EXPECT_FALSE(parse_config(info, &why));
  EXPECT_NE(why.find("revolute"), std::string::npos) << why;
  info = description(commanding_params(1, 2));
  info.original_xml.clear();
  EXPECT_FALSE(parse_config(info, &why));
}

TEST(Config, HasNoDefaultForWhatTheVendorDoesNotPublish)
{
  for (const char * key :
    {"robot_ip", "read_only", "servo_period_ms", "servo_aheadtime", "servo_gain",
      "max_queued_servo", "at_rest_below_deg_s",
      "reply_timeout_ms", "stale_after_ms", "stop_timeout_ms", "connect_timeout_ms"})
  {
    auto params = commanding_params(1, 2);
    params.erase(key);
    std::string why;
    EXPECT_FALSE(parse_config(description(params), &why)) << key;
    EXPECT_NE(why.find(key), std::string::npos) << why;
  }
}

TEST(Config, TheLongestStepComesFromTheUrdf)
{
  std::string why;
  auto c = parse_config(description(commanding_params(1, 2)), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_NEAR(c->largest_step_deg_s, 30.0, 1e-9);
  EXPECT_FALSE(c->old_velocity_setting);

  // The fastest joint's, and a file from before changes nothing but is noticed.
  const std::string slow = "velocity=\"0.3490658503988659\"";
  auto params = commanding_params(1, 2);
  params["max_joint_velocity_deg_s"] = "68";
  auto info = description(params);
  info.original_xml.replace(
    info.original_xml.rfind(slow), slow.size(), "velocity=\"2.356194490192345\"");
  c = parse_config(info, &why);
  ASSERT_TRUE(c) << why;
  EXPECT_NEAR(c->largest_step_deg_s, 1.5 * 135.0, 1e-9);
  EXPECT_TRUE(c->old_velocity_setting);

  // As the xacro writes it when the file does not say it.
  params["max_joint_velocity_deg_s"] = "";
  c = parse_config(description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_FALSE(c->old_velocity_setting);
}

TEST(Config, CommandingNeedsTheUrdfsVelocityLimit)
{
  const std::string said = "velocity=\"0.3490658503988659\"";
  for (const char * bad : {"velocity=\"0\"", "velocity=\"-1\"", "velocity=\"135\"", "velocity=\"nan\"", "velocity=\"inf\"",
      "velocity=\"fast\"", ""})
  {
    auto info = description(commanding_params(1, 2));
    info.original_xml.replace(info.original_xml.rfind(said), said.size(), bad);
    std::string why;
    EXPECT_FALSE(parse_config(info, &why)) << bad;
    EXPECT_NE(why.find("joint6"), std::string::npos) << why;
    EXPECT_NE(why.find("usable velocity limit"), std::string::npos) << why;
  }
  // Read only commands nothing, so it needs none.
  auto params = commanding_params(1, 2);
  params["read_only"] = "true";
  auto info = description(params, {1, 2, 3, 4, 5, 6}, true, false);
  info.original_xml.replace(info.original_xml.rfind(said), said.size(), "velocity=\"0\"");
  std::string why;
  EXPECT_TRUE(parse_config(info, &why)) << why;
}

TEST(Config, CommandingNeedsEachJointsTravel)
{
  auto info = description(commanding_params(1, 2));
  info.joints[3].parameters.erase("max_deg");
  std::string why;
  EXPECT_FALSE(parse_config(info, &why));
  EXPECT_NE(why.find("max_deg"), std::string::npos) << why;
  info = description(commanding_params(1, 2));
  info.joints[0].parameters["min_deg"] = "200";
  EXPECT_FALSE(parse_config(info, &why));
  EXPECT_NE(why.find("below"), std::string::npos) << why;
}

TEST(Config, RefusesAPlaceholder)
{
  auto params = commanding_params(1, 2);
  params["robot_ip"] = "FILL_IN_the_controller_address";
  std::string why;
  EXPECT_FALSE(parse_config(description(params), &why));
  EXPECT_NE(why.find("FILL_IN"), std::string::npos);
}

TEST(Config, ReadOnlyNeedsNoMotionSettings)
{
  ParamMap params{
    {"robot_ip", "127.0.0.1"}, {"read_only", "true"}, {"stale_after_ms", "50"},
    {"connect_timeout_ms", "2000"}};
  std::string why;
  auto c = parse_config(
    description(params, {1, 2, 3, 4, 5, 6}, true, false), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_TRUE(c->read_only);
  // A read-only description that still declares something to command is refused.
  EXPECT_FALSE(parse_config(description(params), &why));
  EXPECT_NE(why.find("read_only"), std::string::npos) << why;
}

TEST(Config, CommandingNeedsThePositionCommandInterface)
{
  std::string why;
  EXPECT_FALSE(
    parse_config(
      description(
        commanding_params(1, 2), {1, 2, 3, 4, 5, 6}, true, false), &why));
  EXPECT_NE(why.find("position"), std::string::npos) << why;
}

TEST(Config, RefusesABadJointMap)
{
  std::string why;
  EXPECT_FALSE(parse_config(description(commanding_params(1, 2), {1, 1, 3, 4, 5, 6}), &why));
  EXPECT_NE(why.find("used twice"), std::string::npos);
  EXPECT_FALSE(parse_config(description(commanding_params(1, 2), {1, 2, 3, 4, 5, 7}), &why));
}

TEST(Config, RefusesServoJValuesOutsideTheVendorsRanges)
{
  auto params = commanding_params(1, 2);
  params["servo_gain"] = "100";
  std::string why;
  EXPECT_FALSE(parse_config(description(params), &why));
  params = commanding_params(1, 2);
  params["servo_period_ms"] = "2";
  EXPECT_FALSE(parse_config(description(params), &why));
}

TEST(Config, NeedsVelocityState)
{
  std::string why;
  EXPECT_FALSE(
    parse_config(
      description(commanding_params(1, 2), {1, 2, 3, 4, 5, 6}, false),
      &why));
}

TEST(Config, IdleStaleAfterMsIsFiveHundredWhenLeftOutAndNeverBelowStaleAfterMs)
{
  std::string why;
  auto params = commanding_params(1, 2);
  auto c = parse_config(description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_EQ(c->stale_after_ms, 50);
  EXPECT_EQ(c->idle_stale_after_ms, 500);
  // Written empty, as the xacro writes a key the hardware file does not have: the same.
  params["idle_stale_after_ms"] = "";
  c = parse_config(description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_EQ(c->idle_stale_after_ms, 500);
  params["idle_stale_after_ms"] = "200";
  c = parse_config(description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_EQ(c->idle_stale_after_ms, 200);
  params["idle_stale_after_ms"] = "50";  // equal is allowed
  EXPECT_TRUE(parse_config(description(params), &why)) << why;
  params["idle_stale_after_ms"] = "49";
  EXPECT_FALSE(parse_config(description(params), &why));
  EXPECT_NE(why.find("below stale_after_ms"), std::string::npos) << why;
  params["idle_stale_after_ms"] = "5001";
  EXPECT_FALSE(parse_config(description(params), &why));
  EXPECT_NE(why.find("idle_stale_after_ms"), std::string::npos) << why;
  params["idle_stale_after_ms"] = "FILL_IN";
  EXPECT_FALSE(parse_config(description(params), &why));
  // Left out with a long stale_after_ms: never below it (Codex, on #13).
  params = commanding_params(1, 2);
  params["stale_after_ms"] = "800";
  c = parse_config(description(params), &why);
  ASSERT_TRUE(c) << why;
  EXPECT_EQ(c->idle_stale_after_ms, 800);
  // Read only reads it too.
  ParamMap read_only{
    {"robot_ip", "127.0.0.1"}, {"read_only", "true"}, {"stale_after_ms", "100"},
    {"idle_stale_after_ms", "80"}, {"connect_timeout_ms", "2000"}};
  EXPECT_FALSE(
    parse_config(
      description(read_only, {1, 2, 3, 4, 5, 6}, true, false), &why));
  EXPECT_NE(why.find("below stale_after_ms"), std::string::npos) << why;
}
