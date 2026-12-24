#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "nova2s_driver/feedback.hpp"

using namespace nova2s_driver;

namespace
{
std::vector<std::uint8_t> packet(const Feedback & f)
{
  std::vector<std::uint8_t> bytes(kFeedbackBytes);
  encode_feedback(f, bytes.data());
  return bytes;
}

Feedback sample()
{
  Feedback f;
  f.robot_mode = 5;
  f.q_actual_deg = {10.0, -20.0, 30.0, -40.0, 50.0, -60.0};
  f.qd_actual_deg_s = {0.1, 0.2, 0.3, 0.4, 0.5, 0.6};
  f.enable_status = 1;
  f.robot_type = 162;
  f.current_command_id = 1234;
  return f;
}
}  // namespace

TEST(Feedback, ReadsTheFieldsAtTheVendorsOffsets)
{
  auto bytes = packet(sample());
  // The vendor's offsets, written independently of encode_feedback.
  double j1;
  std::memcpy(&j1, bytes.data() + 432, 8);
  EXPECT_DOUBLE_EQ(j1, 10.0);
  EXPECT_EQ(bytes[1031], 162);
  std::uint16_t size;
  std::memcpy(&size, bytes.data(), 2);
  EXPECT_EQ(size, 1440);

  std::string why;
  auto f = decode_feedback(bytes.data(), bytes.size(), &why);
  ASSERT_TRUE(f) << why;
  EXPECT_EQ(f->robot_mode, 5u);
  EXPECT_DOUBLE_EQ(f->q_actual_deg[5], -60.0);
  EXPECT_DOUBLE_EQ(f->qd_actual_deg_s[2], 0.3);
  EXPECT_EQ(f->robot_type, 162);
  EXPECT_EQ(f->current_command_id, 1234u);
}

TEST(Feedback, RefusesAPacketWithoutTheStructureCheck)
{
  auto bytes = packet(sample());
  bytes[48] ^= 0xff;
  std::string why;
  EXPECT_FALSE(decode_feedback(bytes.data(), bytes.size(), &why));
  EXPECT_NE(why.find("structure check"), std::string::npos);
}

TEST(Feedback, RefusesTheWrongDeclaredSizeAndShortInput)
{
  auto bytes = packet(sample());
  std::string why;
  EXPECT_FALSE(decode_feedback(bytes.data(), 1000, &why));
  bytes[0] = 0x00;
  EXPECT_FALSE(decode_feedback(bytes.data(), bytes.size(), &why));
}

TEST(Feedback, RefusesAnglesThatAreNotAngles)
{
  Feedback f = sample();
  f.q_actual_deg[3] = std::nan("");
  auto bytes = packet(f);
  std::string why;
  EXPECT_FALSE(decode_feedback(bytes.data(), bytes.size(), &why));
}

TEST(Feedback, FindsAPacketBoundaryInsideAStream)
{
  std::vector<std::uint8_t> stream(37, 0xaa);
  // A decoy: 1440 declared, no structure check.
  stream.push_back(0xa0);
  stream.push_back(0x05);
  auto p = packet(sample());
  stream.insert(stream.end(), p.begin(), p.end());
  EXPECT_EQ(find_feedback(stream.data(), stream.size()), 39);
  EXPECT_EQ(find_feedback(stream.data(), 39 + 1439), -1);
}

TEST(Feedback, ReadsTheToolAndTheLoadAtTheVendorsOffsets)
{
  Feedback f = sample();
  f.tool_index = -3;
  f.tool_position_mm = {1.5, -2.25, 120.0};
  f.tool_rotation_deg = {10.0, -20.0, 90.0};
  f.payload_mass_kg = 0.75;
  f.payload_cog_mm = {4.0, -5.0, 35.0};
  auto bytes = packet(f);
  // The vendor's offsets, written independently of encode_feedback.
  auto d = [&bytes](std::size_t at) {
      double v;
      std::memcpy(&v, bytes.data() + at, 8);
      return v;
    };
  EXPECT_EQ(static_cast<std::int8_t>(bytes[1013]), -3);
  EXPECT_DOUBLE_EQ(d(1248), 1.5);
  EXPECT_DOUBLE_EQ(d(1256), -2.25);
  EXPECT_DOUBLE_EQ(d(1264), 120.0);
  EXPECT_DOUBLE_EQ(d(1272), 10.0);
  EXPECT_DOUBLE_EQ(d(1280), -20.0);
  EXPECT_DOUBLE_EQ(d(1288), 90.0);
  EXPECT_DOUBLE_EQ(d(1168), 0.75);
  EXPECT_DOUBLE_EQ(d(1176), 4.0);
  EXPECT_DOUBLE_EQ(d(1184), -5.0);
  EXPECT_DOUBLE_EQ(d(1192), 35.0);

  std::string why;
  auto back = decode_feedback(bytes.data(), bytes.size(), &why);
  ASSERT_TRUE(back) << why;
  EXPECT_EQ(back->tool_index, -3);
  EXPECT_EQ(back->tool_position_mm, f.tool_position_mm);
  EXPECT_EQ(back->tool_rotation_deg, f.tool_rotation_deg);
  EXPECT_DOUBLE_EQ(back->payload_mass_kg, 0.75);
  EXPECT_EQ(back->payload_cog_mm, f.payload_cog_mm);
  EXPECT_TRUE(tool_and_load_finite(*back));
  // The other fields are where they were.
  EXPECT_DOUBLE_EQ(back->q_actual_deg[0], 10.0);
  EXPECT_EQ(back->current_command_id, 1234u);
}

TEST(Feedback, AToolNumberThatIsNotFiniteKeepsThePacketButNotTheTool)
{
  const double bad[] = {std::nan(""), INFINITY, -INFINITY};
  for (int field = 0; field < 10; ++field) {
    for (double b : bad) {
      Feedback f = sample();
      if (field < 3) {
        f.tool_position_mm[field] = b;
      } else if (field < 6) {
        f.tool_rotation_deg[field - 3] = b;
      } else if (field == 6) {
        f.payload_mass_kg = b;
      } else {
        f.payload_cog_mm[field - 7] = b;
      }
      auto bytes = packet(f);
      std::string why;
      auto back = decode_feedback(bytes.data(), bytes.size(), &why);
      ASSERT_TRUE(back) << "field " << field << ": " << why;
      EXPECT_FALSE(tool_and_load_finite(*back)) << "field " << field;
      EXPECT_DOUBLE_EQ(back->q_actual_deg[5], -60.0);
    }
  }
}
