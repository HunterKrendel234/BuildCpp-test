#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "px4_height.hpp"

namespace clover_core
{
namespace
{

// Payload words have the same layout as mavros_msgs/Mavlink on little-endian ARM64.
struct Packet
{
  static constexpr uint8_t MAVLINK_V20 = 253, FRAMING_OK = 1;
  uint32_t msgid;
  uint8_t len;
  std::vector<uint64_t> payload64;
  uint8_t magic{MAVLINK_V20}, framing_status{FRAMING_OK}, sysid{1}, compid{1};
  struct Header {std::string frame_id{"ep:1000"};} header{};

  template<typename T>
  void put(std::size_t offset, T value)
  {
    ASSERT_LE(offset + sizeof(value), payload64.size() * sizeof(uint64_t));
    auto * bytes = reinterpret_cast<unsigned char *>(payload64.data());
    std::memcpy(bytes + offset, &value, sizeof(value));
  }
};

Packet odometry()
{
  Packet packet{331, 232, std::vector<uint64_t>(29)};
  packet.payload64[0] = 0x100000001ULL;
  packet.payload64[2] = 0x3f800000bfa00000ULL;   // Down -1.25, quaternion w = 1
  packet.payload64[5] = 0x3f00000000000000ULL;   // body Down 0.5
  packet.put(104, 0.0025f);
  packet.payload64[28] = 0x08ff0c0100000000ULL;  // NED, FRD, count 255, autopilot
  return packet;
}

Packet range()
{
  return Packet{132, 14, {0x0190000000010001ULL, 0x0000011900000008ULL}};
}

TEST(Px4Height, ConvertsNedToEnuAndPreservesCounterRollover)
{
  auto packet = odometry();
  const auto sample = decode_px4_odometry(packet);
  ASSERT_TRUE(sample);
  EXPECT_EQ(sample->time_usec, 0x100000001ULL);
  EXPECT_DOUBLE_EQ(sample->z, 1.25);
  EXPECT_DOUBLE_EQ(sample->vz, -0.5);
  EXPECT_EQ(sample->reset_counter, 255);
  packet.put<uint8_t>(230, 0);
  const auto next = decode_px4_odometry(packet);
  ASSERT_TRUE(next);
  EXPECT_EQ(next->reset_counter, 0);
}

TEST(Px4Height, ProjectsAllThreeFrdVelocityComponents)
{
  auto packet = odometry();
  packet.put(20, 0.70710678f);
  packet.put(24, 0.70710678f);  // roll +90, body Right points Down
  packet.put(36, 1.0f);
  packet.put(40, 2.0f);
  const auto roll = decode_px4_odometry(packet);
  ASSERT_TRUE(roll);
  EXPECT_DOUBLE_EQ(roll->vz, -2.0);
  packet.put(24, 0.0f);
  packet.put(28, 0.70710678f);  // pitch +90, body Forward points Up
  const auto pitch = decode_px4_odometry(packet);
  ASSERT_TRUE(pitch);
  EXPECT_DOUBLE_EQ(pitch->vz, 1.0);
}

TEST(Px4Height, RejectsInvalidOdometryAndVisualLoopback)
{
  for (const auto offset : {16, 20, 24, 28, 32, 36, 40, 44, 60, 104}) {
    auto packet = odometry();
    packet.put(offset, std::numeric_limits<float>::quiet_NaN());
    EXPECT_FALSE(decode_px4_odometry(packet));
  }
  for (const auto offset : {228, 229, 231}) {
    auto packet = odometry();
    packet.put<uint8_t>(offset, 2);
    EXPECT_FALSE(decode_px4_odometry(packet));
  }
  auto packet = odometry();
  packet.put(20, 0.0f);
  EXPECT_FALSE(decode_px4_odometry(packet));
  packet.put(20, 2.0f);
  EXPECT_FALSE(decode_px4_odometry(packet));
  packet = odometry();
  packet.payload64[0] = 0;
  EXPECT_FALSE(decode_px4_odometry(packet));
  packet = odometry();
  packet.len = 233;
  packet.payload64.push_back(255);  // failed quality (-1)
  EXPECT_FALSE(decode_px4_odometry(packet));
  packet.put<uint8_t>(232, 100);
  EXPECT_TRUE(decode_px4_odometry(packet));
}

TEST(Px4Height, RequiresCorrectRouterEnvelopeAndPayloadLength)
{
  for (auto packet : {odometry(), range()}) {
    const auto decode = [](const Packet & p) {
        return p.msgid == 331 ? decode_px4_odometry(p).has_value() : decode_px4_range(p).has_value();
      };
    ASSERT_TRUE(decode(packet));
    auto wrong = packet;
    wrong.header.frame_id = "ep:1001";
    EXPECT_FALSE(decode(wrong));
    wrong = packet;
    wrong.magic = 254;
    EXPECT_FALSE(decode(wrong));
    wrong = packet;
    wrong.framing_status = 2;
    EXPECT_FALSE(decode(wrong));
    wrong = packet;
    wrong.sysid = 2;
    EXPECT_FALSE(decode(wrong));
    wrong = packet;
    wrong.compid = 100;
    EXPECT_FALSE(decode(wrong));
    wrong = packet;
    wrong.payload64.pop_back();
    EXPECT_FALSE(decode(wrong));
    wrong = packet;
    wrong.payload64.push_back(0);
    EXPECT_FALSE(decode(wrong));
    for (unsigned len = 0; len < 256; ++len) {
      wrong = packet;
      wrong.len = static_cast<uint8_t>(len);
      wrong.payload64.resize((len + 7) / 8);
      const bool allowed = packet.msgid == 331 ? len >= 232 && len <= 233 : len >= 13 && len <= 39;
      EXPECT_EQ(decode(wrong), allowed) << "id=" << packet.msgid << ", len=" << len;
    }
  }
  EXPECT_FALSE(decode_px4_odometry(range()));
  EXPECT_FALSE(decode_px4_range(odometry()));
}

TEST(Px4Height, AcceptsOnlyDownwardLaserFromInstanceZero)
{
  auto packet = range();
  const auto sample = decode_px4_range(packet);
  ASSERT_TRUE(sample);
  EXPECT_EQ(sample->time_boot_ms, 65537u);
  EXPECT_DOUBLE_EQ(sample->range, 0.08);
  for (const auto offset : {10, 11, 12}) {
    packet = range();
    packet.put<uint8_t>(offset, 1);
    EXPECT_FALSE(decode_px4_range(packet));
  }
  packet = range();
  packet.put<uint32_t>(0, 0);
  EXPECT_FALSE(decode_px4_range(packet));
  for (const auto cm : {0, 3, 4, 5, 400, 401}) {
    packet = range();
    packet.put<uint16_t>(8, cm);
    EXPECT_EQ(decode_px4_range(packet).has_value(), cm == 5 || cm == 400);
  }
  packet = range();
  packet.put<uint16_t>(4, 9);
  EXPECT_FALSE(decode_px4_range(packet));
  packet = range();
  packet.put<uint16_t>(6, 7);
  EXPECT_FALSE(decode_px4_range(packet));
  packet = range();
  packet.len = 39;
  packet.payload64.resize(5);
  packet.put<uint8_t>(38, 1);
  EXPECT_FALSE(decode_px4_range(packet));
  packet.put<uint8_t>(38, 90);
  EXPECT_TRUE(decode_px4_range(packet));
}

}  // namespace
}  // namespace clover_core
