#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "chassis_comm/protocol_v2.hpp"

using namespace chassis_comm;

TEST(ProtocolV2Test, DownlinkEncodeHasValidCrcAndRejectsNan) {
  DownlinkCmd cmd;
  cmd.yaw_mode = WIRE_TUNNEL_DUCK;
  cmd.vx_gimbal = 0.85f;
  cmd.vy_gimbal = -0.20f;
  cmd.wr_radps = 1.25f;
  cmd.self_x = 3.5f;
  cmd.self_y = 7.2f;

  const auto frame = encodeDownlink(cmd);
  ASSERT_EQ(frame.size(), kDownlinkFrameSize);
  EXPECT_EQ(frame[0], kSofDownlink);
  EXPECT_EQ(frame[1], WIRE_TUNNEL_DUCK);
  const uint16_t rx_crc = static_cast<uint16_t>(frame[22]) | (static_cast<uint16_t>(frame[23]) << 8);
  EXPECT_EQ(rx_crc, crc16Modbus(frame.data(), 22));

  cmd.vx_gimbal = std::numeric_limits<float>::quiet_NaN();
  EXPECT_TRUE(encodeDownlink(cmd).empty());
}

TEST(ProtocolV2Test, UplinkStreamingParserResyncsAcrossNoiseAndPartialFrames) {
  UplinkFeedback fb1{1, 0.75f, 0.0f, 0.0f};  // (0,0) with goal_valid=1 must be preserved!
  UplinkFeedback fb2{1, -1.25f, 8.5f, 0.5f};
  auto f1 = encodeUplink(fb1);
  auto f2 = encodeUplink(fb2);

  std::vector<uint8_t> stream = {0x00, 0xFF, 0xA4, 0x01, 0x02};  // garbage + fake SOF
  stream.insert(stream.end(), f1.begin(), f1.end());
  stream.push_back(0x99);
  stream.insert(stream.end(), f2.begin(), f2.end());

  UplinkParser parser;
  // Feed in fragmented chunks
  std::vector<UplinkFeedback> out;
  for (size_t i = 0; i < stream.size(); i += 5) {
    const size_t n = std::min<size_t>(5, stream.size() - i);
    auto got = parser.feed(stream.data() + i, n);
    out.insert(out.end(), got.begin(), got.end());
  }

  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].goal_valid, 1);
  EXPECT_FLOAT_EQ(out[0].yaw_enc_rad, 0.75f);
  EXPECT_FLOAT_EQ(out[0].goal_x, 0.0f);
  EXPECT_FLOAT_EQ(out[0].goal_y, 0.0f);
  EXPECT_FLOAT_EQ(out[1].yaw_enc_rad, -1.25f);
  EXPECT_FLOAT_EQ(out[1].goal_x, 8.5f);
  EXPECT_FLOAT_EQ(out[1].goal_y, 0.5f);
}
