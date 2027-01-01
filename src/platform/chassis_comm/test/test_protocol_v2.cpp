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

TEST(ProtocolV2Test, MatchesReferenceDownlinkAndUplinkFrames) {
  // Reference A3: yaw_mode=0 (FREE_SPIN) vx=1 vy=0 wr=0 x=0 y=0 (24 B)
  {
    DownlinkCmd cmd;
    cmd.yaw_mode = WIRE_FREE_SPIN;
    cmd.vx_gimbal = 1.0f;
    const auto frame = encodeDownlink(cmd);
    const std::vector<uint8_t> expected = {
        0xA3, 0x00, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x8A, 0x78};
    EXPECT_EQ(frame, expected);
  }

  // Reference A3: yaw_mode=2 (TUNNEL_DUCK) vx=1 vy=0 wr=+pi/2 x=0 y=0 (24 B)
  {
    DownlinkCmd cmd;
    cmd.yaw_mode = WIRE_TUNNEL_DUCK;
    cmd.vx_gimbal = 1.0f;
    cmd.wr_radps = static_cast<float>(M_PI * 0.5);
    const auto frame = encodeDownlink(cmd);
    const std::vector<uint8_t> expected = {
        0xA3, 0x02, 0x00, 0x00, 0x80, 0x3F, 0x00, 0x00, 0x00, 0x00, 0xDB, 0x0F,
        0xC9, 0x3F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x09};
    EXPECT_EQ(frame, expected);
  }

  // Reference A4: goal_valid=1 fold_state=2 (FOLDED) yaw=pi/4 x=1.5 y=-2.5 (17 B)
  {
    const std::vector<uint8_t> ref = {
        0xA4, 0x01, 0x02, 0xDB, 0x0F, 0x49, 0x3F, 0x00, 0x00,
        0xC0, 0x3F, 0x00, 0x00, 0x20, 0xC0, 0x2F, 0xA9};
    UplinkFeedback fb{1, WIRE_FOLD_FOLDED, static_cast<float>(M_PI * 0.25), 1.5f, -2.5f};
    EXPECT_EQ(encodeUplink(fb), ref);

    UplinkParser parser;
    const auto got = parser.feed(ref.data(), ref.size());
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(got[0].goal_valid, 1);
    EXPECT_EQ(got[0].fold_state, WIRE_FOLD_FOLDED);
    EXPECT_FLOAT_EQ(got[0].yaw_enc_rad, static_cast<float>(M_PI * 0.25));
    EXPECT_FLOAT_EQ(got[0].goal_x, 1.5f);
    EXPECT_FLOAT_EQ(got[0].goal_y, -2.5f);
  }

  // Reference A4: goal_valid=0 fold_state=4 (FAULT) yaw=0 x=0 y=0 (17 B)
  {
    const std::vector<uint8_t> ref = {
        0xA4, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xEA, 0x40};
    UplinkFeedback fb{0, WIRE_FOLD_FAULT, 0.0f, 0.0f, 0.0f};
    EXPECT_EQ(encodeUplink(fb), ref);

    UplinkParser parser;
    const auto got = parser.feed(ref.data(), ref.size());
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(got[0].goal_valid, 0);
    EXPECT_EQ(got[0].fold_state, WIRE_FOLD_FAULT);
    EXPECT_FLOAT_EQ(got[0].yaw_enc_rad, 0.0f);
    EXPECT_FLOAT_EQ(got[0].goal_x, 0.0f);
    EXPECT_FLOAT_EQ(got[0].goal_y, 0.0f);
  }
}

TEST(ProtocolV2Test, UplinkStreamingParserResyncsAcrossNoiseAndRejectsInvalidEnums) {
  UplinkFeedback fb1{1, WIRE_FOLD_FOLDED, 0.75f, 0.0f, 0.0f};  // (0,0) with goal_valid=1 must be preserved!
  UplinkFeedback fb2{0, WIRE_FOLD_UNFOLDING, -1.25f, 8.5f, 0.5f};
  auto f1 = encodeUplink(fb1);
  auto f2 = encodeUplink(fb2);
  ASSERT_EQ(f1.size(), kUplinkFrameSize);
  ASSERT_EQ(f2.size(), kUplinkFrameSize);

  // Invalid enums must be rejected at encode time
  EXPECT_TRUE(encodeUplink(UplinkFeedback{2, WIRE_FOLD_UNFOLDED, 0.f, 0.f, 0.f}).empty());
  EXPECT_TRUE(encodeUplink(UplinkFeedback{1, 5, 0.f, 0.f, 0.f}).empty());

  // Craft a syntactically valid CRC frame with illegal fold_state = 5 -> parser must reject it
  std::vector<uint8_t> bad_fold(kUplinkFrameSize, 0);
  bad_fold[0] = kSofUplink;
  bad_fold[1] = 1;
  bad_fold[2] = 5;
  const uint16_t bad_crc = crc16Modbus(bad_fold.data(), 15);
  bad_fold[15] = static_cast<uint8_t>(bad_crc & 0xFFu);
  bad_fold[16] = static_cast<uint8_t>((bad_crc >> 8) & 0xFFu);

  std::vector<uint8_t> stream = {0x00, 0xFF, 0xA4, 0x01, 0x02};  // garbage + fake SOF
  stream.insert(stream.end(), bad_fold.begin(), bad_fold.end());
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
  EXPECT_EQ(parser.validFrameCount(), 2u);
  EXPECT_GE(parser.badCrcCount(), 1u);
  EXPECT_EQ(out[0].goal_valid, 1);
  EXPECT_EQ(out[0].fold_state, WIRE_FOLD_FOLDED);
  EXPECT_FLOAT_EQ(out[0].yaw_enc_rad, 0.75f);
  EXPECT_FLOAT_EQ(out[0].goal_x, 0.0f);
  EXPECT_FLOAT_EQ(out[0].goal_y, 0.0f);
  EXPECT_EQ(out[1].goal_valid, 0);
  EXPECT_EQ(out[1].fold_state, WIRE_FOLD_UNFOLDING);
  EXPECT_FLOAT_EQ(out[1].yaw_enc_rad, -1.25f);
  EXPECT_FLOAT_EQ(out[1].goal_x, 8.5f);
  EXPECT_FLOAT_EQ(out[1].goal_y, 0.5f);
}

TEST(ProtocolV2Test, SupportsRmppV1ProtocolForSimMasterFactoryFirmware) {
  // Captured live 15B 0xA4 frame from SimMaster tunnel_sentry (rmpp jelly_sentry main.elf)
  {
    const std::vector<uint8_t> live_frame = {
        0xA4, 0x00, 0x00, 0x49, 0xB8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0D, 0x32};
    UplinkParser parser(WireProtocol::RmppV1);
    const auto got = parser.feed(live_frame.data(), live_frame.size());
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(got[0].goal_valid, 0);
    EXPECT_NEAR(got[0].yaw_enc_rad, -4.7922e-5f, 1e-6f);
    EXPECT_FLOAT_EQ(got[0].goal_x, 0.0f);
    EXPECT_FLOAT_EQ(got[0].goal_y, 0.0f);
  }

  // Reference rmpp 15B 0xA4: yaw=pi/4, x=1.5, y=-2.5
  {
    const std::vector<uint8_t> ref = {
        0xA4, 0xDB, 0x0F, 0x49, 0x3F, 0x00, 0x00, 0xC0, 0x3F, 0x00, 0x00, 0x20, 0xC0, 0x41, 0x20};
    UplinkFeedback fb{1, WIRE_FOLD_UNFOLDED, static_cast<float>(M_PI * 0.25), 1.5f, -2.5f};
    EXPECT_EQ(encodeUplink(fb, WireProtocol::RmppV1), ref);
    UplinkParser parser(WireProtocol::RmppV1);
    const auto got = parser.feed(ref.data(), ref.size());
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(got[0].goal_valid, 1);
    EXPECT_FLOAT_EQ(got[0].yaw_enc_rad, static_cast<float>(M_PI * 0.25));
    EXPECT_FLOAT_EQ(got[0].goal_x, 1.5f);
    EXPECT_FLOAT_EQ(got[0].goal_y, -2.5f);
  }

  // Downlink rmpp_v1 A3 maps TUNNEL_DUCK -> is_through_hole=1, FREE_SPIN -> 0 with rel_yaw=0
  {
    DownlinkCmd cmd;
    cmd.yaw_mode = WIRE_FREE_SPIN;
    cmd.vx_gimbal = 1.0f;
    cmd.wr_radps = 2.0f;
    const auto frame = encodeDownlink(cmd, WireProtocol::RmppV1);
    ASSERT_EQ(frame.size(), kDownlinkFrameSize);
    EXPECT_EQ(frame[0], kSofDownlink);
    EXPECT_EQ(frame[1], 0);
    const uint16_t rx_crc = static_cast<uint16_t>(frame[22]) | (static_cast<uint16_t>(frame[23]) << 8);
    EXPECT_EQ(rx_crc, crc16Modbus(frame.data(), 22));

    cmd.yaw_mode = WIRE_TUNNEL_DUCK;
    const auto duck = encodeDownlink(cmd, WireProtocol::RmppV1);
    ASSERT_EQ(duck.size(), kDownlinkFrameSize);
    EXPECT_EQ(duck[1], 1);
  }
}
