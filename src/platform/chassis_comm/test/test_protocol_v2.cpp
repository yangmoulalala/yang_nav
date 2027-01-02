#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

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

TEST(ProtocolV2Test, DownlinkAndUplinkEncodeRejectNanInfAndInvalidModes) {
  const float bad_vals[] = {
      std::numeric_limits<float>::quiet_NaN(),
      std::numeric_limits<float>::infinity(),
      -std::numeric_limits<float>::infinity(),
  };

  for (WireProtocol proto : {WireProtocol::V2, WireProtocol::RmppV1}) {
    DownlinkCmd base;
    base.yaw_mode = WIRE_NAV_WR;
    base.vx_gimbal = 0.5f;
    base.vy_gimbal = -0.25f;
    base.wr_radps = 0.75f;
    base.self_x = 1.0f;
    base.self_y = 2.0f;
    ASSERT_EQ(encodeDownlink(base, proto).size(), kDownlinkFrameSize);

    for (float bad : bad_vals) {
      {
        auto c = base;
        c.vx_gimbal = bad;
        EXPECT_TRUE(encodeDownlink(c, proto).empty());
      }
      {
        auto c = base;
        c.vy_gimbal = bad;
        EXPECT_TRUE(encodeDownlink(c, proto).empty());
      }
      {
        auto c = base;
        c.wr_radps = bad;
        EXPECT_TRUE(encodeDownlink(c, proto).empty());
      }
      {
        auto c = base;
        c.self_x = bad;
        EXPECT_TRUE(encodeDownlink(c, proto).empty());
      }
      {
        auto c = base;
        c.self_y = bad;
        EXPECT_TRUE(encodeDownlink(c, proto).empty());
      }
    }

    {
      auto c = base;
      c.yaw_mode = 3;
      EXPECT_TRUE(encodeDownlink(c, proto).empty());
      c.yaw_mode = 255;
      EXPECT_TRUE(encodeDownlink(c, proto).empty());
    }

    UplinkFeedback fb{1, WIRE_FOLD_UNFOLDED, 0.2f, 1.0f, 2.0f};
    for (float bad : bad_vals) {
      {
        auto u = fb;
        u.yaw_enc_rad = bad;
        EXPECT_TRUE(encodeUplink(u, proto).empty());
      }
      {
        auto u = fb;
        u.goal_x = bad;
        EXPECT_TRUE(encodeUplink(u, proto).empty());
      }
      {
        auto u = fb;
        u.goal_y = bad;
        EXPECT_TRUE(encodeUplink(u, proto).empty());
      }
    }
  }
}

TEST(ProtocolV2Test, UplinkParserHandlesNullZeroAndLargeBoundedGarbageInLinearTime) {
  UplinkParser parser;
  const auto valid_f1 = encodeUplink(UplinkFeedback{1, WIRE_FOLD_FOLDED, 0.42f, 2.5f, -1.5f});
  const auto valid_f2 = encodeUplink(UplinkFeedback{0, WIRE_FOLD_UNFOLDED, -0.88f, 0.0f, 0.0f});
  const auto valid_f3 = encodeUplink(UplinkFeedback{1, WIRE_FOLD_FOLDING, 1.11f, 6.25f, 3.75f});
  ASSERT_EQ(valid_f1.size(), kUplinkFrameSize);
  ASSERT_EQ(valid_f2.size(), kUplinkFrameSize);
  ASSERT_EQ(valid_f3.size(), kUplinkFrameSize);

  // Null pointer and zero length safety
  EXPECT_EQ(crc16Modbus(nullptr, 0), 0xFFFFu);
  EXPECT_EQ(crc16Modbus(nullptr, 32), 0xFFFFu);
  EXPECT_TRUE(parser.feed(nullptr, 0).empty());
  EXPECT_TRUE(parser.feed(nullptr, 128).empty());
  EXPECT_TRUE(parser.feed(valid_f1.data(), 0).empty());
  EXPECT_EQ(parser.validFrameCount(), 0u);
  EXPECT_EQ(parser.badCrcCount(), 0u);
  EXPECT_EQ(parser.bufferedBytes(), 0u);

  // Build > 4x kMaxBufferBytes garbage stream with fake 0xA4 bytes and frames straddling 4096B boundary
  std::vector<uint8_t> stream(UplinkParser::kMaxBufferBytes - 6, kSofUplink);  // fake SOF spam
  stream.insert(stream.end(), valid_f1.begin(), valid_f1.end());               // straddles 4096B boundary!
  stream.insert(stream.end(), 6000, 0x55);
  stream.insert(stream.end(), valid_f2.begin(), valid_f2.end());
  stream.insert(stream.end(), 5000, kSofUplink);
  stream.insert(stream.end(), valid_f3.begin(), valid_f3.end());

  const auto got = parser.feed(stream.data(), stream.size());
  ASSERT_EQ(got.size(), 3u);
  EXPECT_EQ(parser.validFrameCount(), 3u);
  EXPECT_GT(parser.badCrcCount(), 1000u);
  EXPECT_LT(parser.bufferedBytes(), kUplinkFrameSize);

  EXPECT_EQ(got[0].goal_valid, 1);
  EXPECT_EQ(got[0].fold_state, WIRE_FOLD_FOLDED);
  EXPECT_FLOAT_EQ(got[0].yaw_enc_rad, 0.42f);
  EXPECT_FLOAT_EQ(got[0].goal_x, 2.5f);
  EXPECT_FLOAT_EQ(got[0].goal_y, -1.5f);

  EXPECT_EQ(got[1].goal_valid, 0);
  EXPECT_EQ(got[1].fold_state, WIRE_FOLD_UNFOLDED);
  EXPECT_FLOAT_EQ(got[1].yaw_enc_rad, -0.88f);

  EXPECT_EQ(got[2].goal_valid, 1);
  EXPECT_EQ(got[2].fold_state, WIRE_FOLD_FOLDING);
  EXPECT_FLOAT_EQ(got[2].yaw_enc_rad, 1.11f);
  EXPECT_FLOAT_EQ(got[2].goal_x, 6.25f);
  EXPECT_FLOAT_EQ(got[2].goal_y, 3.75f);

  // Repeated small-chunk garbage (64 KB of 0xA4 spam) exercises compaction and O(N) scaling
  parser.reset();
  std::vector<uint8_t> spam(65536, kSofUplink);
  spam.insert(spam.end(), valid_f1.begin(), valid_f1.end());
  const auto t0 = std::chrono::steady_clock::now();
  std::vector<UplinkFeedback> recovered;
  for (size_t i = 0; i < spam.size(); i += 7) {
    const size_t n = std::min<size_t>(7, spam.size() - i);
    auto batch = parser.feed(spam.data() + i, n);
    recovered.insert(recovered.end(), batch.begin(), batch.end());
  }
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_LT(elapsed_ms, 500.0);  // O(N) runs in a few ms; O(N^2) would take seconds
  ASSERT_EQ(recovered.size(), 1u);
  EXPECT_EQ(parser.bufferedBytes(), 0u);
  EXPECT_FLOAT_EQ(recovered[0].yaw_enc_rad, 0.42f);
}

TEST(ProtocolV2Test, ValidCrcInvalidFieldAdvancesByOneByteAndRecoversNestedFrame) {
  auto putF32 = [](uint8_t* dst, float v) { std::memcpy(dst, &v, sizeof(float)); };
  auto getF32 = [](const uint8_t* src) {
    float v = 0.0f;
    std::memcpy(&v, src, sizeof(float));
    return v;
  };
  auto putU16 = [](uint8_t* dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
  };

  // Subtest A (V2): Valid-CRC outer frame at byte 0 with invalid fold_state (0xA4 > 4)
  // overlaps a real valid 0xA4 frame starting at byte 2.
  {
    std::vector<uint8_t> stream(2 + kUplinkFrameSize, 0);
    stream[0] = kSofUplink;
    stream[1] = 0x00;  // outer goal_valid (valid)
    // Inner valid V2 frame starts at byte 2:
    stream[2] = kSofUplink;          // inner SOF -> outer fold_state = 0xA4 (INVALID > 4!)
    stream[3] = 1;                   // inner goal_valid
    stream[4] = WIRE_FOLD_FOLDED;    // inner fold_state
    putF32(&stream[5], 0.5f);        // inner yaw_enc_rad
    putF32(&stream[9], 3.25f);       // inner goal_x
    stream[13] = 0x00;               // inner goal_y low 2 bytes
    stream[14] = 0x00;

    // Place outer CRC16 into bytes 15..16 (which are also inner goal_y high 2 bytes)
    uint16_t outer_crc = crc16Modbus(&stream[0], 15);
    putU16(&stream[15], outer_crc);
    float expected_goal_y = getF32(&stream[13]);
    if (!std::isfinite(expected_goal_y)) {
      stream[1] = 0x01;
      outer_crc = crc16Modbus(&stream[0], 15);
      putU16(&stream[15], outer_crc);
      expected_goal_y = getF32(&stream[13]);
    }
    ASSERT_TRUE(std::isfinite(expected_goal_y));

    const uint16_t inner_crc = crc16Modbus(&stream[2], 15);
    putU16(&stream[17], inner_crc);

    // Confirm both outer (byte 0) and inner (byte 2) slices pass CRC16
    ASSERT_EQ(crc16Modbus(&stream[0], 15),
              static_cast<uint16_t>(stream[15] | (stream[16] << 8)));
    ASSERT_EQ(crc16Modbus(&stream[2], 15),
              static_cast<uint16_t>(stream[17] | (stream[18] << 8)));

    UplinkParser parser(WireProtocol::V2);
    const auto got = parser.feed(stream.data(), stream.size());
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(parser.validFrameCount(), 1u);
    EXPECT_EQ(parser.badCrcCount(), 1u);  // outer invalid-field frame rejected with +1 byte advance
    EXPECT_EQ(got[0].goal_valid, 1);
    EXPECT_EQ(got[0].fold_state, WIRE_FOLD_FOLDED);
    EXPECT_FLOAT_EQ(got[0].yaw_enc_rad, 0.5f);
    EXPECT_FLOAT_EQ(got[0].goal_x, 3.25f);
    EXPECT_FLOAT_EQ(got[0].goal_y, expected_goal_y);
  }

  // Subtest B (RmppV1): Valid-CRC outer frame at byte 0 with NaN yaw overlaps a valid
  // 15B RmppV1 frame starting at byte 2.
  {
    std::vector<uint8_t> stream(2 + kUplinkRmppV1FrameSize, 0);
    stream[0] = kSofUplink;
    stream[1] = 0x00;         // outer yaw[0]
    stream[2] = kSofUplink;   // inner SOF -> outer yaw[1]
    stream[3] = 0xC0;         // inner yaw[0] -> outer yaw[2] (NaN mantissa bit)
    stream[4] = 0x7F;         // inner yaw[1] -> outer yaw[3] (NaN exponent => outer yaw is NaN!)
    stream[5] = 0x00;         // inner yaw[2]
    stream[6] = 0x3F;         // inner yaw[3] => inner yaw = 0x3F007FC0 (finite ~0.50195f)
    putF32(&stream[7], 1.5f);  // inner goal_x
    stream[11] = 0x00;         // inner goal_y[0]
    stream[12] = 0x00;         // inner goal_y[1]

    ASSERT_TRUE(std::isnan(getF32(&stream[1])));
    const float expected_inner_yaw = getF32(&stream[3]);
    ASSERT_TRUE(std::isfinite(expected_inner_yaw));

    uint16_t outer_crc = crc16Modbus(&stream[0], 13);
    putU16(&stream[13], outer_crc);
    float expected_inner_gy = getF32(&stream[11]);
    if (!std::isfinite(expected_inner_gy)) {
      stream[1] = 0x01;
      outer_crc = crc16Modbus(&stream[0], 13);
      putU16(&stream[13], outer_crc);
      expected_inner_gy = getF32(&stream[11]);
    }
    ASSERT_TRUE(std::isfinite(expected_inner_gy));

    const uint16_t inner_crc = crc16Modbus(&stream[2], 13);
    putU16(&stream[15], inner_crc);

    UplinkParser parser(WireProtocol::RmppV1);
    const auto got = parser.feed(stream.data(), stream.size());
    ASSERT_EQ(got.size(), 1u);
    EXPECT_EQ(parser.validFrameCount(), 1u);
    EXPECT_EQ(parser.badCrcCount(), 1u);
    EXPECT_EQ(got[0].goal_valid, 1);
    EXPECT_FLOAT_EQ(got[0].yaw_enc_rad, expected_inner_yaw);
    EXPECT_FLOAT_EQ(got[0].goal_x, 1.5f);
    EXPECT_FLOAT_EQ(got[0].goal_y, expected_inner_gy);
  }
}
