#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace chassis_comm {

// TODO(MCU): Align exact byte layout with STM32H723 firmware per docs/mcu_protocol_todo.md.
// Only src/protocol_v2.cpp needs to be edited when finalizing hardware bytes.

enum YawModeWire : uint8_t {
  WIRE_FREE_SPIN = 0,   // MCU free-spins, normal height
  WIRE_NAV_WR = 1,      // MCU obeys wr (even when wr == 0), normal height (slope alignment)
  WIRE_TUNNEL_DUCK = 2  // MCU stops spin + ducks to 240mm + obeys wr (tunnel passage)
};

/// Downlink A3 (24 bytes): SOF(1) + yaw_mode(1) + vx,vy,wr,x,y(20) + CRC16(2)
/// Control contract:
/// - vx_gimbal, vy_gimbal: translational velocity in gimbal_nav frame (m/s).
/// - wr_radps: CHASSIS (base_link) rotation angular velocity (rad/s, CCW positive).
/// - Navigation NEVER controls gimbal yaw (even during tunnel/slope traversal).
struct DownlinkCmd {
  uint8_t yaw_mode = WIRE_FREE_SPIN;
  float vx_gimbal = 0.0f;
  float vy_gimbal = 0.0f;
  float wr_radps = 0.0f;
  float self_x = 0.0f;
  float self_y = 0.0f;
};

/// Uplink A4 (16 bytes): SOF(1) + goal_valid(1) + yaw_enc,goal_x,goal_y(12) + CRC16(2)
struct UplinkFeedback {
  uint8_t goal_valid = 1;
  float yaw_enc_rad = 0.0f;  // zero-calibrated gimbal yaw encoder: base_link +X -> gimbal_nav +X (CCW positive)
  float goal_x = 0.0f;
  float goal_y = 0.0f;
};

constexpr uint8_t kSofDownlink = 0xA3;
constexpr uint8_t kSofUplink = 0xA4;
constexpr size_t kDownlinkFrameSize = 24;
constexpr size_t kUplinkFrameSize = 16;

uint16_t crc16Modbus(const uint8_t* data, size_t len);

/// Encode downlink A3 frame; returns empty vector if fields are invalid/NaN.
std::vector<uint8_t> encodeDownlink(const DownlinkCmd& cmd);
/// Encode uplink A4 frame (used by PTY/simulation tests).
std::vector<uint8_t> encodeUplink(const UplinkFeedback& fb);

/// Byte-wise streaming parser with CRC16/MODBUS resync and NaN/Inf rejection.
class UplinkParser {
public:
  void reset() { buf_.clear(); }
  std::vector<UplinkFeedback> feed(const uint8_t* data, size_t len);
  uint64_t badCrcCount() const { return bad_crc_; }
  uint64_t validFrameCount() const { return valid_frames_; }

private:
  std::vector<uint8_t> buf_;
  uint64_t bad_crc_ = 0;
  uint64_t valid_frames_ = 0;
};

}  // namespace chassis_comm
