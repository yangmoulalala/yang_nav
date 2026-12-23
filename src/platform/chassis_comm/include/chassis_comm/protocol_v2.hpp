#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace chassis_comm {

// Navigation USB-CDC binary protocol (0xA3 downlink 24B, 0xA4 uplink 17B, CRC16/MODBUS).

enum YawModeWire : uint8_t {
  WIRE_FREE_SPIN = 0,   // MCU free-spins, requests UNFOLDED
  WIRE_NAV_WR = 1,      // MCU obeys wr (even when wr == 0), requests UNFOLDED
  WIRE_TUNNEL_DUCK = 2  // MCU stops spin + obeys wr + requests sequential fold (FOLDED)
};

enum FoldStateWire : uint8_t {
  WIRE_FOLD_UNFOLDED = 0,   // Unfolded (normal state)
  WIRE_FOLD_FOLDING = 1,    // Sequential fold in progress (yaw2 tuck -> pitch1 fold)
  WIRE_FOLD_FOLDED = 2,     // Folded in place (safe to enter 250mm tunnel)
  WIRE_FOLD_UNFOLDING = 3,  // Sequential unfold in progress (pitch1 lift -> yaw2 center)
  WIRE_FOLD_FAULT = 4       // Gimbal motor offline or double timeout; MCU forces chassis stop
};

inline const char* foldStateName(uint8_t state) {
  switch (state) {
    case WIRE_FOLD_UNFOLDED: return "UNFOLDED";
    case WIRE_FOLD_FOLDING: return "FOLDING";
    case WIRE_FOLD_FOLDED: return "FOLDED";
    case WIRE_FOLD_UNFOLDING: return "UNFOLDING";
    case WIRE_FOLD_FAULT: return "FAULT";
    default: return "UNKNOWN";
  }
}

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

/// Uplink A4 (17 bytes): SOF(1) + goal_valid(1) + fold_state(1) + yaw,x,y(12) + CRC16(2)
struct UplinkFeedback {
  uint8_t goal_valid = 0;
  uint8_t fold_state = WIRE_FOLD_UNFOLDED;
  float yaw_enc_rad = 0.0f;  // zero-calibrated gimbal yaw encoder: base_link +X -> gimbal_nav +X (CCW positive)
  float goal_x = 0.0f;
  float goal_y = 0.0f;
};

constexpr uint8_t kSofDownlink = 0xA3;
constexpr uint8_t kSofUplink = 0xA4;
constexpr size_t kDownlinkFrameSize = 24;
constexpr size_t kUplinkFrameSize = 17;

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
