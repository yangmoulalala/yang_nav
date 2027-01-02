#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace chassis_comm {

// Navigation USB-CDC binary protocol:
// - V2 (default real car): 24B 0xA3 downlink (yaw_mode, vx, vy, wr, x, y),
//   17B 0xA4 uplink (goal_valid, fold_state, yaw, x, y), CRC16/MODBUS.
// - RmppV1 (upstream rmpp / SimMaster factory tunnel_sentry main.elf):
//   24B 0xA3 downlink (is_through_hole, vx, vy, rel_yaw, x, y),
//   15B 0xA4 uplink (yaw, x, y), CRC16/MODBUS.

enum class WireProtocol : uint8_t {
  V2 = 0,
  RmppV1 = 1
};

inline const char* wireProtocolName(WireProtocol p) {
  return p == WireProtocol::RmppV1 ? "rmpp_v1" : "v2";
}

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
constexpr size_t kUplinkRmppV1FrameSize = 15;

uint16_t crc16Modbus(const uint8_t* data, size_t len);

/// Encode downlink A3 frame; returns empty vector if fields are invalid/NaN.
std::vector<uint8_t> encodeDownlink(const DownlinkCmd& cmd, WireProtocol protocol = WireProtocol::V2);
/// Encode uplink A4 frame (used by PTY/simulation tests).
std::vector<uint8_t> encodeUplink(const UplinkFeedback& fb, WireProtocol protocol = WireProtocol::V2);

/// Byte-wise streaming parser with O(N) bounded buffer, CRC16/MODBUS resync, and NaN/Inf rejection.
class UplinkParser {
public:
  static constexpr size_t kMaxBufferBytes = 4096;
  static constexpr size_t kCompactThreshold = 512;

  explicit UplinkParser(WireProtocol protocol = WireProtocol::V2) : protocol_(protocol) {}
  void setProtocol(WireProtocol protocol) {
    protocol_ = protocol;
    buf_.clear();
    head_ = 0;
  }
  WireProtocol protocol() const { return protocol_; }
  void reset() {
    buf_.clear();
    head_ = 0;
  }
  std::vector<UplinkFeedback> feed(const uint8_t* data, size_t len);
  uint64_t badCrcCount() const { return bad_crc_; }
  uint64_t validFrameCount() const { return valid_frames_; }
  size_t bufferedBytes() const { return buf_.size() - head_; }

private:
  void compactBuffer(bool force = false);

  WireProtocol protocol_ = WireProtocol::V2;
  std::vector<uint8_t> buf_;
  size_t head_ = 0;
  uint64_t bad_crc_ = 0;
  uint64_t valid_frames_ = 0;
};

}  // namespace chassis_comm
