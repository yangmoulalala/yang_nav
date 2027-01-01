#include "chassis_comm/protocol_v2.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace chassis_comm {

namespace {
inline void putF32(uint8_t* dst, float v) { std::memcpy(dst, &v, sizeof(float)); }
inline float getF32(const uint8_t* src) {
  float v = 0.0f;
  std::memcpy(&v, src, sizeof(float));
  return v;
}
inline void putU16(uint8_t* dst, uint16_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFFu);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}
inline uint16_t getU16(const uint8_t* src) {
  return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}
}  // namespace

uint16_t crc16Modbus(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 1u) ? static_cast<uint16_t>((crc >> 1) ^ 0xA001u) : static_cast<uint16_t>(crc >> 1);
    }
  }
  return crc;
}

std::vector<uint8_t> encodeDownlink(const DownlinkCmd& cmd, WireProtocol protocol) {
  if (cmd.yaw_mode > WIRE_TUNNEL_DUCK) return {};
  if (!std::isfinite(cmd.vx_gimbal) || !std::isfinite(cmd.vy_gimbal) ||
      !std::isfinite(cmd.wr_radps) || !std::isfinite(cmd.self_x) || !std::isfinite(cmd.self_y)) {
    return {};
  }
  std::vector<uint8_t> out(kDownlinkFrameSize, 0);
  out[0] = kSofDownlink;
  if (protocol == WireProtocol::RmppV1) {
    out[1] = (cmd.yaw_mode == WIRE_TUNNEL_DUCK) ? 1u : 0u;
    putF32(&out[2], cmd.vx_gimbal);
    putF32(&out[6], cmd.vy_gimbal);
    const float rel_yaw = (cmd.yaw_mode == WIRE_FREE_SPIN)
                              ? 0.0f
                              : std::clamp(cmd.wr_radps * 0.20f, -1.5f, 1.5f);
    putF32(&out[10], rel_yaw);
  } else {
    out[1] = cmd.yaw_mode;
    putF32(&out[2], cmd.vx_gimbal);
    putF32(&out[6], cmd.vy_gimbal);
    putF32(&out[10], cmd.wr_radps);
  }
  putF32(&out[14], cmd.self_x);
  putF32(&out[18], cmd.self_y);
  putU16(&out[22], crc16Modbus(out.data(), 22));
  return out;
}

std::vector<uint8_t> encodeUplink(const UplinkFeedback& fb, WireProtocol protocol) {
  if (!std::isfinite(fb.yaw_enc_rad) || !std::isfinite(fb.goal_x) || !std::isfinite(fb.goal_y)) {
    return {};
  }
  if (protocol == WireProtocol::RmppV1) {
    std::vector<uint8_t> out(kUplinkRmppV1FrameSize, 0);
    out[0] = kSofUplink;
    putF32(&out[1], fb.yaw_enc_rad);
    putF32(&out[5], fb.goal_x);
    putF32(&out[9], fb.goal_y);
    putU16(&out[13], crc16Modbus(out.data(), 13));
    return out;
  }
  if (fb.goal_valid > 1 || fb.fold_state > WIRE_FOLD_FAULT) return {};
  std::vector<uint8_t> out(kUplinkFrameSize, 0);
  out[0] = kSofUplink;
  out[1] = fb.goal_valid;
  out[2] = fb.fold_state;
  putF32(&out[3], fb.yaw_enc_rad);
  putF32(&out[7], fb.goal_x);
  putF32(&out[11], fb.goal_y);
  putU16(&out[15], crc16Modbus(out.data(), 15));
  return out;
}

std::vector<UplinkFeedback> UplinkParser::feed(const uint8_t* data, size_t len) {
  buf_.insert(buf_.end(), data, data + len);
  std::vector<UplinkFeedback> frames;
  const size_t frame_size =
      (protocol_ == WireProtocol::RmppV1) ? kUplinkRmppV1FrameSize : kUplinkFrameSize;
  const size_t crc_offset = frame_size - 2;

  while (!buf_.empty()) {
    if (buf_[0] != kSofUplink) {
      buf_.erase(buf_.begin());
      continue;
    }
    if (buf_.size() < frame_size) break;

    const uint16_t rx_crc = getU16(&buf_[crc_offset]);
    const uint16_t calc_crc = crc16Modbus(buf_.data(), crc_offset);
    if (rx_crc != calc_crc) {
      ++bad_crc_;
      buf_.erase(buf_.begin());
      continue;
    }

    UplinkFeedback fb;
    if (protocol_ == WireProtocol::RmppV1) {
      fb.yaw_enc_rad = getF32(&buf_[1]);
      fb.goal_x = getF32(&buf_[5]);
      fb.goal_y = getF32(&buf_[9]);
      fb.fold_state = WIRE_FOLD_UNFOLDED;
      fb.goal_valid = (std::isfinite(fb.goal_x) && std::isfinite(fb.goal_y) &&
                       std::hypot(fb.goal_x, fb.goal_y) > 1e-4f)
                          ? 1u
                          : 0u;
      buf_.erase(buf_.begin(), buf_.begin() + frame_size);
      if (std::isfinite(fb.yaw_enc_rad) && std::isfinite(fb.goal_x) && std::isfinite(fb.goal_y)) {
        ++valid_frames_;
        frames.push_back(fb);
      } else {
        ++bad_crc_;
      }
    } else {
      fb.goal_valid = buf_[1];
      fb.fold_state = buf_[2];
      fb.yaw_enc_rad = getF32(&buf_[3]);
      fb.goal_x = getF32(&buf_[7]);
      fb.goal_y = getF32(&buf_[11]);
      buf_.erase(buf_.begin(), buf_.begin() + frame_size);

      if (fb.goal_valid <= 1 && fb.fold_state <= WIRE_FOLD_FAULT &&
          std::isfinite(fb.yaw_enc_rad) && std::isfinite(fb.goal_x) && std::isfinite(fb.goal_y)) {
        ++valid_frames_;
        frames.push_back(fb);
      } else {
        ++bad_crc_;
      }
    }
  }
  return frames;
}

}  // namespace chassis_comm
