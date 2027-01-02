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
  if (data == nullptr || len == 0) return crc;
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

void UplinkParser::compactBuffer(bool force) {
  if (head_ == 0) return;
  if (head_ >= buf_.size()) {
    buf_.clear();
    head_ = 0;
    return;
  }
  if (force || head_ >= kCompactThreshold) {
    const size_t remaining = buf_.size() - head_;
    std::memmove(buf_.data(), buf_.data() + head_, remaining);
    buf_.resize(remaining);
    head_ = 0;
  }
}

std::vector<UplinkFeedback> UplinkParser::feed(const uint8_t* data, size_t len) {
  if (data == nullptr || len == 0) return {};

  std::vector<UplinkFeedback> frames;
  const size_t frame_size =
      (protocol_ == WireProtocol::RmppV1) ? kUplinkRmppV1FrameSize : kUplinkFrameSize;
  const size_t crc_offset = frame_size - 2;

  size_t offset = 0;
  while (offset < len) {
    const size_t remaining_in = len - offset;
    if (buf_.size() + remaining_in > kMaxBufferBytes) {
      compactBuffer(/*force=*/true);
    }
    if (buf_.size() >= kMaxBufferBytes) {
      const size_t keep = std::min(frame_size - 1, buf_.size() - head_);
      if (keep > 0) {
        std::memmove(buf_.data(), buf_.data() + (buf_.size() - keep), keep);
      }
      buf_.resize(keep);
      head_ = 0;
    }

    const size_t avail_space = kMaxBufferBytes - buf_.size();
    const size_t chunk = std::min(remaining_in, avail_space);
    if (buf_.capacity() < kMaxBufferBytes && buf_.size() + chunk > buf_.capacity()) {
      buf_.reserve(std::min(kMaxBufferBytes, std::max(buf_.capacity() * 2, buf_.size() + chunk)));
    }
    buf_.insert(buf_.end(), data + offset, data + offset + chunk);
    offset += chunk;

    while (head_ < buf_.size()) {
      const uint8_t* ptr = buf_.data() + head_;
      if (ptr[0] != kSofUplink) {
        ++head_;
        continue;
      }
      if (buf_.size() - head_ < frame_size) break;

      const uint16_t rx_crc = getU16(ptr + crc_offset);
      const uint16_t calc_crc = crc16Modbus(ptr, crc_offset);
      if (rx_crc != calc_crc) {
        ++bad_crc_;
        ++head_;
        continue;
      }

      if (protocol_ == WireProtocol::RmppV1) {
        const float yaw = getF32(ptr + 1);
        const float gx = getF32(ptr + 5);
        const float gy = getF32(ptr + 9);
        if (!std::isfinite(yaw) || !std::isfinite(gx) || !std::isfinite(gy)) {
          // Valid CRC but non-finite payload: advance by 1 byte so any valid nested 0xA4 frame is preserved.
          ++bad_crc_;
          ++head_;
          continue;
        }
        UplinkFeedback fb;
        fb.yaw_enc_rad = yaw;
        fb.goal_x = gx;
        fb.goal_y = gy;
        fb.fold_state = WIRE_FOLD_UNFOLDED;
        fb.goal_valid = (std::hypot(fb.goal_x, fb.goal_y) > 1e-4f) ? 1u : 0u;
        head_ += frame_size;
        ++valid_frames_;
        frames.push_back(fb);
      } else {
        const uint8_t gv = ptr[1];
        const uint8_t fs = ptr[2];
        const float yaw = getF32(ptr + 3);
        const float gx = getF32(ptr + 7);
        const float gy = getF32(ptr + 11);
        if (gv > 1 || fs > WIRE_FOLD_FAULT ||
            !std::isfinite(yaw) || !std::isfinite(gx) || !std::isfinite(gy)) {
          // Valid CRC but invalid enum/non-finite payload: advance by 1 byte so any nested 0xA4 frame is preserved.
          ++bad_crc_;
          ++head_;
          continue;
        }
        UplinkFeedback fb;
        fb.goal_valid = gv;
        fb.fold_state = fs;
        fb.yaw_enc_rad = yaw;
        fb.goal_x = gx;
        fb.goal_y = gy;
        head_ += frame_size;
        ++valid_frames_;
        frames.push_back(fb);
      }
    }

    compactBuffer(/*force=*/false);
  }
  return frames;
}

}  // namespace chassis_comm
