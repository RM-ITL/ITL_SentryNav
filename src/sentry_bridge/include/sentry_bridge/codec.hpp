// 逐包 encode/decode。字节序：小端（协议 §4.1）。
//
// 所有 decode 都假定调用方已经做完 LEN 与 CRC8 校验（FrameParser 负责），因此这里只做布局解包。
#ifndef SENTRY_BRIDGE__CODEC_HPP_
#define SENTRY_BRIDGE__CODEC_HPP_

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#include "sentry_bridge/protocol.hpp"

namespace sentry_bridge::protocol
{

// --- 原始读写helper。用 memcpy 而非 reinterpret_cast，避免未对齐访问与严格别名问题。---

inline void putF32(std::vector<uint8_t> & out, float value)
{
  uint8_t host_bytes[sizeof(float)]{};
  std::memcpy(host_bytes, &value, sizeof(value));
  if (hostIsLittleEndian()) {
    for (std::size_t i = 0; i < sizeof(float); ++i) {
      out.push_back(host_bytes[i]);
    }
  } else {
    for (std::size_t i = 0; i < sizeof(float); ++i) {
      out.push_back(host_bytes[sizeof(float) - 1U - i]);
    }
  }
}

inline void putU16(std::vector<uint8_t> & out, uint16_t value)
{
  out.push_back(static_cast<uint8_t>(value & 0xFFU));
  out.push_back(static_cast<uint8_t>((value >> 8) & 0xFFU));
}

inline float getF32(const uint8_t * p)
{
  return readFloat32LE(p);
}

inline uint16_t getU16(const uint8_t * p)
{
  return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

/// 给 payload 套上 HEADER/LEN/CRC8。LEN 写整帧总长（§4.2）。
inline std::vector<uint8_t> seal(Header header, const std::vector<uint8_t> & payload)
{
  if (payload.size() > kMaxPayloadLength) {
    throw std::length_error("wire payload exceeds uint8 LEN field");
  }
  const std::size_t frame_length = payload.size() + kFrameOverhead;
  if (frame_length > kMaxWireLength) {
    // Keep this check next to the conversion as a defense against future changes to
    // the constants or arithmetic above.
    throw std::length_error("wire frame exceeds uint8 LEN field");
  }

  std::vector<uint8_t> frame;
  frame.reserve(frame_length);
  frame.push_back(toByte(header));
  frame.push_back(static_cast<uint8_t>(frame_length));
  frame.insert(frame.end(), payload.begin(), payload.end());
  frame.push_back(crc8(frame.data(), frame.size()));  // 覆盖前 LEN-1 字节
  return frame;
}

// --- 下行 encode ---

inline std::vector<uint8_t> encode(const ChassisCmd & cmd)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<ChassisCmd>());
  putF32(p, cmd.vx);
  putF32(p, cmd.vy);
  putF32(p, cmd.w);
  return seal(Header::kChassisCmd, p);
}

inline std::vector<uint8_t> encode(const GimbalCmd & cmd)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<GimbalCmd>());
  putF32(p, cmd.yaw);
  putF32(p, cmd.pitch);
  p.push_back(cmd.gimbal_enable);
  p.push_back(cmd.fire_request);
  return seal(Header::kGimbalCmd, p);
}

inline std::vector<uint8_t> encode(const DecisionCmd & cmd)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<DecisionCmd>());
  p.push_back(cmd.gimbal_permit);
  p.push_back(cmd.fire_permit);
  return seal(Header::kDecisionCmd, p);
}

// --- 上行 encode（仅供测试与假下位机模拟器使用；实车这些帧由电控产生）---

inline std::vector<uint8_t> encode(const GimbalState & state)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<GimbalState>());
  for (float component : state.q) {
    putF32(p, component);
  }
  putF32(p, state.yaw);
  putF32(p, state.pitch);
  return seal(Header::kGimbalState, p);
}

inline std::vector<uint8_t> encode(const ShootState & state)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<ShootState>());
  putF32(p, state.bullet_speed);
  putU16(p, state.bullet_count);
  return seal(Header::kShootState, p);
}

inline std::vector<uint8_t> encode(const LinkStatus & status)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<LinkStatus>());
  p.push_back(status.proto_version);
  p.push_back(status.timeout_flags);
  putU16(p, status.rx_count_a1);
  putU16(p, status.rx_count_a2);
  putU16(p, status.rx_count_a3);
  return seal(Header::kLinkStatus, p);
}

inline std::vector<uint8_t> encode(const ChassisState & state)
{
  std::vector<uint8_t> p;
  p.reserve(payloadSize<ChassisState>());
  putF32(p, state.vx);
  putF32(p, state.vy);
  putF32(p, state.w);
  putF32(p, state.yaw_odom);
  p.push_back(state.flags);
  return seal(Header::kChassisState, p);
}

// --- decode。入参 payload 指向 frame + 2，长度已由 FrameParser 保证。---

inline ChassisCmd decodeChassisCmd(const uint8_t * p)
{
  ChassisCmd cmd;
  cmd.vx = getF32(p);
  cmd.vy = getF32(p + 4);
  cmd.w = getF32(p + 8);
  return cmd;
}

inline GimbalCmd decodeGimbalCmd(const uint8_t * p)
{
  GimbalCmd cmd;
  cmd.yaw = getF32(p);
  cmd.pitch = getF32(p + 4);
  cmd.gimbal_enable = p[8];
  cmd.fire_request = p[9];
  return cmd;
}

inline DecisionCmd decodeDecisionCmd(const uint8_t * p)
{
  DecisionCmd cmd;
  cmd.gimbal_permit = p[0];
  cmd.fire_permit = p[1];
  return cmd;
}

inline GimbalState decodeGimbalState(const uint8_t * p)
{
  GimbalState state;
  for (std::size_t i = 0; i < 4; ++i) {
    state.q[i] = getF32(p + 4 * i);
  }
  state.yaw = getF32(p + 16);
  state.pitch = getF32(p + 20);
  return state;
}

inline ShootState decodeShootState(const uint8_t * p)
{
  ShootState state;
  state.bullet_speed = getF32(p);
  state.bullet_count = getU16(p + 4);
  return state;
}

inline LinkStatus decodeLinkStatus(const uint8_t * p)
{
  LinkStatus status;
  status.proto_version = p[0];
  status.timeout_flags = p[1];
  status.rx_count_a1 = getU16(p + 2);
  status.rx_count_a2 = getU16(p + 4);
  status.rx_count_a3 = getU16(p + 6);
  return status;
}

inline ChassisState decodeChassisState(const uint8_t * p)
{
  ChassisState state;
  state.vx = getF32(p);
  state.vy = getF32(p + 4);
  state.w = getF32(p + 8);
  state.yaw_odom = getF32(p + 12);
  state.flags = p[16];
  return state;
}

}  // namespace sentry_bridge::protocol

#endif  // SENTRY_BRIDGE__CODEC_HPP_
