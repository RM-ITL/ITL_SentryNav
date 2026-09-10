// 编解码往返 + 线上长度锁定。协议 §4/§5/§6 的表格与代码不许漂移。
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_bridge/codec.hpp"

using namespace sentry_bridge::protocol;  // NOLINT(build/namespaces)

TEST(Codec, 每个包的整帧长度与协议表格一致)
{
  EXPECT_EQ(encode(ChassisCmd{}).size(), 15U);   // §6.1
  EXPECT_EQ(encode(GimbalCmd{}).size(), 13U);    // §6.2
  EXPECT_EQ(encode(DecisionCmd{}).size(), 5U);   // §6.3
  EXPECT_EQ(encode(GimbalState{}).size(), 27U);  // §6.4
  EXPECT_EQ(encode(ShootState{}).size(), 9U);    // §6.5
  EXPECT_EQ(encode(LinkStatus{}).size(), 11U);   // §6.6
  EXPECT_EQ(encode(ChassisState{}).size(), 20U); // §6.6.1
}

TEST(Codec, 所有帧都装得进一个CDC端点)
{
  // 协议 §1：单帧 ≤64 B
  EXPECT_LE(encode(GimbalState{}).size(), kEndpointSize);
  EXPECT_LE(encode(ChassisState{}).size(), kEndpointSize);
  EXPECT_LE(encode(LinkStatus{}).size(), kEndpointSize);
}

TEST(Codec, 小端float32按线上位模式读取)
{
  const uint8_t one_le[] = {0x00U, 0x00U, 0x80U, 0x3FU};
  EXPECT_FLOAT_EQ(readFloat32LE(one_le), 1.0F);
}

TEST(Codec, seal拒绝无法放入LEN字段的payload)
{
  const auto maximum = seal(Header::kDecisionCmd, std::vector<uint8_t>(kMaxPayloadLength, 0xA5U));
  EXPECT_EQ(maximum.size(), kMaxWireLength);
  EXPECT_EQ(maximum[1], 0xFFU);
  EXPECT_THROW(
    seal(Header::kDecisionCmd, std::vector<uint8_t>(kMaxPayloadLength + 1U, 0xA5U)),
    std::length_error);
}

TEST(Codec, finiteFloat32拒绝窄化后会变成Inf的double)
{
  const double max_float = static_cast<double>(std::numeric_limits<float>::max());
  EXPECT_TRUE(finiteFloat32(max_float));
  EXPECT_TRUE(finiteFloat32(-max_float));
  EXPECT_FALSE(finiteFloat32(max_float * 2.0));
  EXPECT_FALSE(finiteFloat32(std::numeric_limits<double>::infinity()));
  EXPECT_FALSE(finiteFloat32(std::numeric_limits<double>::quiet_NaN()));
}

TEST(Codec, LEN字段是整帧总长而不是payload长度)
{
  // 协议 §4.2 —— 这是两侧最容易理解不一致的地方，单独立测
  const auto frame = encode(ChassisCmd{});
  EXPECT_EQ(frame[1], frame.size());
  EXPECT_EQ(frame[1], 15U);
}

TEST(Codec, 帧头即owner边界)
{
  EXPECT_EQ(encode(ChassisCmd{})[0], 0xA1);
  EXPECT_EQ(encode(GimbalCmd{})[0], 0xA2);
  EXPECT_EQ(encode(DecisionCmd{})[0], 0xA3);
  EXPECT_EQ(encode(GimbalState{})[0], 0xB1);
  EXPECT_EQ(encode(ShootState{})[0], 0xB2);
  EXPECT_EQ(encode(LinkStatus{})[0], 0xB3);
  EXPECT_EQ(encode(ChassisState{})[0], 0xB4);
}

TEST(Codec, ChassisCmd往返无损)
{
  ChassisCmd sent;
  sent.vx = 1.25F;
  sent.vy = -0.5F;
  sent.w = 2.0F;  // verify_spin_nav 的基线指令值
  const auto frame = encode(sent);
  const auto got = decodeChassisCmd(frame.data() + 2);
  EXPECT_FLOAT_EQ(got.vx, sent.vx);
  EXPECT_FLOAT_EQ(got.vy, sent.vy);
  EXPECT_FLOAT_EQ(got.w, sent.w);
}

TEST(Codec, GimbalCmd的两个正交布尔独立往返)
{
  // 协议 §6.2：旧 mode 枚举拆成 gimbal_enable / fire_request
  for (uint8_t enable = 0; enable <= 1; ++enable) {
    for (uint8_t fire = 0; fire <= 1; ++fire) {
      GimbalCmd sent;
      sent.yaw = 0.3F;
      sent.pitch = -0.1F;
      sent.gimbal_enable = enable;
      sent.fire_request = fire;
      const auto got = decodeGimbalCmd(encode(sent).data() + 2);
      EXPECT_EQ(got.gimbal_enable, enable);
      EXPECT_EQ(got.fire_request, fire);
      EXPECT_FLOAT_EQ(got.yaw, sent.yaw);
      EXPECT_FLOAT_EQ(got.pitch, sent.pitch);
    }
  }
}

TEST(Codec, GimbalState往返无损且不含时间戳和yaw_odom)
{
  GimbalState sent;
  sent.q = {{0.7071F, 0.0F, 0.0F, 0.7071F}};
  sent.yaw = 1.57F;
  sent.pitch = -0.2F;
  const auto got = decodeGimbalState(encode(sent).data() + 2);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_FLOAT_EQ(got.q[i], sent.q[i]);
  }
  EXPECT_FLOAT_EQ(got.yaw, sent.yaw);
  EXPECT_FLOAT_EQ(got.pitch, sent.pitch);
  // B1 当前只含 q/yaw/pitch；yaw_odom 在 B4，不含 MCU 本地时间戳。
  EXPECT_EQ(wireSize<GimbalState>(), 27U);
}

TEST(Codec, ChassisState往返无损含限幅位)
{
  ChassisState sent;
  sent.vx = 0.8F;
  sent.vy = -0.3F;
  sent.w = 1.955F;  // verify_spin_nav 实测值
  sent.yaw_odom = 0.5236F;  // 30°
  sent.flags = 0x01U;       // 功率限幅
  const auto got = decodeChassisState(encode(sent).data() + 2);
  EXPECT_FLOAT_EQ(got.vx, sent.vx);
  EXPECT_FLOAT_EQ(got.vy, sent.vy);
  EXPECT_FLOAT_EQ(got.w, sent.w);
  EXPECT_FLOAT_EQ(got.yaw_odom, sent.yaw_odom);
  EXPECT_EQ(got.flags & 0x01U, 0x01U);
}

TEST(Codec, LinkStatus的三个对端计数器往返无损)
{
  LinkStatus sent;
  sent.proto_version = kProtoVersion;
  sent.timeout_flags = 0x05U;   // bit0 + bit2
  sent.rx_count_a1 = 65530U;    // 接近回绕点
  sent.rx_count_a2 = 1234U;
  sent.rx_count_a3 = 7U;
  const auto got = decodeLinkStatus(encode(sent).data() + 2);
  EXPECT_EQ(got.proto_version, kProtoVersion);
  EXPECT_EQ(got.timeout_flags, 0x05U);
  EXPECT_EQ(got.rx_count_a1, 65530U);
  EXPECT_EQ(got.rx_count_a2, 1234U);
  EXPECT_EQ(got.rx_count_a3, 7U);
}

TEST(Codec, LinkStatusV3GoldenBytes)
{
  const LinkStatus status{3U, 0x05U, 0x1234U, 0xABCDU, 0xFFFFU};
  const std::vector<uint8_t> expected{
    0xB3, 0x0B, 0x03, 0x05, 0x34, 0x12, 0xCD, 0xAB, 0xFF, 0xFF, 0x45};
  EXPECT_EQ(kProtoVersion, 3U);
  EXPECT_EQ(encode(status), expected);
}

TEST(Codec, CRC8覆盖前LEN减一字节)
{
  auto frame = encode(ChassisCmd{});
  const uint8_t stored = frame.back();
  EXPECT_EQ(crc8(frame.data(), frame.size() - 1), stored);
  // 改动 payload 任意一位，CRC 必须变
  frame[5] ^= 0x01U;
  EXPECT_NE(crc8(frame.data(), frame.size() - 1), stored);
}

// ---------------------------------------------------------------------------
// CRC8 测试向量。协议 §4.4 的表格必须与这里逐条一致。
// ---------------------------------------------------------------------------

namespace
{

/// 裁判系统那套 CRC8：**反射式**（LSB-first，等价多项式 0x8C，初值 0xFF）。
///
/// ⚠ 这个实现**只存在于测试里**，故意不进 `protocol.hpp` —— 免得有人误用。它的唯一作用是
/// 把"本实现与裁判系统不等价"这件事变成一条会红的断言，而不是一句会被人忽略的注释。
/// 电控确认用哪一套之后，改 `protocol.hpp` 的 `crc8`，本文件的向量表跟着变红。
uint8_t crc8Referee(const uint8_t * data, std::size_t len)
{
  uint8_t crc = 0xFFU;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x01U) ? static_cast<uint8_t>((crc >> 1) ^ 0x8CU)
                          : static_cast<uint8_t>(crc >> 1);
    }
  }
  return crc;
}

}  // namespace

TEST(Crc8, 本实现的测试向量被锁死)
{
  // 协议 §4.4 的第一列。改了 crc8 就必须同步改文档表格。
  const uint8_t two_bytes[] = {0xA5, 0x5A};
  EXPECT_EQ(crc8(two_bytes, 2), 0xACU);

  auto zero_frame = encode(ChassisCmd{});
  EXPECT_EQ(crc8(zero_frame.data(), zero_frame.size() - 1), 0x26U)
    << "0xA1 全零 payload 的前 14 B";

  auto typical = encode(ChassisCmd{1.0F, -0.5F, 2.0F});
  EXPECT_EQ(crc8(typical.data(), typical.size() - 1), 0xC0U)
    << "0xA1 vx=1.0 vy=-0.5 w=2.0 的前 14 B";
}

TEST(Crc8, 反射式参考实现与官方CRC8_TAB一致)
{
  // 官方 CRC.c 的 CRC8_TAB 前 16 项。table[i] = 反射式(单字节 i, 初值 0)。
  // 这条锁住"裁判系统那套是反射式"这个判断本身 —— 它是下一条用例的前提。
  const uint8_t official[16] = {0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83,
    0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41};
  for (uint8_t i = 0; i < 16U; ++i) {
    uint8_t crc = i;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x01U) ? static_cast<uint8_t>((crc >> 1) ^ 0x8CU)
                          : static_cast<uint8_t>(crc >> 1);
    }
    EXPECT_EQ(crc, official[i]) << "CRC8_TAB[" << static_cast<int>(i) << "]";
  }
}

TEST(Crc8, 本实现与裁判系统不等价所以参数必须连位序一起定)
{
  // §10 待定项 1 的核心：光说"多项式 0x31 / 初值 0xFF"不足以让两侧对上。
  // 电控回一句"我们就是用裁判系统那套"，双方都会以为对齐了，然后每一帧 CRC 失败 ——
  // 现场表现是"串口完全不通"，属最难查的那类故障。
  const uint8_t two_bytes[] = {0xA5, 0x5A};
  EXPECT_EQ(crc8Referee(two_bytes, 2), 0x35U);
  EXPECT_NE(crc8(two_bytes, 2), crc8Referee(two_bytes, 2));

  auto zero_frame = encode(ChassisCmd{});
  EXPECT_EQ(crc8Referee(zero_frame.data(), zero_frame.size() - 1), 0x9BU);
  EXPECT_NE(
    crc8(zero_frame.data(), zero_frame.size() - 1),
    crc8Referee(zero_frame.data(), zero_frame.size() - 1));

  // ⚠ 空输入两者相同（都只剩初值），所以联调时**不能只拿空 payload 验对齐**，那是假通过
  const uint8_t empty[1] = {0};
  EXPECT_EQ(crc8(empty, 0), crc8Referee(empty, 0));
  EXPECT_EQ(crc8(empty, 0), kCrc8Init);
}

TEST(Codec, 未注册帧头没有期望长度)
{
  EXPECT_FALSE(expectedFrameLength(0xCF).has_value());  // 裁判系统已改直连，§5.3
  EXPECT_FALSE(expectedFrameLength(0x00).has_value());
  EXPECT_FALSE(expectedFrameLength(0xFF).has_value());
  EXPECT_TRUE(expectedFrameLength(0xB4).has_value());
}
