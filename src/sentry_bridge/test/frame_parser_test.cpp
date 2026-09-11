// 解析状态机：协议 §4.3 七步规则的逐条负例测试。
//
// 这些用例是本包的核心价值——CDC 上真正会咬人的是粘包/断包，而不是位翻转。
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "sentry_bridge/codec.hpp"
#include "sentry_bridge/frame_parser.hpp"

using namespace sentry_bridge::protocol;  // NOLINT(build/namespaces)

namespace
{

void feed(FrameParser & parser, const std::vector<uint8_t> & bytes)
{
  parser.append(bytes.data(), bytes.size());
}

GimbalState sampleGimbalState()
{
  GimbalState state;
  state.q = {{1.0F, 0.0F, 0.0F, 0.0F}};
  state.yaw = 0.75F;
  state.pitch = -0.25F;
  return state;
}

}  // namespace

TEST(FrameParser, RejectLegacyLinkStatusAndResynchronize)
{
  FrameParser parser;
  // The old v2 B3 has 12 payload bytes; v3 expects 8, even with a valid CRC.
  feed(parser, seal(Header::kLinkStatus, {2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}));
  feed(parser, encode(LinkStatus{3, 0, 1, 2, 3}));
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].payload.size(), 8U);
  EXPECT_EQ(decodeLinkStatus(frames[0].payload.data()).proto_version, 3U);
  EXPECT_GE(parser.counters().length_mismatches, 1U);
}

TEST(FrameParser, 单帧正常解析)
{
  FrameParser parser;
  feed(parser, encode(sampleGimbalState()));
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].header, 0xB1);
  EXPECT_EQ(frames[0].payload.size(), payloadSize<GimbalState>());
  EXPECT_EQ(parser.counters().parser_slides, 0U);
  EXPECT_FLOAT_EQ(decodeGimbalState(frames[0].payload.data()).yaw, 0.75F);
}

TEST(FrameParser, 粘包一次read多帧全部解出)
{
  // 协议 §4.3 规则 1：不假定"一次 read() = 一帧"
  FrameParser parser;
  std::vector<uint8_t> stream;
  for (const auto & bytes : {encode(sampleGimbalState()), encode(ShootState{}),
       encode(ChassisState{}), encode(LinkStatus{})}) {
    stream.insert(stream.end(), bytes.begin(), bytes.end());
  }
  feed(parser, stream);
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 4U);
  EXPECT_EQ(frames[0].header, 0xB1);
  EXPECT_EQ(frames[1].header, 0xB2);
  EXPECT_EQ(frames[2].header, 0xB4);
  EXPECT_EQ(frames[3].header, 0xB3);
  EXPECT_EQ(parser.counters().parser_slides, 0U);
}

TEST(FrameParser, 断包逐字节喂入也能解出)
{
  FrameParser parser;
  const auto frame = encode(sampleGimbalState());
  for (std::size_t i = 0; i + 1 < frame.size(); ++i) {
    parser.append(&frame[i], 1);
    EXPECT_TRUE(parser.parse().empty()) << "第 " << i << " 字节后不应交付";
  }
  parser.append(&frame.back(), 1);
  EXPECT_EQ(parser.parse().size(), 1U);
}

TEST(FrameParser, 帧中间被截断后续帧仍能重同步)
{
  // 最现实的故障：上一帧尾部丢了几个字节
  FrameParser parser;
  auto truncated = encode(sampleGimbalState());
  truncated.resize(truncated.size() - 4);
  feed(parser, truncated);
  feed(parser, encode(ChassisState{}));
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].header, 0xB4);
  EXPECT_GT(parser.counters().parser_slides, 0U);  // 靠滑窗找回同步
}

TEST(FrameParser, 前置垃圾字节被滑掉且计数)
{
  FrameParser parser;
  feed(parser, {0x00, 0x11, 0xFF, 0x7E});  // 都不是注册帧头
  feed(parser, encode(ChassisState{}));
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(parser.counters().unknown_headers, 4U);
  EXPECT_EQ(parser.counters().parser_slides, 4U);
}

TEST(FrameParser, CRC失败的帧被丢弃且不阻塞后续帧)
{
  FrameParser parser;
  auto corrupted = encode(sampleGimbalState());
  corrupted[10] ^= 0x01U;  // 翻转 payload 里一位
  feed(parser, corrupted);
  feed(parser, encode(ShootState{}));
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].header, 0xB2);
  EXPECT_EQ(parser.counters().crc_failures, 1U);
}

TEST(FrameParser, CRC正确但非法payload仍被拒绝)
{
  FrameParser parser;

  // NaN 不能进入控制状态；CRC 正确也不能绕过 payload 语义校验。
  auto nan_cmd = encode(ChassisCmd{NAN, 0.0F, 0.0F});
  feed(parser, nan_cmd);
  EXPECT_TRUE(parser.parse().empty());
  EXPECT_EQ(parser.counters().invalid_payloads, 1U);

  // B1 的全零四元数不能表示旋转，即使 CRC 正确也不能交给业务层。
  GimbalState zero_state;
  zero_state.q = {{0.0F, 0.0F, 0.0F, 0.0F}};
  auto zero_quaternion = encode(zero_state);
  feed(parser, zero_quaternion);
  EXPECT_TRUE(parser.parse().empty());
  EXPECT_EQ(parser.counters().invalid_payloads, 2U);

  // B4 的 flags 只有 bit0 已定义，其他位不能静默进入诊断状态。
  auto bad_flags = encode(ChassisState{});
  bad_flags[18] = 0x02U;
  bad_flags.back() = crc8(bad_flags.data(), bad_flags.size() - 1);
  feed(parser, bad_flags);
  EXPECT_TRUE(parser.parse().empty());
  EXPECT_EQ(parser.counters().invalid_payloads, 3U);

  // 布尔字段和 B2 浮点也不能靠 CRC 绕过语义校验。
  auto bad_boolean = encode(GimbalCmd{});
  bad_boolean[10] = 2U;  // gimbal_enable 的整帧偏移
  bad_boolean.back() = crc8(bad_boolean.data(), bad_boolean.size() - 1);
  feed(parser, bad_boolean);
  EXPECT_TRUE(parser.parse().empty());
  EXPECT_EQ(parser.counters().invalid_payloads, 4U);

  const auto bad_shoot = encode(
    ShootState{std::numeric_limits<float>::infinity(), 0U});
  feed(parser, bad_shoot);
  EXPECT_TRUE(parser.parse().empty());
  EXPECT_EQ(parser.counters().invalid_payloads, 5U);
}

TEST(FrameParser, LEN不符期望值时丢弃并记录期望与实际)
{
  FrameParser parser;
  auto bad = encode(ChassisState{});
  bad[1] = 33U;  // 声明 33 而实际期望 20
  bad.back() = crc8(bad.data(), bad.size() - 1);  // 连 CRC 都算对，只有 LEN 错
  feed(parser, bad);
  feed(parser, encode(ShootState{}));
  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_EQ(frames[0].header, 0xB2);
  EXPECT_EQ(parser.counters().length_mismatches, 1U);
  EXPECT_EQ(parser.counters().last_expected_length, 20U);
  EXPECT_EQ(parser.counters().last_actual_length, 33U);
}

TEST(FrameParser, 滑窗只前进一字节不按LEN跳过整帧)
{
  // 协议 §4.3 强调项。构造"合法帧头 + 正确 LEN + 完整好帧藏在 payload 位置"的流：
  // 若实现信任 LEN 去跳过整帧，就会把内嵌的好帧一起跳掉。
  //
  // 注意流必须够长（≥ 声明的 27 字节），否则解析器只是在等更多数据、还没走到 CRC 那一步——
  // 那种情况下测不到滑窗行为。
  FrameParser parser;
  const auto good = encode(ChassisState{});
  std::vector<uint8_t> stream;
  stream.push_back(0xB1);  // 合法帧头，但后面接的不是真的 B1 帧
  stream.push_back(27U);   // LEN 与 B1 的期望长度一致，所以只有 CRC 能发现问题
  stream.insert(stream.end(), good.begin(), good.end());
  stream.resize(40U, 0x00);  // 补到超过 27，逼解析器真的去算 CRC
  feed(parser, stream);

  const auto frames = parser.parse();
  ASSERT_EQ(frames.size(), 1U) << "内嵌的好帧必须被滑窗找到";
  EXPECT_EQ(frames[0].header, 0xB4);
  EXPECT_EQ(parser.counters().crc_failures, 1U) << "假 B1 帧应被 CRC 拦下";
  EXPECT_GT(parser.counters().parser_slides, 0U);
}

TEST(FrameParser, 不完整帧只等待不误判)
{
  // 与上一条互补：LEN 合法但字节还没到齐时，必须"等"，不能丢弃也不能交付。
  FrameParser parser;
  auto frame = encode(GimbalState{});
  frame.resize(frame.size() - 1);  // 差最后一个字节
  feed(parser, frame);
  EXPECT_TRUE(parser.parse().empty());
  EXPECT_EQ(parser.counters().parser_slides, 0U) << "等待不是错误，不该滑窗";
  EXPECT_EQ(parser.counters().crc_failures, 0U);
}

TEST(FrameParser, 缓冲溢出时丢弃旧字节并计数)
{
  FrameParser parser;
  std::vector<uint8_t> garbage(FrameParser::kMaxBufferBytes + 128, 0x00);
  feed(parser, garbage);
  EXPECT_GT(parser.counters().parser_overflows, 0U);
  EXPECT_LE(parser.buffered(), FrameParser::kMaxBufferBytes);
  // 溢出后仍能正常解析新帧
  parser.parse();
  feed(parser, encode(ShootState{}));
  EXPECT_EQ(parser.parse().size(), 1U);
}

TEST(FrameParser, 逐帧头分桶计数)
{
  FrameParser parser;
  feed(parser, encode(sampleGimbalState()));
  feed(parser, encode(sampleGimbalState()));
  feed(parser, encode(ChassisState{}));
  parser.parse();
  EXPECT_EQ(parser.counters().rx_frames[0xB1], 2U);
  EXPECT_EQ(parser.counters().rx_frames[0xB4], 1U);
  EXPECT_EQ(parser.counters().rx_frames[0xB2], 0U);
}
