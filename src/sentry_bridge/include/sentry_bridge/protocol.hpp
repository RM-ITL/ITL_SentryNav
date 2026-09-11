// 串口协议编解码：本包 PROTOCOL.md 的代码真源（§11）。
//
// 封装：HEADER(1) | LEN(1) | payload(n) | CRC8(1)，LEN 是**整帧总长** = n + 3（§4.2）。
// 本文件用 static_assert 把每个包的线上长度锁在编译期——协议表格与代码不可能悄悄漂移。
#ifndef SENTRY_BRIDGE__PROTOCOL_HPP_
#define SENTRY_BRIDGE__PROTOCOL_HPP_

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <vector>

namespace sentry_bridge::protocol
{

/// 协议版本，与 LinkStatus.proto_version 比对（§6.6）。
constexpr uint8_t kProtoVersion = 3;

/// USB FS 批量端点的 `wMaxPacketSize`（STM32 CDC 就是 64）。
///
/// ⚠ 它**不是帧长上限**。超过端点大小的传输由主机控制器与设备栈自动切分成多个包，对读写
/// 调用透明。它真正约束的只有一件事：**单次传输长度不得为它的整数倍**（ZLP，§1.1）。
///
/// 早期版本把它写成"单帧上限 ≤64 B"，出处是 ZJU 协议里一句"单个包大小最好小于 64Byte"
/// 的经验（无理由），被升格成了物理约束，并由此推出过一套不必要的分片设计。反例：ZJU 自己的
/// `0xA4 GlobalPath` 整帧正好 64 B，跑在 ttyACM 上。
constexpr std::size_t kEndpointSize = 64;

/// 单次 write() 的合并上限。取 63 而非 64：len % 64 != 0 永远成立，绕开 ZLP（§1.1）。
constexpr std::size_t kMaxWriteChunk = 63;

/// 封装开销：HEADER + LEN + CRC8。
constexpr std::size_t kFrameOverhead = 3;

/// LEN 是 uint8，且表示整帧长度；这是通用 seal() 能接受的最大 payload。
constexpr std::size_t kMaxWireLength = std::numeric_limits<uint8_t>::max();
constexpr std::size_t kMaxPayloadLength = kMaxWireLength - kFrameOverhead;

static_assert(sizeof(float) == sizeof(uint32_t), "wire float32 requires 32-bit float");
static_assert(std::numeric_limits<float>::is_iec559, "wire float32 requires IEEE-754 float");

enum class Header : uint8_t
{
  kSyncRequest = 0xA0,   // 预留
  kChassisCmd = 0xA1,    // 下行，导航拥有
  kGimbalCmd = 0xA2,     // 下行，自瞄拥有
  kDecisionCmd = 0xA3,   // 下行，决策拥有
  kSyncResponse = 0xB0,  // 预留
  kGimbalState = 0xB1,   // 上行
  kShootState = 0xB2,    // 上行
  kLinkStatus = 0xB3,    // 上行
  kChassisState = 0xB4,  // 上行
};

constexpr uint8_t toByte(Header header) { return static_cast<uint8_t>(header); }

// ---------------------------------------------------------------------------
// CRC8：**占位实现，与裁判系统的 CRC8 不等价。**
//
// ⚠ §10 待定项 1。本实现是 MSB-first（多项式 0x31、初值 0xFF）；裁判系统那套查表实现是
// **反射式**（LSB-first，等价多项式 0x8C，初值同为 0xFF —— 官方 `CRC8_TAB` 已核对，
// `table[1] == 0x5E` 正是反射式 0x8C 生成的）。同一输入结果不同：
//
//     输入                       本实现   裁判系统
//     A5 5A                       0xAC      0x35
//     0xA1 帧前 14 B（payload 全零） 0x26      0x9B
//
// 所以"多项式 0x31 / 初值 0xFF"这组参数**不足以**让两侧对上 —— 位序必须一起说清。
// 电控若回一句"我们就是用裁判系统那套"，双方都会以为已经对齐，然后每一帧 CRC 失败，
// 现场表现是"串口完全不通"，属最难查的那类故障。
//
// 定版时：改这里必须同步改协议文档 §4.4 的测试向量表，并让 codec_test 里的向量用例跟着变红。
// **两侧对同一组向量算出同一个值之前，不要认为 CRC 已经对齐。**
// ---------------------------------------------------------------------------
constexpr uint8_t kCrc8Poly = 0x31;
constexpr uint8_t kCrc8Init = 0xFF;

inline uint8_t crc8(const uint8_t * data, std::size_t len)
{
  uint8_t crc = kCrc8Init;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80U) ? static_cast<uint8_t>((crc << 1) ^ kCrc8Poly)
                          : static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

/// 判断主机对象表示的字节序。通过 unsigned-char 访问对象表示是标准允许的。
inline bool hostIsLittleEndian()
{
  const uint16_t probe = 1U;
  return *reinterpret_cast<const uint8_t *>(&probe) == 1U;
}

/// 按协议的小端序读取一个 wire float32。
///
/// 不能直接把 payload 字节 memcpy 到 float：那会把主机字节序误当成线上字节序，
/// 在常见 little-endian 主机上不明显，但会让语义校验在 big-endian 主机上读错。
inline float readFloat32LE(const uint8_t * bytes)
{
  uint8_t host_bytes[sizeof(float)]{};
  if (hostIsLittleEndian()) {
    for (std::size_t i = 0; i < sizeof(float); ++i) {
      host_bytes[i] = bytes[i];
    }
  } else {
    for (std::size_t i = 0; i < sizeof(float); ++i) {
      host_bytes[i] = bytes[sizeof(float) - 1U - i];
    }
  }
  float value = 0.0F;
  std::memcpy(&value, host_bytes, sizeof(value));
  return value;
}

/// 检查一个 ROS double 能否安全窄化为线上 float32 且仍保持有限。
///
/// 仅 `std::isfinite(double)` 不够：超过 float32 最大值的有限 double 在转换时
/// 可能变成 +Inf，随后会把非法控制帧交给串口。发送前必须先做范围检查。
inline bool finiteFloat32(double value)
{
  constexpr double kFloat32Max = static_cast<double>(std::numeric_limits<float>::max());
  return std::isfinite(value) && std::abs(value) <= kFloat32Max;
}

// ---------------------------------------------------------------------------
// 包定义。payload 布局按协议 §6 的偏移表，小端紧排、无填充。
// ---------------------------------------------------------------------------

/// §6.1 `0xA1`，整帧 15 B。**没有 mode 字段**（§2.1）：小陀螺就是 w。
struct ChassisCmd
{
  float vx{0.0F};  // 云台系前向 m/s
  float vy{0.0F};  // 云台系左向 m/s
  float w{0.0F};   // 底盘角速度 rad/s，逆时针正
};

/// §6.2 `0xA2`，整帧 13 B。mode 枚举已拆成两个正交布尔。
struct GimbalCmd
{
  float yaw{0.0F};
  float pitch{0.0F};
  uint8_t gimbal_enable{0};  // 自瞄是否正在控制云台
  uint8_t fire_request{0};   // 自瞄认为能打中；**不是**开火命令
};

/// §6.3 `0xA3`，整帧 5 B。许可位一律 fail-closed。
struct DecisionCmd
{
  uint8_t gimbal_permit{0};
  uint8_t fire_permit{0};
};

/// §6.4 `0xB1`，整帧 27 B。yaw_odom 已移出本帧（→ ChassisState）。
/// 不包含 MCU 本地时间戳；跨设备时间对齐不属于当前协议。
struct GimbalState
{
  std::array<float, 4> q{{1.0F, 0.0F, 0.0F, 0.0F}};  // wxyz
  float yaw{0.0F};                                   // 绝对偏航角
  float pitch{0.0F};
};

/// §6.5 `0xB2`，整帧 9 B。
struct ShootState
{
  float bullet_speed{0.0F};
  uint16_t bullet_count{0};
};

/// §6.6 `0xB3`，整帧 11 B。v3 删除旧裁判兼容字段，超时位改为当前状态。
struct LinkStatus
{
  uint8_t proto_version{0};
  uint8_t timeout_flags{0};   // bit0/1/2 = A1/A2/A3 当前超时；有效新帧清对应位
  uint16_t rx_count_a1{0};    // 电控侧累计收到的合法帧数，允许回绕
  uint16_t rx_count_a2{0};
  uint16_t rx_count_a3{0};
};

/// §6.6.1 `0xB4`，整帧 20 B。
struct ChassisState
{
  float vx{0.0F};        // **底盘系** m/s
  float vy{0.0F};        // **底盘系** m/s
  float w{0.0F};         // 两系同值
  float yaw_odom{0.0F};  // 与上面三个量同一采样时刻
  uint8_t flags{0};      // bit0 = 本周期发生过功率限幅
};

// ---------------------------------------------------------------------------
// 线上长度：单一真源。协议文档 §5 的"整帧长"列必须与此一致。
// ---------------------------------------------------------------------------
template<typename T>
constexpr std::size_t payloadSize();

template<> constexpr std::size_t payloadSize<ChassisCmd>() { return 12; }
template<> constexpr std::size_t payloadSize<GimbalCmd>() { return 10; }
template<> constexpr std::size_t payloadSize<DecisionCmd>() { return 2; }
template<> constexpr std::size_t payloadSize<GimbalState>() { return 24; }
template<> constexpr std::size_t payloadSize<ShootState>() { return 6; }
template<> constexpr std::size_t payloadSize<LinkStatus>() { return 8; }
template<> constexpr std::size_t payloadSize<ChassisState>() { return 17; }

template<typename T>
constexpr std::size_t wireSize() { return payloadSize<T>() + kFrameOverhead; }

// 编译期锁死每个包的整帧长度，与协议文档 §5/§6 的表格逐条对应。
static_assert(wireSize<ChassisCmd>() == 15, "ChassisCmd 整帧必须是 15 B（协议 §6.1）");
static_assert(wireSize<GimbalCmd>() == 13, "GimbalCmd 整帧必须是 13 B（协议 §6.2）");
static_assert(wireSize<DecisionCmd>() == 5, "DecisionCmd 整帧必须是 5 B（协议 §6.3）");
static_assert(wireSize<GimbalState>() == 27, "GimbalState 整帧必须是 27 B（协议 §6.4）");
static_assert(wireSize<ShootState>() == 9, "ShootState 整帧必须是 9 B（协议 §6.5）");
static_assert(wireSize<LinkStatus>() == 11, "LinkStatus 整帧必须是 11 B（协议 §6.6）");
static_assert(wireSize<ChassisState>() == 20, "ChassisState 整帧必须是 20 B（协议 §6.6.1）");

// 保守**约定**（不是链路限制，见 kEndpointSize）：所有帧都不超过一个端点，免得依赖电控固件
// 正确处理多包传输 —— 固件若假设"一次 CDC 回调 = 一帧"，超过端点大小就会断帧（§1.1）。
// 要放宽先让电控确认它做了流式重组。当前最长 27 B，离 64 还远。
static_assert(wireSize<GimbalState>() <= kEndpointSize, "帧超过一个 CDC 端点（约定上限，§1.1）");
static_assert(wireSize<ChassisState>() <= kEndpointSize, "帧超过一个 CDC 端点（约定上限，§1.1）");
static_assert(wireSize<LinkStatus>() <= kEndpointSize, "帧超过一个 CDC 端点（约定上限，§1.1）");

/// 校验已经通过 LEN/CRC 的 payload 是否仍满足线上表示约束。
///
/// CRC 只能证明字节没有被改写，不能证明浮点数和布尔字段有物理意义。非法 payload
/// 不得交给业务层，否则它可能刷新 watchdog、覆盖上一份状态或把 NaN 送进 Eigen。
/// B3 的保留 timeout_flags 由 bridge 的 LinkStatus 处理器单独接收并锁存为 degraded，
/// 以便现场能看到具体的协议违规，而不是在解析器里静默丢掉。
inline bool payloadBytesValid(uint8_t header, const uint8_t * payload, std::size_t len)
{
  if (payload == nullptr) {
    return false;
  }
  const auto read_float = [](const uint8_t * bytes) { return readFloat32LE(bytes); };
  const auto finite = [](float value) { return std::isfinite(value); };
  const auto boolean = [](uint8_t value) { return value <= 1U; };

  switch (header) {
    case toByte(Header::kChassisCmd):
      return len == payloadSize<ChassisCmd>() && finite(read_float(payload)) &&
             finite(read_float(payload + 4)) && finite(read_float(payload + 8));
    case toByte(Header::kGimbalCmd):
      return len == payloadSize<GimbalCmd>() && finite(read_float(payload)) &&
             finite(read_float(payload + 4)) && boolean(payload[8]) && boolean(payload[9]);
    case toByte(Header::kDecisionCmd):
      return len == payloadSize<DecisionCmd>() && boolean(payload[0]) && boolean(payload[1]);
    case toByte(Header::kGimbalState): {
      if (len != payloadSize<GimbalState>()) {
        return false;
      }
      double norm_squared = 0.0;
      for (std::size_t i = 0; i < 4; ++i) {
        const float component = read_float(payload + 4 * i);
        if (!finite(component)) {
          return false;
        }
        norm_squared += static_cast<double>(component) * component;
      }
      return std::isfinite(norm_squared) && norm_squared > 1.0e-12 &&
             finite(read_float(payload + 16)) && finite(read_float(payload + 20));
    }
    case toByte(Header::kShootState):
      return len == payloadSize<ShootState>() && finite(read_float(payload));
    case toByte(Header::kLinkStatus):
      // Reserved timeout bits are handled by handleLinkStatus() so the operator sees
      // invalid_timeout_flags instead of a silent parser drop.
      return len == payloadSize<LinkStatus>();
    case toByte(Header::kChassisState):
      return len == payloadSize<ChassisState>() && finite(read_float(payload)) &&
             finite(read_float(payload + 4)) && finite(read_float(payload + 8)) &&
             finite(read_float(payload + 12)) && boolean(payload[16]);
    default:
      return false;
  }
}

/// 按帧头返回期望整帧长度；未注册帧头返回 nullopt（→ unknown_headers）。
/// 本协议全部为定长帧（§4.3 规则 4）。
inline std::optional<std::size_t> expectedFrameLength(uint8_t header)
{
  switch (header) {
    case toByte(Header::kChassisCmd): return wireSize<ChassisCmd>();
    case toByte(Header::kGimbalCmd): return wireSize<GimbalCmd>();
    case toByte(Header::kDecisionCmd): return wireSize<DecisionCmd>();
    case toByte(Header::kGimbalState): return wireSize<GimbalState>();
    case toByte(Header::kShootState): return wireSize<ShootState>();
    case toByte(Header::kLinkStatus): return wireSize<LinkStatus>();
    case toByte(Header::kChassisState): return wireSize<ChassisState>();
    default: return std::nullopt;
  }
}

}  // namespace sentry_bridge::protocol

#endif  // SENTRY_BRIDGE__PROTOCOL_HPP_
