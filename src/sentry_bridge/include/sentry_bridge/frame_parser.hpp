// 环形缓冲 + 滑窗重同步解析器：协议 §4.3 的七步规则，逐条实现。
//
// 设计要点（都是协议里写死的）：
//  - 不假定"一次 read() = 一帧"：只往缓冲追加，解析独立进行
//  - 滑窗**只前进 1 字节**：任何"按 LEN 跳过整帧"的快捷做法在坏数据下会放大错位
//  - 每种失败都有独立计数器（§9），parser_slides 是粘包/断包的直接指标
#ifndef SENTRY_BRIDGE__FRAME_PARSER_HPP_
#define SENTRY_BRIDGE__FRAME_PARSER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <vector>

#include "sentry_bridge/protocol.hpp"

namespace sentry_bridge::protocol
{

/// §9 诊断计数器。
struct ParserCounters
{
  std::array<uint64_t, 256> rx_frames{};  // 逐帧头收帧计数
  uint64_t unknown_headers{0};
  uint64_t length_mismatches{0};
  uint64_t crc_failures{0};
  uint64_t invalid_payloads{0};
  uint64_t parser_slides{0};   // 滑窗重同步次数
  uint64_t parser_overflows{0};
  uint8_t last_expected_length{0};
  uint8_t last_actual_length{0};
};

/// 解析出的一帧：header + payload（已剥掉 HEADER/LEN/CRC8）。
struct Frame
{
  uint8_t header{0};
  std::vector<uint8_t> payload;
};

class FrameParser
{
public:
  /// 缓冲上限。取 4 KB：远大于最长帧，同时保证异常流量下不会无界增长。
  static constexpr std::size_t kMaxBufferBytes = 4096;

  /// 追加收到的字节。溢出时从头部丢弃（保留较新的数据，因为新数据里才可能有完整帧）。
  void append(const uint8_t * data, std::size_t len)
  {
    for (std::size_t i = 0; i < len; ++i) {
      buffer_.push_back(data[i]);
    }
    while (buffer_.size() > kMaxBufferBytes) {
      buffer_.pop_front();
      ++counters_.parser_overflows;
    }
  }

  /// 尽可能多地解析出完整帧。返回本次解析出的帧，按到达顺序。
  std::vector<Frame> parse()
  {
    std::vector<Frame> frames;
    while (true) {
      // 规则 2/3：缓冲首字节必须是已注册帧头
      if (buffer_.empty()) {
        break;
      }
      const auto expected = expectedFrameLength(buffer_.front());
      if (!expected.has_value()) {
        ++counters_.unknown_headers;
        slide();
        continue;
      }
      if (buffer_.size() < 2) {
        break;  // 规则 3：还读不到 LEN
      }

      // 规则 4：校验 LEN。本协议全为定长帧，LEN 必须精确等于期望值。
      // 不信任 LEN 去跳过——一个坏字节能让解析器跳丢一片。
      const uint8_t declared = buffer_[1];
      if (declared != static_cast<uint8_t>(*expected)) {
        counters_.last_expected_length = static_cast<uint8_t>(*expected);
        counters_.last_actual_length = declared;
        ++counters_.length_mismatches;
        slide();
        continue;
      }

      // 规则 5：等够字节
      if (buffer_.size() < *expected) {
        break;
      }

      // 规则 6：CRC8 覆盖前 LEN-1 字节
      std::vector<uint8_t> frame(*expected);
      for (std::size_t i = 0; i < *expected; ++i) {
        frame[i] = buffer_[i];
      }
      if (crc8(frame.data(), *expected - 1) != frame[*expected - 1]) {
        ++counters_.crc_failures;
        slide();
        continue;
      }

      // CRC 正确仍不代表 payload 有效：NaN/Inf、非法布尔、零四元数和非法 flags
      // 都必须在进入业务层前拦住。B3 保留 timeout bits 由 bridge 做可见的 degraded 处理，
      // 因而 payloadBytesValid 对 B3 只检查长度。
      if (!payloadBytesValid(frame[0], frame.data() + 2, *expected - kFrameOverhead)) {
        ++counters_.invalid_payloads;
        slide();
        continue;
      }

      // 规则 7：交付，缓冲前移整帧
      Frame parsed;
      parsed.header = frame[0];
      parsed.payload.assign(frame.begin() + 2, frame.end() - 1);
      ++counters_.rx_frames[parsed.header];
      frames.push_back(std::move(parsed));
      for (std::size_t i = 0; i < *expected; ++i) {
        buffer_.pop_front();
      }
    }
    return frames;
  }

  const ParserCounters & counters() const { return counters_; }
  std::size_t buffered() const { return buffer_.size(); }
  void reset() { buffer_.clear(); }

private:
  /// 滑窗只前进 1 字节（协议 §4.3 强调项）。
  void slide()
  {
    buffer_.pop_front();
    ++counters_.parser_slides;
  }

  std::deque<uint8_t> buffer_;
  ParserCounters counters_;
};

}  // namespace sentry_bridge::protocol

#endif  // SENTRY_BRIDGE__FRAME_PARSER_HPP_
