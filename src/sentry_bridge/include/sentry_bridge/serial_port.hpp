// POSIX 串口封装。非阻塞读 + **有时间预算**的机会式合并写。
//
// 对 CDC 而言波特率是摆设（协议 §1），但 pty 与 USB-TTL 回退路径下仍需设置，故保留参数。
#ifndef SENTRY_BRIDGE__SERIAL_PORT_HPP_
#define SENTRY_BRIDGE__SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <sys/types.h>
#include <vector>

namespace sentry_bridge
{

/// `writeFrames` 的结果。
///
/// ⚠ `stalled` 与 `port_error` 是两种不同的故障，**处置方式相反**：
///  - `port_error`：fd 真的坏了（EIO/ENXIO/POLLHUP…）→ 关闭并周期重开。
///  - `stalled`：对端不把数据取走，本次超出时间预算主动放弃 → **端口没坏，重开也没用**
///    （CDC 还在枚举着，重开不会让对面开始收数）。只能记账，等下一个下行周期。
///    真正判定"对端死了"的是上行超时：电控卡死时它也不再发 `0xB1`，degraded 走那条路。
struct WriteOutcome
{
  std::size_t frames_written{0};  ///< **完整**交给内核的帧数（→ `tx_frames` 计数基准）
  std::size_t bytes_dropped{0};   ///< 放弃时尚未写出的字节数
  bool stalled{false};
  bool port_error{false};
};

class SerialPort
{
public:
  /// 单次 `writeFrames` 的时间预算（ms）。取值依据见 `serial_port.cpp` 里的说明。
  static constexpr int kWriteBudgetMs = 2;

  SerialPort() = default;
  ~SerialPort();

  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;

  /// 打开并配置为 raw 模式。失败时返回 false，错误信息写入 error。
  bool open(const std::string & device, int baudrate, std::string & error);
  void close();
  bool isOpen() const { return fd_ >= 0; }

  /// 非阻塞读。返回读到的字节数，0 = 暂无数据，-1 = 错误（含对端关闭）。
  ssize_t read(uint8_t * buffer, std::size_t capacity);

  /// 写整帧队列。按协议 §1.1 做机会式合并：把队列里**已有**的帧拼成不超过
  /// kMaxWriteChunk(63) 字节的块，一次 write()。绝不为凑长度而等待下一帧。
  ///
  /// **总耗时有上限 kWriteBudgetMs**，对端不收数时放弃而不是重试到底 —— 本函数跑在
  /// 定时器回调里，无界重试会锁死整个单线程执行器。详见 .cpp 里的说明与 `WriteOutcome`。
  WriteOutcome writeFrames(const std::vector<std::vector<uint8_t>> & frames, std::string & error);

private:
  int fd_{-1};
};

}  // namespace sentry_bridge

#endif  // SENTRY_BRIDGE__SERIAL_PORT_HPP_
