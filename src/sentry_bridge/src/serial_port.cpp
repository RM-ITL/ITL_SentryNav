#include "sentry_bridge/serial_port.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <ctime>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include "sentry_bridge/protocol.hpp"

namespace sentry_bridge
{

namespace
{

/// 单调时钟纳秒。写预算必须用单调钟 —— 系统时钟回拨会让 deadline 永远不到。
int64_t monotonicNs()
{
  timespec ts{};
  ::clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

int pollTimeoutMs(int64_t deadline_ns)
{
  const int64_t remaining_ns = deadline_ns - monotonicNs();
  if (remaining_ns <= 0) {
    return 0;
  }
  // poll 只能接收毫秒，向上取整后仍由下一轮绝对 deadline 检查兜底。
  const int64_t remaining_ms = (remaining_ns + 999999LL) / 1000000LL;
  return static_cast<int>(std::min<int64_t>(
    remaining_ms, std::numeric_limits<int>::max()));
}

bool toSpeed(int baudrate, speed_t & speed)
{
  switch (baudrate) {
    case 9600: speed = B9600; return true;
    case 19200: speed = B19200; return true;
    case 38400: speed = B38400; return true;
    case 57600: speed = B57600; return true;
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    default: return false;
  }
}

}  // namespace

SerialPort::~SerialPort() { close(); }

bool SerialPort::open(const std::string & device, int baudrate, std::string & error)
{
  error.clear();
  close();
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    error = "open(" + device + ") failed: " + std::strerror(errno);
    return false;
  }

  // 让 bridge 先启动时阻止后续进程（尤其是 AutoAim direct）再次打开同一 tty。
  // 这是内核级的 fail-fast 防护，不替代整车组合入口把 AutoAim 设为 bridge：
  // TIOCEXCL 不能追回已经持有 fd 的进程。
  if (::ioctl(fd_, TIOCEXCL) != 0) {
    const int saved_errno = errno;
    error = "ioctl(TIOCEXCL) failed: " + std::string(std::strerror(saved_errno));
    close();
    return false;
  }

  termios tty{};
  if (::tcgetattr(fd_, &tty) != 0) {
    error = "tcgetattr failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  ::cfmakeraw(&tty);
  speed_t speed{};
  if (!toSpeed(baudrate, speed)) {
    error = "unsupported baudrate: " + std::to_string(baudrate);
    close();
    return false;
  }
  ::cfsetispeed(&tty, speed);
  ::cfsetospeed(&tty, speed);

  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CRTSCTS;   // 无硬件流控
  tty.c_cflag &= ~CSTOPB;    // 1 停止位
  tty.c_cflag &= ~PARENB;    // 无校验（帧级校验由 CRC8 负责）
  tty.c_cc[VMIN] = 0;        // 非阻塞语义：有多少读多少
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error = "tcsetattr failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }
  ::tcflush(fd_, TCIOFLUSH);
  return true;
}

void SerialPort::close()
{
  if (fd_ >= 0) {
    // TIOCEXCL is a tty-device state, not merely a property of this C++ object;
    // release it explicitly before closing so a later reopen (including the
    // bridge's own recovery path) is not rejected with EBUSY.
#ifdef TIOCNXCL
    (void)::ioctl(fd_, TIOCNXCL);
#endif
    ::close(fd_);
    fd_ = -1;
  }
}

ssize_t SerialPort::read(uint8_t * buffer, std::size_t capacity)
{
  if (fd_ < 0) {
    errno = EBADF;
    return -1;
  }
  if (capacity == 0) {
    return 0;
  }

  // fd 是 O_NONBLOCK，poll 只做一次零等待的状态采样。这样可以区分“暂时没有数据”与
  // CDC/pty 的 HUP、ERR；不能把 HUP 当成普通 EAGAIN，否则上层会永远认为端口还活着。
  pollfd pfd{fd_, static_cast<short>(POLLIN | POLLERR | POLLHUP | POLLNVAL), 0};
  int ready;
  do {
    ready = ::poll(&pfd, 1, 0);
  } while (ready < 0 && errno == EINTR);
  if (ready < 0) {
    return -1;
  }
  if (ready == 0) {
    return 0;  // 暂无数据，不是错误
  }
  if ((pfd.revents & POLLNVAL) != 0) {
    errno = EBADF;
    return -1;
  }

  const bool has_terminal_error = (pfd.revents & (POLLERR | POLLHUP)) != 0;
  if ((pfd.revents & POLLIN) == 0) {
    if (has_terminal_error) {
      errno = EIO;
    }
    return -1;
  }

  ssize_t count;
  do {
    count = ::read(fd_, buffer, capacity);
  } while (count < 0 && errno == EINTR);
  if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
    return 0;  // poll/read 之间状态变化，仍然只是暂无数据
  }
  if (count == 0 && has_terminal_error) {
    errno = EIO;
    return -1;  // HUP 已经没有可排出的数据，视为端口关闭
  }
  return count;
}

// 写预算取 2 ms 的依据：
//
//  - 最快的下行定时器是 `0xA2 GimbalCmd` 的 100 Hz（10 ms 周期），读泵是 2 ms 周期。
//    预算必须远小于下行周期（否则挤掉下一帧），又不该小到一个 USB FS 帧时间（1 ms）都等不完。
//    2 ms ≈ 两个 USB 帧，够吸收一次瞬时缓冲满，最坏只让读泵晚一个周期（内核会缓冲上行）。
//  - 控制链上**过期的帧没有价值**：真等到对端恢复，队列里那一帧早就该被下一个周期的新值
//    取代了。所以超预算的正确处置是丢弃并记账，不是攒着。
//
// ⚠ 这里绝对不能写成无界重试。`writeFrames` 跑在定时器回调里，而节点用默认单线程执行器：
// 对端一旦停止取数（固件卡死、CDC 持续 NAK、pty 读端进程死掉），内核发送缓冲填满后
// `write()` 会永远返回 EAGAIN；`continue` 式重试会 100% CPU 空转并阻塞掉执行器的**全部**
// 回调（读泵、状态、另外两条下行），进程变成 SIGINT 都收不掉的自旋僵尸。
// 同一件事在假下位机 Python 侧本来就有退避（`fake_lower_computer.py` 的 `time.sleep`）。
WriteOutcome SerialPort::writeFrames(
  const std::vector<std::vector<uint8_t>> & frames, std::string & error)
{
  error.clear();
  WriteOutcome outcome;
  if (fd_ < 0) {
    error = "port not open";
    outcome.port_error = true;
    return outcome;
  }

  struct WriteChunk
  {
    std::vector<uint8_t> bytes;
    // 只记录落在本块内的逻辑帧尾偏移。超大防御帧会跨多个块，只有最后一块记录帧尾。
    std::vector<std::size_t> frame_end_offsets;
  };

  std::vector<WriteChunk> chunks;
  WriteChunk current;
  current.bytes.reserve(protocol::kMaxWriteChunk);

  const auto push_current = [&]() {
    if (!current.bytes.empty()) {
      chunks.push_back(std::move(current));
      current = WriteChunk{};
      current.bytes.reserve(protocol::kMaxWriteChunk);
    }
  };

  // 机会式合并：只要再加一帧不超过 63 字节就继续拼。超大输入帧也必须经过同一块大小
  // 约束；它只是防御路径，不能因为“协议正常帧不会这么长”而向内核发出任意大 write。
  // 63 而不是 64 —— len % 64 != 0 恒成立，永远踩不到 ZLP 陷阱（协议 §1.1）。
  for (const auto & frame : frames) {
    if (frame.empty()) {
      continue;
    }
    if (frame.size() > protocol::kMaxWriteChunk) {
      push_current();
      for (std::size_t offset = 0; offset < frame.size();
        offset += protocol::kMaxWriteChunk)
      {
        const std::size_t count = std::min(
          protocol::kMaxWriteChunk, frame.size() - offset);
        WriteChunk part;
        part.bytes.insert(part.bytes.end(), frame.begin() + offset, frame.begin() + offset + count);
        if (offset + count == frame.size()) {
          part.frame_end_offsets.push_back(count);
        }
        chunks.push_back(std::move(part));
      }
      continue;
    }

    if (current.bytes.size() + frame.size() > protocol::kMaxWriteChunk) {
      push_current();
    }
    current.bytes.insert(current.bytes.end(), frame.begin(), frame.end());
    current.frame_end_offsets.push_back(current.bytes.size());
  }
  push_current();

  const int64_t deadline_ns = monotonicNs() +
    static_cast<int64_t>(kWriteBudgetMs) * 1000000LL;

  const auto drop_from = [&outcome, &chunks](std::size_t chunk_index, std::size_t offset) {
    if (chunk_index >= chunks.size()) {
      return;
    }
    outcome.bytes_dropped += chunks[chunk_index].bytes.size() - offset;
    for (std::size_t i = chunk_index + 1; i < chunks.size(); ++i) {
      outcome.bytes_dropped += chunks[i].bytes.size();
    }
  };

  for (std::size_t chunk_index = 0; chunk_index < chunks.size(); ++chunk_index) {
    auto & chunk = chunks[chunk_index];
    std::size_t offset = 0;
    std::size_t next_frame_end = 0;

    while (offset < chunk.bytes.size()) {
      if (monotonicNs() >= deadline_ns) {
        outcome.stalled = true;
        drop_from(chunk_index, offset);
        return outcome;
      }

      const ssize_t sent = ::write(
        fd_, chunk.bytes.data() + offset, chunk.bytes.size() - offset);
      if (sent > 0) {
        offset += static_cast<std::size_t>(sent);
        while (next_frame_end < chunk.frame_end_offsets.size() &&
          chunk.frame_end_offsets[next_frame_end] <= offset)
        {
          ++outcome.frames_written;
          ++next_frame_end;
        }
        // 连续成功短写也不能绕过 deadline。已经完整写出的前序帧保留计数，后续字节记为丢弃。
        if (offset < chunk.bytes.size() && monotonicNs() >= deadline_ns) {
          outcome.stalled = true;
          drop_from(chunk_index, offset);
          return outcome;
        }
        continue;
      }

      if (sent < 0 && errno == EINTR) {
        continue;  // 下一轮先检查绝对 deadline
      }
      if (sent == 0) {
        // count>0 时零写不代表可写；若继续 poll，某些 fd 会形成高频零写忙等。
        outcome.stalled = true;
        drop_from(chunk_index, offset);
        return outcome;
      }
      if (errno != EAGAIN && errno != EWOULDBLOCK) {
        error = "write failed: " + std::string(std::strerror(errno));
        outcome.port_error = true;
        drop_from(chunk_index, offset);
        return outcome;
      }

      const int timeout_ms = pollTimeoutMs(deadline_ns);
      if (timeout_ms <= 0) {
        outcome.stalled = true;
        drop_from(chunk_index, offset);
        return outcome;
      }
      pollfd pfd{
        fd_, static_cast<short>(POLLOUT | POLLERR | POLLHUP | POLLNVAL), 0};
      int ready;
      do {
        ready = ::poll(&pfd, 1, timeout_ms);
      } while (ready < 0 && errno == EINTR && monotonicNs() < deadline_ns);
      if (ready < 0) {
        if (errno == EINTR && monotonicNs() >= deadline_ns) {
          outcome.stalled = true;
          drop_from(chunk_index, offset);
          return outcome;
        }
        error = "poll(POLLOUT) failed: " + std::string(std::strerror(errno));
        outcome.port_error = true;
        drop_from(chunk_index, offset);
        return outcome;
      }
      if (ready == 0) {
        outcome.stalled = true;
        drop_from(chunk_index, offset);
        return outcome;
      }
      if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
        error = "poll(POLLOUT) terminal event (revents=" +
          std::to_string(pfd.revents) + ")";
        outcome.port_error = true;
        drop_from(chunk_index, offset);
        return outcome;
      }
      if ((pfd.revents & POLLOUT) == 0) {
        error = "poll(POLLOUT) returned unexpected events (revents=" +
          std::to_string(pfd.revents) + ")";
        outcome.port_error = true;
        drop_from(chunk_index, offset);
        return outcome;
      }
    }
  }
  return outcome;
}

}  // namespace sentry_bridge
