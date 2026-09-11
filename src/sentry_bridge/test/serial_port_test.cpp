// SerialPort 写路径：正常写出、合并、**对端不取数时的时间预算**、fd 坏掉时的硬错。
//
// 为什么用真 pty 而不是 mock：要测的东西（EAGAIN、poll(POLLOUT)、内核缓冲填满）全部是真内核
// 行为，mock 掉就什么都没测到。布局是 SerialPort 开 slave、测试自己持 master，
// **不读 master** 即可让内核缓冲填满，从而在不改一行生产代码的前提下逼出 EAGAIN。
//
// 这组用例守的是一个曾经存在的缺陷：`writeFrames` 对 EAGAIN 做无界 `continue` 重试。
// 那会在对端停止收数时 100% CPU 空转并阻塞掉单线程执行器的全部回调，进程变成 SIGINT
// 都收不掉的自旋僵尸。
#include <gtest/gtest.h>

#include <cerrno>
#include <csignal>
#include <string>
#include <vector>

#include <fcntl.h>
#include <stdlib.h>
#include <unistd.h>

#include <chrono>

#include "sentry_bridge/protocol.hpp"
#include "sentry_bridge/serial_port.hpp"

using namespace sentry_bridge;  // NOLINT(build/namespaces)

namespace
{

std::vector<uint8_t> frameOf(std::size_t size, uint8_t fill)
{
  return std::vector<uint8_t>(size, fill);
}

}  // namespace

class SerialPortPty : public ::testing::Test
{
protected:
  void SetUp() override
  {
    // pty master 关掉时对 slave 的写返回 EIO，不该走 SIGPIPE；保险起见忽略掉
    ::signal(SIGPIPE, SIG_IGN);

    master_ = ::posix_openpt(O_RDWR | O_NOCTTY);
    ASSERT_GE(master_, 0) << "posix_openpt 失败";
    ASSERT_EQ(::grantpt(master_), 0);
    ASSERT_EQ(::unlockpt(master_), 0);
    const char * slave_path = ::ptsname(master_);
    ASSERT_NE(slave_path, nullptr);

    std::string error;
    ASSERT_TRUE(port_.open(slave_path, 115200, error)) << error;
  }

  void TearDown() override
  {
    port_.close();
    if (master_ >= 0) {
      ::close(master_);
    }
  }

  /// 从 master 侧把 slave 写出的字节读回来。
  std::vector<uint8_t> drainMaster(std::size_t expected)
  {
    std::vector<uint8_t> out;
    uint8_t buf[512];
    while (out.size() < expected) {
      const ssize_t n = ::read(master_, buf, sizeof(buf));
      if (n <= 0) {
        break;
      }
      out.insert(out.end(), buf, buf + n);
    }
    return out;
  }

  int master_{-1};
  SerialPort port_;
};

TEST_F(SerialPortPty, 单帧写出后对端读回原样)
{
  const auto frame = frameOf(15, 0xA1);
  std::string error;
  const auto outcome = port_.writeFrames({frame}, error);

  EXPECT_EQ(outcome.frames_written, 1U) << error;
  EXPECT_FALSE(outcome.stalled);
  EXPECT_FALSE(outcome.port_error);
  EXPECT_EQ(outcome.bytes_dropped, 0U);
  EXPECT_EQ(drainMaster(frame.size()), frame);
}

TEST_F(SerialPortPty, 多帧合并进一次传输且字节序不变)
{
  // 15 + 13 + 5 = 33 B ≤ 63，应该拼成一块。合并逻辑在生产路径上走不到
  //（enqueue 每次只 push 一帧就 flush），这里是它唯一的覆盖。
  const auto a = frameOf(15, 0xA1);
  const auto b = frameOf(13, 0xA2);
  const auto c = frameOf(5, 0xA3);
  std::string error;
  const auto outcome = port_.writeFrames({a, b, c}, error);

  EXPECT_EQ(outcome.frames_written, 3U) << error;
  EXPECT_FALSE(outcome.stalled);

  std::vector<uint8_t> expected;
  expected.insert(expected.end(), a.begin(), a.end());
  expected.insert(expected.end(), b.begin(), b.end());
  expected.insert(expected.end(), c.begin(), c.end());
  EXPECT_EQ(drainMaster(expected.size()), expected);
}

TEST_F(SerialPortPty, 单帧超过合并上限时单独发送)
{
  // 防御分支：本协议最长 27 B 走不到这里，但队列里塞进超长帧时不能丢也不能截断
  const auto oversized = frameOf(protocol::kMaxWriteChunk + 20, 0x5A);
  std::string error;
  const auto outcome = port_.writeFrames({oversized}, error);

  EXPECT_EQ(outcome.frames_written, 1U) << error;
  EXPECT_FALSE(outcome.port_error);
  EXPECT_EQ(drainMaster(oversized.size()), oversized);
}

TEST_F(SerialPortPty, 空帧被跳过而不计数)
{
  std::string error;
  const auto outcome = port_.writeFrames({{}, frameOf(5, 0xA3), {}}, error);
  EXPECT_EQ(outcome.frames_written, 1U) << error;
}

TEST_F(SerialPortPty, 对端不取数时在时间预算内放弃且不空转)
{
  // 这条是缺陷 1 的回归判据。填满内核缓冲（**从不读 master**），然后逼出一次 stall。
  const auto frame = frameOf(protocol::kMaxWriteChunk, 0xEE);
  std::string error;

  WriteOutcome stalling;
  int calls = 0;
  const auto begin = std::chrono::steady_clock::now();
  // 上限给足：pty 缓冲通常 ~8 KiB，63 B 一次约 130 次就满。给 4000 次是为了在缓冲更大的
  // 内核上也能填满；填不满就说明假设失效，用 ASSERT 明确报出来而不是静默通过。
  for (; calls < 4000; ++calls) {
    stalling = port_.writeFrames({frame}, error);
    if (stalling.stalled || stalling.port_error) {
      break;
    }
  }
  const auto elapsed_all =
    std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - begin).count();

  ASSERT_TRUE(stalling.stalled)
    << "缓冲没能填满（写了 " << calls << " 次），本用例的前提失效；port_error="
    << stalling.port_error << " err=" << error;
  EXPECT_FALSE(stalling.port_error) << "对端不取数不是端口坏了，不该报硬错";
  EXPECT_TRUE(port_.isOpen()) << "stall 后必须保持端口打开：CDC 还在，重开也不会让对面开始收数";
  EXPECT_GT(stalling.bytes_dropped, 0U) << "放弃时未写出的字节要记账";
  EXPECT_EQ(stalling.frames_written, 0U) << "半块写出去的帧不算已发送";

  // 关键断言：整个填满 + stall 的过程必须是有界的。无界忙等下这个循环永远不会返回，
  // 用例会挂到 gtest 超时；这里再给一个宽松的上界，把"慢"也当失败。
  EXPECT_LT(elapsed_all, 5000) << calls << " 次写共耗时 " << elapsed_all << " ms，写路径没有预算？";
}

TEST_F(SerialPortPty, 单次stall耗时不超过写预算量级)
{
  const auto frame = frameOf(protocol::kMaxWriteChunk, 0xEE);
  std::string error;
  int calls = 0;
  for (; calls < 4000; ++calls) {
    const auto outcome = port_.writeFrames({frame}, error);
    if (outcome.stalled || outcome.port_error) {
      break;
    }
  }
  ASSERT_LT(calls, 4000) << "缓冲没填满，前提失效";

  // 缓冲已满，再写一次：这一次全程都在等，应当恰好花掉一个预算
  const auto begin = std::chrono::steady_clock::now();
  const auto outcome = port_.writeFrames({frame}, error);
  const auto elapsed =
    std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - begin).count();

  EXPECT_TRUE(outcome.stalled);
  // 上界给 20 倍预算的余量：CI 上调度抖动比 2 ms 大得多，但仍远小于"无界"
  EXPECT_LE(elapsed, SerialPort::kWriteBudgetMs * 20 + 50)
    << "单次 stall 耗时 " << elapsed << " ms，超出预算 " << SerialPort::kWriteBudgetMs << " ms 的量级";
}

TEST_F(SerialPortPty, 对端关闭后报硬错而不是stall)
{
  ::close(master_);
  master_ = -1;

  std::string error;
  WriteOutcome outcome;
  // 首次写可能落进已有缓冲，最多两次就该出错
  for (int i = 0; i < 8 && !outcome.port_error; ++i) {
    outcome = port_.writeFrames({frameOf(15, 0xA1)}, error);
  }
  EXPECT_TRUE(outcome.port_error) << "读端消失必须报 port_error，让上层去关闭重开";
  EXPECT_FALSE(error.empty());
}

TEST_F(SerialPortPty, 同一串口第二个owner被内核拒绝)
{
  SerialPort second;
  std::string error;
  EXPECT_FALSE(second.open(ptsname(master_), 115200, error));
  EXPECT_FALSE(error.empty());
  EXPECT_FALSE(second.isOpen());
}

TEST_F(SerialPortPty, 非法波特率拒绝打开且不静默回退)
{
  port_.close();
  std::string error;
  EXPECT_FALSE(port_.open(ptsname(master_), 12345, error));
  EXPECT_EQ(error, "unsupported baudrate: 12345");
  EXPECT_FALSE(port_.isOpen());
}

TEST_F(SerialPortPty, 对端关闭后读端报告硬错)
{
  ::close(master_);
  master_ = -1;

  uint8_t byte = 0;
  errno = 0;
  EXPECT_LT(port_.read(&byte, 1), 0);
  EXPECT_TRUE(errno == EIO || errno == EBADF) << "errno=" << errno;
}

TEST_F(SerialPortPty, 端口未打开时报硬错)
{
  port_.close();
  std::string error;
  const auto outcome = port_.writeFrames({frameOf(15, 0xA1)}, error);
  EXPECT_TRUE(outcome.port_error);
  EXPECT_EQ(outcome.frames_written, 0U);
  EXPECT_EQ(error, "port not open");
}
