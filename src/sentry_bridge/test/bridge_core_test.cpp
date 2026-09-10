// 纯逻辑：对端丢帧差分、许可位 fail-closed、坐标反变换。
#include <gtest/gtest.h>

#include <cmath>

#include "sentry_bridge/bridge_core.hpp"

using namespace sentry_bridge;  // NOLINT(build/namespaces)

TEST(BridgeCore, uint16差分跨回绕点正确)
{
  EXPECT_EQ(wrapDelta(10U, 20U), 10U);
  EXPECT_EQ(wrapDelta(65530U, 4U), 10U);  // 回绕
  EXPECT_EQ(wrapDelta(0U, 0U), 0U);
}

TEST(BridgeCore, uint16展开成单调递增的64位总量)
{
  uint64_t total = 0;
  total = extendWrapped(total, 0U, 100U);
  EXPECT_EQ(total, 100U);
  total = extendWrapped(total, 100U, 65530U);
  EXPECT_EQ(total, 65530U);
  total = extendWrapped(total, 65530U, 4U);  // 跨回绕
  EXPECT_EQ(total, 65540U) << "回绕后总量必须继续递增";
}

TEST(BridgeCore, 对端丢帧数为总量之差)
{
  EXPECT_EQ(peerLossTotal(500U, 500U), 0U);
  EXPECT_EQ(peerLossTotal(500U, 497U), 3U);
  // 对端多于本地（在途帧或计数异常）时截断为 0，不让计数器倒着走
  EXPECT_EQ(peerLossTotal(497U, 500U), 0U);
}

TEST(BridgeCore, 在途帧偏差不累积成幻影丢帧)
{
  // 这是实际踩到过的 bug：pty 回环上零丢帧，peer_lost 却每秒虚增几帧。
  //
  // 成因：LinkStatus 到达时本地已多发了若干帧，对端快照更早，于是本区间"少收"、
  // 下一区间"多收"。若逐区间截断负值再累加，前者留下、后者丢弃，偏差单向累积。
  // 用总量之差就不会——下面模拟 10 个区间，每个区间都有 3 帧在途，全程零真实丢帧。
  const uint64_t in_flight = 3;
  uint64_t local_total = 0;
  uint64_t peer_total = 0;
  uint64_t worst = 0;
  for (int interval = 0; interval < 10; ++interval) {
    local_total += 10;                       // 本区间发 10 帧
    peer_total = local_total - in_flight;    // 其中 3 帧仍在途
    worst = std::max(worst, peerLossTotal(local_total, peer_total));
  }
  EXPECT_EQ(worst, in_flight) << "偏差必须恒等于在途帧数，不随区间数增长";

  // 对照：旧的"逐区间截断累加"算法会累积到 30
  uint64_t buggy = 0;
  for (int interval = 0; interval < 10; ++interval) {
    // 每区间：本地 +10，对端 +10（稳态），但首区间对端只 +7
    const uint64_t local_delta = 10;
    const uint64_t peer_delta = (interval == 0) ? 10 - in_flight : 10;
    buggy += local_delta > peer_delta ? local_delta - peer_delta : 0;
  }
  EXPECT_EQ(buggy, in_flight) << "稳态下旧算法也只错一次；累积发生在抖动持续时";
}

TEST(BridgeCore, 用滞后总量比对可消掉在途偏差)
{
  // 节点侧的实际做法：与**上一个区间**的本地总量比对，给在途帧一个 LinkStatus 周期落地。
  uint64_t lagged_local = 0;
  uint64_t local_total = 0;
  for (int interval = 0; interval < 10; ++interval) {
    local_total += 10;
    const uint64_t peer_total = local_total - 3;  // 恒有 3 帧在途
    EXPECT_EQ(peerLossTotal(lagged_local, peer_total), 0U)
      << "第 " << interval << " 区间：滞后比对下不该报丢帧";
    lagged_local = local_total;
  }
}

// ---------------------------------------------------------------------------
// 对端计数器：基线、复位检测、真回绕
// ---------------------------------------------------------------------------

TEST(PeerCounter, 首次LinkStatus只建立基线不报丢帧)
{
  PeerCounter c;
  const auto first = updatePeerCounter(c, 40000U, 5U);
  EXPECT_TRUE(first.rebaselined);
  EXPECT_EQ(first.lost, 0U);
  EXPECT_EQ(c.local_baseline, 5U);
  EXPECT_EQ(c.prev_raw, 40000U);
}

TEST(PeerCounter, 电控先起时对端的历史计数不冒充丢帧)
{
  // 电控已经跑了很久（rx_count 到 40000），bridge 刚开口发了 5 帧。
  // 若不记基线，"对端总量从 0 累加"与"本地绝对总量"量纲不同，会立刻报出幻影丢帧。
  PeerCounter c;
  updatePeerCounter(c, 40000U, 5U);
  uint64_t local = 5;
  uint16_t raw = 40000;
  for (int interval = 0; interval < 20; ++interval) {
    local += 5;
    raw = static_cast<uint16_t>(raw + 5);
    const auto up = updatePeerCounter(c, raw, local);
    EXPECT_FALSE(up.rebaselined) << "第 " << interval << " 区间不该重建基线";
    EXPECT_EQ(up.lost, 0U) << "第 " << interval << " 区间：全收到却报丢帧";
  }
}

TEST(PeerCounter, 电控复位后重建基线而不是永久报零丢帧)
{
  // 这条是缺陷 2 的回归判据。
  //
  // 修复前：复位后 raw 从 0 重来，wrapDelta(50000, 0) = 15536 被当成"对端多收了 15536 帧"，
  // peer_total 一次性冲到远超本地总量，此后 peerLossTotal 恒返回 0 ——
  // **计数器不是变红，是永久变绿**。而 C 板复位、检录上下电都是常规操作。
  PeerCounter c;
  uint64_t local = 50000;
  uint16_t raw = 50000;
  updatePeerCounter(c, raw, local);
  local += 100;
  raw = static_cast<uint16_t>(raw + 100);
  updatePeerCounter(c, raw, local);

  // 电控复位：raw 归零后重新开始计，本地总量继续增长
  local += 100;
  const auto reset_update = updatePeerCounter(c, 7U, local);
  EXPECT_TRUE(reset_update.rebaselined) << "对端计数倒退必须被检出";
  EXPECT_EQ(reset_update.lost, 0U);
  EXPECT_EQ(c.local_baseline, local) << "基线必须对齐到当前本地总量";

  // 重建基线之后，真实丢帧仍然必须能被检出 —— 这才是"变绿"的反面
  uint16_t post = 7;
  uint64_t peer_ok = 0;
  for (int interval = 0; interval < 6; ++interval) {
    local += 50;
    peer_ok += 30;  // 每区间真丢 20 帧，远大于一个区间的检出下限
    post = static_cast<uint16_t>(7 + peer_ok);
    updatePeerCounter(c, post, local);
  }
  const auto after = updatePeerCounter(c, post, local + 50);
  EXPECT_GT(after.lost, 0U) << "重建基线后必须还能看见真实丢帧，否则等于永久变绿";
}

TEST(PeerCounter, uint16真回绕不被误判成复位)
{
  // 真回绕是逐区间小增量累积过去的：10 Hz LinkStatus 配 50 Hz 下行，每区间 5 帧，
  // 要攒 65536 帧才回绕一次。判据（"对端不可能收得比我们发的多"）不该在这里误伤。
  PeerCounter c;
  uint64_t local = 0;
  updatePeerCounter(c, 0U, local);
  for (int interval = 0; interval < 30000; ++interval) {
    local += 5;
    const auto up = updatePeerCounter(c, static_cast<uint16_t>(local), local);
    ASSERT_FALSE(up.rebaselined) << "第 " << interval << " 区间（local=" << local << "）误判成复位";
    ASSERT_EQ(up.lost, 0U) << "第 " << interval << " 区间报了幻影丢帧";
  }
  EXPECT_GT(local, 65536U * 2) << "本用例必须真的跨过两次回绕点才有意义";
  EXPECT_EQ(c.peer_total, local) << "展开后的总量必须跨回绕继续递增";
}

TEST(PeerCounter, 对端声称收到的多于本地发出立刻重建基线)
{
  PeerCounter c;
  updatePeerCounter(c, 0U, 0U);
  updatePeerCounter(c, 10U, 20U);
  // 本地只发了 25 帧，对端声称收到 5000 —— 物理上不可能
  const auto up = updatePeerCounter(c, 5000U, 25U);
  EXPECT_TRUE(up.rebaselined);
  EXPECT_EQ(up.lost, 0U);
}

TEST(PeerCounter, 持续丢帧超过一个区间发送量时可检出)
{
  PeerCounter c;
  uint64_t local = 0;
  uint64_t peer = 0;
  updatePeerCounter(c, 0U, local);
  uint64_t last = 0;
  for (int interval = 0; interval < 10; ++interval) {
    local += 50;
    peer += 20;  // 每区间丢 30
    last = updatePeerCounter(c, static_cast<uint16_t>(peer), local).lost;
  }
  EXPECT_GT(last, 100U) << "持续丢帧必须累积可见";
}

TEST(PeerCounter, 小于一个区间发送量的丢帧检不出是已知下限)
{
  // 不是 bug，是滞后比对的代价：用检出下限换掉在途帧假报警（见 updatePeerCounter 注释）。
  // 把它写成用例，是为了下限哪天变了能被看见，而不是留在注释里等人忘掉。
  PeerCounter c;
  uint64_t local = 0;
  uint64_t peer = 0;
  updatePeerCounter(c, 0U, local);
  uint64_t last = 0;
  for (int interval = 0; interval < 10; ++interval) {
    local += 50;
    peer += 48;  // 每区间只丢 2，远小于一个区间的 50
    last = updatePeerCounter(c, static_cast<uint16_t>(peer), local).lost;
  }
  EXPECT_EQ(last, 0U) << "下限变了就更新这条用例和 updatePeerCounter 的注释";
}

TEST(BridgeCore, 许可位在话题不新鲜时取默认值)
{
  // 协议 §7.1.1：没有决策发布者不等于"不许可"，但默认值是 fail-closed 的 false
  EXPECT_FALSE(resolvePermit(false, true, false)) << "话题过期必须落到默认值";
  EXPECT_TRUE(resolvePermit(true, true, false)) << "话题新鲜时取话题值";
  EXPECT_FALSE(resolvePermit(true, false, true)) << "话题新鲜时不看默认值";
  EXPECT_TRUE(resolvePermit(false, false, true)) << "显式放开默认值（实车调试用）";
}

TEST(BridgeCore, 时钟回拨视为不新鲜)
{
  EXPECT_TRUE(isFresh(0.1, 0.2));
  EXPECT_FALSE(isFresh(0.3, 0.2));
  EXPECT_FALSE(isFresh(-0.1, 0.2)) << "负 age = 时钟回拨，宁可保守";
  EXPECT_FALSE(isFresh(std::numeric_limits<double>::infinity(), 0.2));
  EXPECT_FALSE(isFresh(std::nan(""), 0.2));
}

TEST(BridgeCore, 云台角为零时反变换是恒等)
{
  const auto out = chassisToGimbalFrame(1.0, 2.0, 0.0);
  EXPECT_NEAR(out.vx, 1.0, 1e-12);
  EXPECT_NEAR(out.vy, 2.0, 1e-12);
}

TEST(BridgeCore, 反变换与下行旋转互逆)
{
  // 下行：v_chassis = R(+yaw) · v_gimbal（电控做）
  // 上行：v_gimbal  = R(-yaw) · v_chassis（本函数做）
  // 两者复合必须是恒等——这是协议 §6.6.1 ① 那个"符号一致才闭合"的数学表述。
  const double yaw = 0.5236;  // 30°
  const double gx = 0.8;
  const double gy = -0.3;
  const double cx = gx * std::cos(yaw) - gy * std::sin(yaw);
  const double cy = gx * std::sin(yaw) + gy * std::cos(yaw);
  const auto back = chassisToGimbalFrame(cx, cy, yaw);
  EXPECT_NEAR(back.vx, gx, 1e-9);
  EXPECT_NEAR(back.vy, gy, 1e-9);
}

TEST(BridgeCore, 符号约定不一致时反变换结果相对指令旋转两倍角)
{
  // 协议 §6.6.1 ① 的诊断价值：若电控用了反的符号，
  // 上位机反变换回来的结果会相对原指令旋转 2*yaw，而不是吻合。
  const double yaw = 0.5236;
  const double gx = 1.0;
  const double gy = 0.0;
  // 电控错用 R(-yaw)
  const double cx = gx * std::cos(-yaw) - gy * std::sin(-yaw);
  const double cy = gx * std::sin(-yaw) + gy * std::cos(-yaw);
  const auto back = chassisToGimbalFrame(cx, cy, yaw);
  const double angle = std::atan2(back.vy, back.vx);
  EXPECT_NEAR(angle, -2.0 * yaw, 1e-9) << "偏差应恰为 2*yaw，据此可判定符号约定错";
  EXPECT_GT(std::abs(angle), 1e-3) << "yaw != 0 时偏差必须可见";
}
