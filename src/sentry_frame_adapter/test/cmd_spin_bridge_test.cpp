#include <gtest/gtest.h>

#include "sentry_frame_adapter/twist_transform.hpp"

using sentry_frame_adapter::makeBridgedSpin;

// legacy sentry_decision 发布 example_interfaces/Float32，而本仓契约
// （NAVIGATION_INTERFACE §3.2）要求 std_msgs/Float64；且状态机只在状态切换时发一次，
// 远低于 cmd_vel_adapter 的 spin_timeout。cmd_spin_bridge 负责类型转换 + 定频重发，
// 这里锁定它的失效语义。

TEST(CmdSpinBridge, PassesThroughFreshCommand)
{
  EXPECT_DOUBLE_EQ(makeBridgedSpin(1.25, true, true), 1.25);
  EXPECT_DOUBLE_EQ(makeBridgedSpin(-0.5, true, true), -0.5);
}

TEST(CmdSpinBridge, ZeroBeforeAnyCommandArrives)
{
  // 启动后还没收到 legacy 命令时必须发 0，不能让 latest_spin 的初值参与判定。
  EXPECT_DOUBLE_EQ(makeBridgedSpin(3.0, false, false), 0.0);
  EXPECT_DOUBLE_EQ(makeBridgedSpin(3.0, false, true), 0.0);
}

TEST(CmdSpinBridge, ZeroWhenLegacyInputGoesStale)
{
  // 决策节点崩溃或掉线不得让底盘保持自旋：stale 必须归零，而不是无限保持最后命令。
  EXPECT_DOUBLE_EQ(makeBridgedSpin(2.0, true, false), 0.0);
}
