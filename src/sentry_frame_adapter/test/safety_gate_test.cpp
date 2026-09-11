#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "sentry_frame_adapter/safety_gate.hpp"

namespace
{
using sentry_frame_adapter::classifySafetySource;
using sentry_frame_adapter::evaluateSafetyGate;
using sentry_frame_adapter::RecoveryHoldState;
using sentry_frame_adapter::SafetySource;
using sentry_frame_adapter::SafetySourceVerdict;
using sentry_frame_adapter::stepRecoveryHold;

SafetySource healthySource(const char * name)
{
  SafetySource source;
  source.name = name;
  source.required = true;
  source.received_any = true;
  source.age_s = 0.05;
  source.reported_healthy = true;
  return source;
}

std::vector<SafetySource> allHealthy()
{
  return {
    healthySource("sensor"), healthySource("localization"),
    healthySource("frame"), healthySource("bridge")};
}

TEST(SafetyGate, AllHealthySourcesAllowMotion)
{
  const auto decision = evaluateSafetyGate(allHealthy(), 1.0);
  EXPECT_TRUE(decision.allow);
  EXPECT_EQ(decision.diagnostic, "ok");
}

// 最重要的一条：节点崩溃时不会发 healthy=false，它什么都不发。
// 只看 reported_healthy 的门会在这里失效开放。
TEST(SafetyGate, SilentPublisherIsRejectedNotIgnored)
{
  auto sources = allHealthy();
  sources[1].age_s = 5.0;  // 定位还活着的话不可能这么旧
  const auto decision = evaluateSafetyGate(sources, 1.0);
  EXPECT_FALSE(decision.allow);
  EXPECT_EQ(decision.diagnostic, "localization:stale");
}

TEST(SafetyGate, StartupWithoutAnyMessageIsRejected)
{
  auto sources = allHealthy();
  for (auto & source : sources) {
    source.received_any = false;
  }
  const auto decision = evaluateSafetyGate(sources, 1.0);
  EXPECT_FALSE(decision.allow);
  EXPECT_EQ(
    decision.diagnostic,
    "sensor:no_data,localization:no_data,frame:no_data,bridge:no_data");
}

TEST(SafetyGate, FutureStampFromClockRewindIsStale)
{
  auto sources = allHealthy();
  sources[0].age_s = -0.2;
  EXPECT_EQ(classifySafetySource(sources[0], 1.0), SafetySourceVerdict::Stale);
  EXPECT_FALSE(evaluateSafetyGate(sources, 1.0).allow);
}

TEST(SafetyGate, NonFiniteAgeOrTimeoutIsStale)
{
  auto source = healthySource("sensor");
  source.age_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(classifySafetySource(source, 1.0), SafetySourceVerdict::Stale);

  source = healthySource("sensor");
  EXPECT_EQ(
    classifySafetySource(source, std::numeric_limits<double>::quiet_NaN()),
    SafetySourceVerdict::Stale);
  EXPECT_EQ(classifySafetySource(source, -1.0), SafetySourceVerdict::Stale);
}

TEST(SafetyGate, UnhealthyContentIsRejected)
{
  auto sources = allHealthy();
  sources[3].reported_healthy = false;
  const auto decision = evaluateSafetyGate(sources, 1.0);
  EXPECT_FALSE(decision.allow);
  EXPECT_EQ(decision.diagnostic, "bridge:unhealthy");
}

// 只报第一项会把第二个故障藏到第一个修好之后。
TEST(SafetyGate, DiagnosticListsEveryFailureNotJustTheFirst)
{
  auto sources = allHealthy();
  sources[1].reported_healthy = false;
  sources[3].age_s = 9.0;
  const auto decision = evaluateSafetyGate(sources, 1.0);
  EXPECT_FALSE(decision.allow);
  EXPECT_EQ(decision.diagnostic, "localization:unhealthy,bridge:stale");
}

TEST(SafetyGate, OptionalSourceIsSkippedButCannotBeTheOnlyConfiguredSource)
{
  auto sources = allHealthy();
  sources[3].required = false;
  sources[3].received_any = false;
  sources[3].reported_healthy = false;
  const auto decision = evaluateSafetyGate(sources, 1.0);
  EXPECT_TRUE(decision.allow);
  EXPECT_EQ(decision.diagnostic, "ok");

  for (auto & source : sources) {
    source.required = false;
  }
  const auto optional_only = evaluateSafetyGate(sources, 1.0);
  EXPECT_FALSE(optional_only.allow);
  EXPECT_EQ(optional_only.diagnostic, "no_required_sources");
}

// 把四路全配成 required:=false 等于关掉了门；那种意图必须走显式的 enabled:=false。
TEST(SafetyGate, EmptySourceListIsRejected)
{
  const auto decision = evaluateSafetyGate({}, 1.0);
  EXPECT_FALSE(decision.allow);
  EXPECT_EQ(decision.diagnostic, "no_sources_configured");
}

TEST(SafetyGate, RecoveryHoldRequiresContinuousHealth)
{
  RecoveryHoldState state;
  EXPECT_FALSE(stepRecoveryHold(state, true, 0.2, 0.5));
  EXPECT_FALSE(stepRecoveryHold(state, true, 0.2, 0.5));
  EXPECT_TRUE(stepRecoveryHold(state, true, 0.2, 0.5));
}

TEST(SafetyGate, RecoveryHoldRestartsAfterAnyRejection)
{
  RecoveryHoldState state;
  EXPECT_FALSE(stepRecoveryHold(state, true, 0.4, 0.5));
  EXPECT_FALSE(stepRecoveryHold(state, false, 0.4, 0.5));
  EXPECT_DOUBLE_EQ(state.healthy_for_s, 0.0);
  EXPECT_FALSE(stepRecoveryHold(state, true, 0.4, 0.5));
}

// 跨时间纪元累加出来的"已健康 N 秒"是假的。
TEST(SafetyGate, RecoveryHoldRestartsOnClockRewind)
{
  RecoveryHoldState state;
  EXPECT_FALSE(stepRecoveryHold(state, true, 0.4, 0.5));
  EXPECT_FALSE(stepRecoveryHold(state, true, -12.0, 0.5));
  EXPECT_DOUBLE_EQ(state.healthy_for_s, 0.0);
}

TEST(SafetyGate, ZeroHoldAllowsImmediately)
{
  RecoveryHoldState state;
  EXPECT_TRUE(stepRecoveryHold(state, true, 0.02, 0.0));
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
}  // namespace
