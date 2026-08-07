#include "sentry_frame_adapter/safety_gate.hpp"

#include <cmath>
#include <sstream>

#include "sentry_frame_adapter/twist_transform.hpp"

namespace sentry_frame_adapter
{
namespace
{

const char * verdictName(SafetySourceVerdict verdict)
{
  switch (verdict) {
    case SafetySourceVerdict::NoData:
      return "no_data";
    case SafetySourceVerdict::Stale:
      return "stale";
    case SafetySourceVerdict::Unhealthy:
      return "unhealthy";
    case SafetySourceVerdict::Disabled:
      return "disabled";
    case SafetySourceVerdict::Ok:
      return "ok";
  }
  return "unknown";
}

}  // namespace

SafetySourceVerdict classifySafetySource(const SafetySource & source, double timeout_s)
{
  if (!source.required) {
    return SafetySourceVerdict::Disabled;
  }
  if (!source.received_any) {
    return SafetySourceVerdict::NoData;
  }
  // 复用速度链同一套新鲜度语义：未来戳（age < 0）与 NaN/inf 都不新鲜。
  // 时钟回拨后缓存里全是"未来"的旧纪元数据，只判上界会把它当新鲜。
  if (!isFreshAge(source.age_s, timeout_s)) {
    return SafetySourceVerdict::Stale;
  }
  if (!source.reported_healthy) {
    return SafetySourceVerdict::Unhealthy;
  }
  return SafetySourceVerdict::Ok;
}

SafetyGateDecision evaluateSafetyGate(
  const std::vector<SafetySource> & sources, double timeout_s)
{
  SafetyGateDecision decision;
  std::ostringstream failures;
  bool first = true;

  for (const auto & source : sources) {
    const auto verdict = classifySafetySource(source, timeout_s);
    if (verdict == SafetySourceVerdict::Disabled || verdict == SafetySourceVerdict::Ok) {
      continue;
    }
    if (!first) {
      failures << ',';
    }
    failures << source.name << ':' << verdictName(verdict);
    first = false;
  }

  // 空源列表判为拒绝：把四路健康全部配成 required:=false 等于关掉了门，
  // 那种意图必须通过显式的 enabled:=false 表达，而不是靠"恰好没有源"静默生效。
  if (first) {
    decision.allow = !sources.empty();
    decision.diagnostic = sources.empty() ? "no_sources_configured" : "ok";
    return decision;
  }

  decision.allow = false;
  decision.diagnostic = failures.str();
  return decision;
}

bool stepRecoveryHold(
  RecoveryHoldState & state, bool allow_now, double dt_s, double hold_s)
{
  if (!allow_now) {
    state.healthy_for_s = 0.0;
    return false;
  }
  if (!std::isfinite(dt_s) || dt_s < 0.0) {
    // 时钟回拨：跨纪元累加出的时长无意义，重新计时。本周期不放行。
    state.healthy_for_s = 0.0;
    return false;
  }
  state.healthy_for_s += dt_s;
  if (!std::isfinite(hold_s) || hold_s <= 0.0) {
    return true;
  }
  return state.healthy_for_s >= hold_s;
}

}  // namespace sentry_frame_adapter
