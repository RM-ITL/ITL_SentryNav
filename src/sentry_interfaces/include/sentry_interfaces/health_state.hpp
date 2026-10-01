#ifndef SENTRY_INTERFACES__HEALTH_STATE_HPP_
#define SENTRY_INTERFACES__HEALTH_STATE_HPP_

#include <cstdint>
#include <string>

#include "sentry_interfaces/msg/health_state.hpp"

namespace sentry_interfaces
{

inline msg::HealthState makeHealthState(
  const std_msgs::msg::Header & header, uint8_t component, bool healthy,
  bool degraded, uint32_t flags, const std::string & detail)
{
  msg::HealthState state;
  state.header = header;
  state.schema_version = msg::HealthState::SCHEMA_VERSION;
  state.component = component;
  state.healthy = healthy;
  state.degraded = degraded;
  state.flags = flags;
  state.detail = detail;
  return state;
}

}  // namespace sentry_interfaces

#endif  // SENTRY_INTERFACES__HEALTH_STATE_HPP_
