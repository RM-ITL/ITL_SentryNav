#include "sentry_localization/localization_contract.hpp"

namespace sentry_localization
{

namespace
{
std::string degradedReason(const LocalizationInput & input)
{
  if (!input.mid360_health.healthy || input.mid360_health.degraded || !input.has_mid360_cloud) {
    return "mid360 stream missing or degraded";
  }
  if (!input.has_mid360_extrinsics || !input.has_odom_base_contract) {
    return "localization required tf or extrinsics missing";
  }
  if (!input.has_map) {
    return "localization map missing";
  }
  if (!input.has_initial_pose) {
    return "localization initial pose missing";
  }
  return {};
}
}  // namespace

LocalizationOutput evaluateLocalizationContract(
  const LocalizationInput & input, const LocalizationContract & contract)
{
  LocalizationOutput output;
  output.health.header = input.header;
  output.health.sensor_name = "localization";

  const auto reason = degradedReason(input);
  output.health.healthy = reason.empty();
  output.health.degraded = !reason.empty();
  output.health.diagnostic = reason.empty() ?
    "localization contract healthy: " + contract.global_frame + "->" + contract.odom_frame + " owned" : reason;
  return output;
}

}  // namespace sentry_localization
