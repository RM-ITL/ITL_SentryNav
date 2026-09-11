#include "sentry_diagnostics/diagnostic_contract.hpp"

namespace sentry_diagnostics
{

ContractReport evaluateMockLaunchContract(const MockLaunchObservation & observation)
{
  ContractReport report;

  if (observation.use_serial) {
    report.missing_contracts.push_back("use_serial must remain false for mock verification");
  }
  if (observation.use_odin) {
    report.missing_contracts.push_back("use_odin must remain false for mock verification");
  }
  if (!observation.mock_serial) {
    report.missing_contracts.push_back("mock_serial must remain true for mock verification");
  }
  if (!observation.has_tf_stream) {
    report.missing_contracts.push_back("tf stream observation is required");
  }
  if (!observation.has_bridge_status) {
    report.missing_contracts.push_back("bridge status topic observation is required");
  }
  if (!observation.has_gimbal_joint_state) {
    report.missing_contracts.push_back("gimbal joint-state topic observation is required");
  }
  if (!observation.has_frame_adapter_status) {
    report.missing_contracts.push_back("frame adapter status topic observation is required");
  }

  report.safe_to_run_without_hardware = report.missing_contracts.empty();
  return report;
}

}  // namespace sentry_diagnostics
