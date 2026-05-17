#pragma once

#include <string>
#include <vector>

namespace sentry_diagnostics
{

struct MockLaunchObservation
{
  bool use_serial{false};
  bool use_odin{false};
  bool mock_serial{true};
  bool has_tf_stream{false};
  bool has_bridge_status{false};
  bool has_gimbal_joint_state{false};
  bool has_frame_adapter_status{false};
};

struct ContractReport
{
  bool safe_to_run_without_hardware{false};
  std::vector<std::string> missing_contracts;
};

ContractReport evaluateMockLaunchContract(const MockLaunchObservation & observation);

}  // namespace sentry_diagnostics
