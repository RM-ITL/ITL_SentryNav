#include "gtest/gtest.h"
#include "sentry_diagnostics/diagnostic_contract.hpp"

TEST(DiagnosticContract, AcceptsSafeMockLaunchObservation)
{
  sentry_diagnostics::MockLaunchObservation observation;
  observation.has_tf_stream = true;
  observation.has_bridge_status = true;
  observation.has_gimbal_joint_state = true;
  observation.has_frame_adapter_status = true;

  const auto report = sentry_diagnostics::evaluateMockLaunchContract(observation);

  EXPECT_TRUE(report.safe_to_run_without_hardware);
  EXPECT_TRUE(report.missing_contracts.empty());
}

TEST(DiagnosticContract, RejectsHardwareOptInDuringMockVerification)
{
  sentry_diagnostics::MockLaunchObservation observation;
  observation.use_serial = true;
  observation.use_odin = true;
  observation.mock_serial = false;
  observation.has_tf_stream = true;
  observation.has_bridge_status = true;
  observation.has_gimbal_joint_state = true;
  observation.has_frame_adapter_status = true;

  const auto report = sentry_diagnostics::evaluateMockLaunchContract(observation);

  EXPECT_FALSE(report.safe_to_run_without_hardware);
  EXPECT_EQ(report.missing_contracts.size(), 3U);
}
