#include "sentry_sensor_pipeline/mid360_mock_pipeline.hpp"

namespace sentry_sensor_pipeline
{

namespace
{
constexpr double kScanAngleMin = -3.14159265358979323846;
constexpr double kScanAngleMax = 3.14159265358979323846;

std::string degradedReason(const Mid360MockInput & input, const Mid360Contract & contract)
{
  if (!input.has_sample || input.age_s > contract.stale_timeout_s) {
    return "mid360 stream stale or absent";
  }
  if (!input.has_extrinsics) {
    return "mid360 extrinsics missing";
  }
  if (input.timestamp_anomaly || input.age_s < -contract.timestamp_tolerance_s) {
    return "mid360 timestamp anomaly";
  }
  return {};
}
}  // namespace

Mid360MockOutput normalizeMid360Sample(const Mid360MockInput & input, const Mid360Contract & contract)
{
  Mid360MockOutput output;
  output.cloud.header = input.header;
  output.cloud.header.frame_id = contract.standardized_frame;
  output.cloud.height = input.has_sample ? input.height : 0U;
  output.cloud.width = input.has_sample ? input.width : 0U;
  output.cloud.is_bigendian = false;
  output.cloud.is_dense = false;
  output.cloud.point_step = 0U;
  output.cloud.row_step = 0U;

  output.scan.header = output.cloud.header;
  output.scan.angle_min = kScanAngleMin;
  output.scan.angle_max = kScanAngleMax;
  output.scan.angle_increment = input.width > 1U ?
    static_cast<float>((kScanAngleMax - kScanAngleMin) / static_cast<double>(input.width - 1U)) : 0.0F;
  output.scan.range_min = 0.05F;
  output.scan.range_max = 80.0F;

  output.health.header = input.header;
  output.health.sensor_name = "mid360";

  const auto reason = degradedReason(input, contract);
  output.health.healthy = reason.empty();
  output.health.degraded = !reason.empty();
  output.health.diagnostic = reason.empty() ? "mid360 normalized" : reason;
  return output;
}

}  // namespace sentry_sensor_pipeline
