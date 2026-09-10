#include "sentry_localization/divergence_detector.hpp"

#include <cmath>
#include <sstream>

namespace sentry_localization
{
namespace
{
/// 小于这个间隔的两帧不做速度判定：分母太小会把亚毫米级抖动放大成假超速。
constexpr double kMinDtS = 1e-3;

std::string format(const char * what, double value, double limit, const char * unit)
{
  std::ostringstream os;
  os.setf(std::ios::fixed);
  os.precision(3);
  os << "lio diverged: " << what << " " << value << " " << unit << " > " << limit << " " << unit;
  return os.str();
}
}  // namespace

DivergenceDetector::DivergenceDetector(const DivergenceLimits & limits)
: limits_(limits)
{
}

void DivergenceDetector::resetHistory()
{
  has_prev_ = false;
  prev_stamp_s_ = 0.0;
  prev_x_ = prev_y_ = prev_z_ = 0.0;
  first_z_ = 0.0;
  speed_hits_ = 0;
  // 刻意不动 diverged_ / reason_：语义见头文件类注释。
}

void DivergenceDetector::reset()
{
  resetHistory();
  diverged_ = false;
  reason_.clear();
}

DivergenceResult DivergenceDetector::update(
  double stamp_s, double x, double y, double z, double qx, double qy, double qz, double qw)
{
  const auto record_divergence = [this](const std::string & diagnostic) {
    diverged_ = true;
    reason_ = diagnostic;
    return DivergenceResult{DivergenceDecision::kDiverged, reason_};
  };

  if (diverged_ && limits_.latch) {
    return {DivergenceDecision::kDiverged, reason_};
  }
  // 非锁存模式下每帧重新判定，否则触发过一次就再也回不到正常。
  if (!limits_.latch) {
    diverged_ = false;
    reason_.clear();
  }

  // 非有限值：EKF 崩掉时最先出现的形态，不需要任何阈值就能判定。
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(stamp_s)) {
    return record_divergence("lio diverged: pose contains non-finite value");
  }

  // 四元数合法性。三道位置门完全看不见这种失效，而 pose_adapter 随后会把它交给
  // tf2::fromMsg —— 非有限值会污染整棵 TF 树，模长≈0 的退化四元数在归一化时
  // 变成 NaN，两者都会让 Nav2 拿到全 NaN 的位姿而不是"没有位姿"。
  if (
    !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz) || !std::isfinite(qw)) {
    return record_divergence("lio diverged: orientation contains non-finite value");
  }
  const double quat_norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
  // 带宽取得宽（0.9–1.1）：目的是挡退化与爆炸，不是替上游做归一化质检。
  // Odometry 是 float64，正常输出的模长偏差远小于这个带宽，不会误触发。
  if (quat_norm < 0.9 || quat_norm > 1.1) {
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(3);
    os << "lio diverged: orientation quaternion norm " << quat_norm << " outside [0.9, 1.1]";
    return record_divergence(os.str());
  }

  // 绝对距离不依赖历史，必须在首帧建立基准前执行。否则只重启 adapter 或手工解锁后，
  // 已经飞到场外的 Point-LIO 会有一帧错误 /odom 与 TF 流入 Nav2。
  if (limits_.max_range_m > 0.0) {
    const double range = std::sqrt(x * x + y * y + z * z);
    if (range > limits_.max_range_m) {
      return record_divergence(format("range from lio origin", range, limits_.max_range_m, "m"));
    }
  }

  if (!has_prev_) {
    has_prev_ = true;
    first_z_ = z;
    prev_stamp_s_ = stamp_s;
    prev_x_ = x;
    prev_y_ = y;
    prev_z_ = z;
    return {DivergenceDecision::kAccept, {}};
  }

  if (limits_.max_abs_z_m > 0.0) {
    const double dz_from_start = std::fabs(z - first_z_);
    if (dz_from_start > limits_.max_abs_z_m) {
      return record_divergence(
        format("height from start", dz_from_start, limits_.max_abs_z_m, "m"));
    }
  }

  const double dt = stamp_s - prev_stamp_s_;
  if (dt < kMinDtS) {
    // 这不是发散锁存：重复/亚毫秒戳可能来自上游调度。但该帧既不能发布，也不能成为
    // 下一帧的速度基线，否则只需卡住时间戳就能把任意位置跳变从速度门中洗掉。
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(6);
    os << "lio pose dropped: timestamp interval " << dt << " s < " << kMinDtS << " s";
    return {DivergenceDecision::kDrop, os.str()};
  }

  if (limits_.max_speed_mps > 0.0) {
    const double dx = x - prev_x_;
    const double dy = y - prev_y_;
    const double dz = z - prev_z_;
    const double speed = std::sqrt(dx * dx + dy * dy + dz * dz) / dt;
    if (speed > limits_.max_speed_mps) {
      ++speed_hits_;
      if (speed_hits_ >= limits_.speed_hits_required) {
        const std::string diagnostic =
          format("frame speed", speed, limits_.max_speed_mps, "m/s");
        prev_stamp_s_ = stamp_s;
        prev_x_ = x;
        prev_y_ = y;
        prev_z_ = z;
        return record_divergence(diagnostic);
      }
    } else {
      speed_hits_ = 0;
    }
  }

  prev_stamp_s_ = stamp_s;
  prev_x_ = x;
  prev_y_ = y;
  prev_z_ = z;

  return {DivergenceDecision::kAccept, {}};
}

}  // namespace sentry_localization
