#include "sentry_localization/pose_adapter_node.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>

#include "sentry_localization/pose_adapter_math.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sentry_localization
{
using std::chrono_literals::operator""ms;

PoseAdapterNode::PoseAdapterNode(const rclcpp::NodeOptions & options)
: rclcpp::Node("pose_adapter", options), last_odom_time_(0, 0, RCL_ROS_TIME)
{
  input_odom_topic_ = declare_parameter<std::string>("input_odom_topic", "/aft_mapped_to_init");
  output_odom_topic_ = declare_parameter<std::string>("output_odom_topic", "/odom");
  health_topic_ = declare_parameter<std::string>("health_topic", "/localization/status");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  fake_base_frame_ = declare_parameter<std::string>("fake_base_frame", "fake_yaw_base");
  big_yaw_frame_ = declare_parameter<std::string>("big_yaw_frame", "big_yaw_link");
  // Point-LIO 输出 IMU(body) 位姿，而不是 LiDAR 原点位姿；这里必须使用 IMU frame。
  lio_body_frame_ = declare_parameter<std::string>("lio_body_frame", "mid360_imu_frame");
  expected_lio_parent_frame_id_ =
    declare_parameter<std::string>("expected_lio_parent_frame_id", "camera_init");
  expected_lio_child_frame_id_ =
    declare_parameter<std::string>("expected_lio_child_frame_id", "body");
  // 构造期只读：冷启动（launch / 参数文件覆盖）照常生效，运行 set 明确拒绝。
  rcl_interfaces::msg::ParameterDescriptor startup_descriptor;
  startup_descriptor.read_only = true;
  startup_descriptor.description = "Read once at construction; restart the node to change it.";
  lio_timeout_s_ = declare_parameter<double>("lio_timeout_s", 0.5, startup_descriptor);
  z_offset_ = declare_parameter<double>("z_offset", 0.20);
  if (!std::isfinite(lio_timeout_s_) || lio_timeout_s_ < 0.0) {
    throw std::invalid_argument("lio_timeout_s 必须是有限且 >= 0 的数");
  }

  // 发散检测。默认阈值由 2026-08-09 四轮碰撞实验标定，见 divergence_detector.hpp。
  rcl_interfaces::msg::ParameterDescriptor tuning_descriptor;
  tuning_descriptor.read_only = true;
  tuning_descriptor.description = "Divergence limits are cached at construction; restart to change them.";
  DivergenceLimits limits;
  limits.max_speed_mps = declare_parameter<double>(
    "divergence_max_speed_mps", limits.max_speed_mps, tuning_descriptor);
  limits.speed_hits_required = static_cast<int>(declare_parameter<int>(
    "divergence_speed_hits", limits.speed_hits_required, tuning_descriptor));
  limits.max_abs_z_m = declare_parameter<double>(
    "divergence_max_abs_z_m", limits.max_abs_z_m, tuning_descriptor);
  limits.max_range_m = declare_parameter<double>(
    "divergence_max_range_m", limits.max_range_m, tuning_descriptor);
  limits.latch = declare_parameter<bool>("divergence_latch", limits.latch, tuning_descriptor);

  // 校验与相邻的 lio_timeout_s 对齐：这几个参数刚暴露到 launch，现场可改。
  // 不校验的后果是**静默**的：NaN 参与任何比较都返回 false，三道门会一声不响地
  // 全部失效，而节点照常报 healthy —— 正是这个检测器要防的那种失效形态。
  const auto require_finite = [](double v, const char * name) {
    if (!std::isfinite(v)) {
      throw std::invalid_argument(std::string(name) + " 必须是有限数（NaN/Inf 会让门静默失效）");
    }
  };
  require_finite(limits.max_speed_mps, "divergence_max_speed_mps");
  require_finite(limits.max_abs_z_m, "divergence_max_abs_z_m");
  require_finite(limits.max_range_m, "divergence_max_range_m");
  if (limits.speed_hits_required < 1) {
    // <=0 会让"连续 N 帧"退化成"首帧超速即触发"，把防野值的设计整个抹掉。
    throw std::invalid_argument("divergence_speed_hits 必须 >= 1");
  }

  divergence_ = DivergenceDetector(limits);
  divergence_latch_enabled_ = limits.latch;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  odom_pub_ =
    create_publisher<nav_msgs::msg::Odometry>(output_odom_topic_, rclcpp::SensorDataQoS());
  health_pub_ = create_publisher<sentry_interfaces::msg::SensorHealth>(
    health_topic_, rclcpp::QoS(10).reliable());
  health_state_pub_ = create_publisher<sentry_interfaces::msg::HealthState>(
    std::string(health_pub_->get_topic_name()) + "/state", rclcpp::QoS(10).reliable());

  // 解锁发散锁存的唯一入口。语义见 sentry_bringup/LAUNCH_ARGS.md：
  // 它**只清检测器的锁存**，不重建 ivox 地图、不恢复位姿可信度。
  reset_divergence_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/reset_divergence",
    [this](
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
      onResetDivergence(request, response);
    });

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    input_odom_topic_, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { onOdom(msg); });

  health_timer_ = create_wall_timer(100ms, [this]() { onHealthTick(); });

  RCLCPP_INFO(
    get_logger(),
    "pose_adapter started: in=%s expected_frames=%s->%s lio_body=%s big_yaw=%s fake=%s "
    "z_offset=%.3f",
    input_odom_topic_.c_str(), expected_lio_parent_frame_id_.c_str(),
    expected_lio_child_frame_id_.c_str(),
    lio_body_frame_.c_str(), big_yaw_frame_.c_str(),
    fake_base_frame_.c_str(), z_offset_);
}

bool PoseAdapterNode::ensureExtrinsic()
{
  if (extrinsic_ready_) {
    return true;
  }
  // 静态外参 big_yaw_link -> lio_body_frame（URDF/RSP 发），求逆得 lio_body -> big。
  try {
    const geometry_msgs::msg::TransformStamped tf_big_liobody =
      tf_buffer_->lookupTransform(big_yaw_frame_, lio_body_frame_, tf2::TimePointZero);
    tf2::Transform t_big_liobody;
    tf2::fromMsg(tf_big_liobody.transform, t_big_liobody);
    liobody_to_big_ = t_big_liobody.inverse();
    extrinsic_ready_ = true;
    RCLCPP_INFO(
      get_logger(), "Cached static extrinsic %s <- %s", big_yaw_frame_.c_str(),
      lio_body_frame_.c_str());
    return true;
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "Waiting static TF %s <- %s: %s", big_yaw_frame_.c_str(),
      lio_body_frame_.c_str(), ex.what());
    return false;
  }
}

void PoseAdapterNode::onOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  const rclcpp::Time incoming_time(msg->header.stamp, get_clock()->get_clock_type());
  if (received_any_ && incoming_time < last_odom_time_) {
    RCLCPP_WARN(get_logger(), "检测到 LIO 时间戳回拨，清空动态定位状态并重新锁定 yaw");
    resetAfterClockRewind();
  }
  // `received_any_` 用于诊断“是否收到过 LIO”，而 `last_odom_time_` 只记录真正通过
  // 帧契约、发散门和静态外参检查并产出下游位姿的时间。被丢弃的帧不能刷新它，因为
  // 它同时是上面那条回拨判据的参考点：一个比丢帧早、却仍晚于最后一次有效输出的乱序
  // 戳会被误判成回拨，`resetAfterClockRewind()` 清空检测器历史后，该帧就以“首帧”
  // 身份绕过速度门与相对高度门发布出去。
  //
  // 不要把理由写成“否则持续丢帧时 health 会一直报 healthy”——那个场景构造不出来：
  // 丢帧不推进检测器基线，连续亚毫秒帧的 dt 会累积，第二帧就重新越过 1 ms 被接受；
  // 只有完全重复的戳才能持续丢帧，而那时基线刷不刷新都停在同一个值。帧契约失败、
  // 发散锁存、外参未就绪这三条路径也各有更早的降级分支，轮不到超时判据。
  received_any_ = true;

  input_frame_diagnostic_ = validateOdometryFrameContract(
    *msg, expected_lio_parent_frame_id_, expected_lio_child_frame_id_);
  input_frames_valid_ = input_frame_diagnostic_.empty();
  if (!input_frames_valid_) {
    RCLCPP_ERROR_THROTTLE(
      get_logger(), *get_clock(), 2000, "%s; skip pose output",
      input_frame_diagnostic_.c_str());
    return;
  }

  // 发散检测放在任何 TF/odom 输出之前：一旦 LIO 飞掉，下游拿到的位姿是幻觉，
  // 继续发比不发更危险（Nav2 会按幻觉位姿规划，costmap 会被错误位姿写坏）。
  // 这里用的是 **LIO 原始位姿**，不是反推后的 fake pose —— 反推是刚体变换，
  // 不会把发散变小，但用原始值可以让阈值直接对应 Point-LIO 的输出。
  const bool was_diverged = divergence_.diverged();
  const DivergenceResult divergence_result = divergence_.update(
    incoming_time.seconds(), msg->pose.pose.position.x, msg->pose.pose.position.y,
    msg->pose.pose.position.z, msg->pose.pose.orientation.x, msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z, msg->pose.pose.orientation.w);
  if (divergence_result.diverged()) {
    if (!was_diverged) {
      RCLCPP_ERROR(
        get_logger(), "%s；停止发布 /odom 与动态 TF，定位状态降级",
        divergence_result.diagnostic.c_str());
    }
    return;
  }
  if (divergence_result.dropped()) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000, "%s；本帧不发布 /odom 与动态 TF",
      divergence_result.diagnostic.c_str());
    return;
  }

  // 这一帧过了三道门 => 不在发散态，"跨回拨保留的锁存" 这个说法此刻已不成立。
  // 必须在这里清，不能只在回拨路径里补 else：`divergence_latch:=false` 时检测器
  // 每帧重新判定，会出现「发散 -> 回拨(置位) -> 自行恢复 -> 全新的一次发散」，
  // 此时既没有锁存也和回拨无关，诊断却会把运维引向"去调复位服务"，方向反了。
  divergence_latched_across_rewind_ = false;

  if (!ensureExtrinsic()) {
    return;  // 静态外参未就绪，不发 TF（health timer 报 degraded）。
  }

  tf2::Transform odom_to_liobody;
  tf2::fromMsg(msg->pose.pose, odom_to_liobody);

  if (!yaw_init_locked_) {
    const tf2::Transform odom_to_big = odom_to_liobody * liobody_to_big_;
    yaw_init_ = extractYaw(odom_to_big);
    yaw_init_locked_ = true;
    RCLCPP_INFO(get_logger(), "Locked fake_yaw_base yaw_init = %.4f rad", yaw_init_);
  }

  const FakePoseResult r = computeFakePose(odom_to_liobody, liobody_to_big_, yaw_init_, z_offset_);

  // odom -> fake_yaw_base（TF 时间戳继承 LIO odom stamp，禁用 now()，红线 7）。
  geometry_msgs::msg::TransformStamped tf_fake;
  tf_fake.header.stamp = msg->header.stamp;
  tf_fake.header.frame_id = odom_frame_;
  tf_fake.child_frame_id = fake_base_frame_;
  tf_fake.transform = tf2::toMsg(r.odom_to_fake);
  tf_broadcaster_->sendTransform(tf_fake);

  // fake_yaw_base -> big_yaw_link
  geometry_msgs::msg::TransformStamped tf_big;
  tf_big.header.stamp = msg->header.stamp;
  tf_big.header.frame_id = fake_base_frame_;
  tf_big.child_frame_id = big_yaw_frame_;
  tf_big.transform = tf2::toMsg(r.fake_to_big);
  tf_broadcaster_->sendTransform(tf_big);

  // /odom（odom -> fake_yaw_base）：Nav2 默认 odom_topic=odom。
  // twist 从 LIO body 旋转到 fake_yaw_base，covariance 继承上游。
  const tf2::Transform fake_to_liobody = r.fake_to_big * liobody_to_big_.inverse();
  odom_pub_->publish(makeFakeOdometry(*msg, r, fake_to_liobody, odom_frame_, fake_base_frame_));

  // 只有两条动态 TF 和 /odom 都已提交后，才把该帧作为“最后一次有效输出”。这个
  // 提交点同时作为后续时钟回拨检测的参考，避免 drop/非法帧的时间戳污染基线。
  last_odom_time_ = incoming_time;
}

void PoseAdapterNode::onHealthTick()
{
  const auto stamp_now = now();
  if (has_clock_sample_ && stamp_now.nanoseconds() < last_clock_time_ns_) {
    RCLCPP_WARN(get_logger(), "检测到 ROS 时钟回拨，清空动态定位状态并等待新里程计");
    resetAfterClockRewind();
  }
  last_clock_time_ns_ = stamp_now.nanoseconds();
  has_clock_sample_ = true;

  bool healthy = false;
  std::string diag;
  using State = sentry_interfaces::msg::HealthState;
  uint32_t flags = 0;
  if (divergence_.diverged()) {
    flags = State::LOCALIZATION_DIVERGED;
    // 必须排在 received_any_ 之前：回拨会把 received_any_ 清成 false，若让
    // "no lio odom yet" 抢先，跨回拨保留的锁存就会被那句话盖住 —— 运维看到的
    // 是"还没收到里程计"，而真实原因是"上一纪元锁存至今未解除"，方向完全相反。
    diag = divergence_latched_across_rewind_
             ? "lio divergence latch held across clock rewind; call ~/reset_divergence "
               "after restarting Point-LIO (was: " +
                 divergence_.reason() + ")"
             : divergence_.reason();
  } else if (!received_any_) {
    flags = State::INPUT_UNAVAILABLE;
    diag = "no lio odom yet";
  } else if (!input_frames_valid_) {
    flags = State::INPUT_INVALID;
    diag = input_frame_diagnostic_;
  } else if (!extrinsic_ready_) {
    flags = State::TF_MISSING;
    diag = "waiting static extrinsic";
  } else if (!isFreshAge((stamp_now - last_odom_time_).seconds(), lio_timeout_s_)) {
    flags = State::INPUT_STALE;
    diag = "lio odom timeout";
  } else {
    healthy = true;
    diag = "ok";
  }
  publishHealth(healthy, diag, flags);
}

void PoseAdapterNode::resetAfterClockRewind()
{
  received_any_ = false;
  input_frames_valid_ = false;
  input_frame_diagnostic_.clear();
  yaw_init_locked_ = false;
  yaw_init_ = 0.0;
  last_odom_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

  // 只丢历史，**不解锁**。旧纪元的 prev 位姿与新纪元的 stamp 相减会算出假的巨大
  // 速度，必须丢；但锁存的立论是"ivox 地图已被污染"，而回拨（重启 Gazebo、bag
  // 重放）并不重启 Point-LIO，地图没有因此变干净。顺手解锁等于在地图还脏的时候
  // 把幻觉位姿重新放行。完整语义见 divergence_detector.hpp 的类注释。
  divergence_.resetHistory();

  if (divergence_latch_enabled_ && divergence_.diverged()) {
    // 这条日志是这个设计的安全网：不打的话，"上一轮锁过 + 只重启仿真不重启定位"
    // 会表现为新一轮起来就永久降级、车不动，而 onOdom 里的 ERROR 只在
    // false->true 跳变时打，跨回拨保留的锁存不会产生任何新日志。
    //
    // 条件里的 divergence_latch_enabled_ 不能省：非锁存模式下 diverged() 只表示
    // "上一帧在发散"，下一帧就会自行解除，此时说"锁存保留"是假的。
    divergence_latched_across_rewind_ = true;
    RCLCPP_ERROR(
      get_logger(),
      "时钟回拨，但发散锁存**保留**（原因：%s）。ivox 地图未因回拨而重建，位姿仍不可信；"
      "/odom 与动态 TF 继续停发。确认已重启 Point-LIO 或确认是误触发后，"
      "调用 %s/reset_divergence 解锁。",
      divergence_.reason().c_str(), get_name());
  }
}

void PoseAdapterNode::onResetDivergence(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;
  const bool was_diverged = divergence_.diverged();
  const std::string previous_reason = divergence_.reason();

  response->success = true;
  if (!was_diverged) {
    // 未锁存时**什么都不做**。此前这里无条件调 reset()，会顺手清掉 first_z_ 这个
    // z 门基准，却回一句 "nothing to clear" —— 行为与返回值不符，而且把 z 门的
    // 参考面悄悄挪到当前高度。宁可空转，也不在运维以为无副作用时改判据基准。
    RCLCPP_INFO(get_logger(), "~/reset_divergence 被调用，但当前未锁存，无操作。");
    response->message = "not latched; nothing cleared";
    return;
  }

  divergence_.reset();
  divergence_latched_across_rewind_ = false;

  // WARN 而不是 INFO：这个接口有陷阱，它不恢复定位可信度，只是把门重新打开。
  RCLCPP_WARN(
    get_logger(),
    "发散锁存已由 ~/reset_divergence 显式清除（原锁存原因：%s）。"
    "注意：本服务**不重建 ivox 地图、不恢复位姿可信度**；"
    "若这次是真发散而非误触发，正确做法是重启定位而不是解锁。",
    previous_reason.c_str());
  response->message = "divergence latch cleared (was: " + previous_reason +
                      "); this does NOT restore pose trustworthiness";
}

void PoseAdapterNode::publishHealth(bool healthy, const std::string & diagnostic, uint32_t flags)
{
  sentry_interfaces::msg::SensorHealth h;
  h.header.stamp = now();  // 节点自身状态心跳，非传感器派生数据，允许 now()。
  h.header.frame_id = fake_base_frame_;
  h.sensor_name = "pose_adapter";
  h.healthy = healthy;
  h.degraded = !healthy;
  h.diagnostic = diagnostic;
  health_pub_->publish(h);
  health_state_pub_->publish(sentry_interfaces::makeHealthState(
    h.header, sentry_interfaces::msg::HealthState::COMPONENT_LOCALIZATION,
    h.healthy, h.degraded, flags, h.diagnostic));
}

}  // namespace sentry_localization
