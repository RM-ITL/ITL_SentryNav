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
  lio_timeout_s_ = declare_parameter<double>("lio_timeout_s", 0.5);
  z_offset_ = declare_parameter<double>("z_offset", 0.20);
  if (!std::isfinite(lio_timeout_s_) || lio_timeout_s_ < 0.0) {
    throw std::invalid_argument("lio_timeout_s 必须是有限且 >= 0 的数");
  }

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  odom_pub_ =
    create_publisher<nav_msgs::msg::Odometry>(output_odom_topic_, rclcpp::SensorDataQoS());
  health_pub_ = create_publisher<sentry_interfaces::msg::SensorHealth>(
    health_topic_, rclcpp::QoS(10).reliable());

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
  last_odom_time_ = incoming_time;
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
  if (!received_any_) {
    diag = "no lio odom yet";
  } else if (!input_frames_valid_) {
    diag = input_frame_diagnostic_;
  } else if (!extrinsic_ready_) {
    diag = "waiting static extrinsic";
  } else if (!isFreshAge((stamp_now - last_odom_time_).seconds(), lio_timeout_s_)) {
    diag = "lio odom timeout";
  } else {
    healthy = true;
    diag = "ok";
  }
  publishHealth(healthy, diag);
}

void PoseAdapterNode::resetAfterClockRewind()
{
  received_any_ = false;
  input_frames_valid_ = false;
  input_frame_diagnostic_.clear();
  yaw_init_locked_ = false;
  yaw_init_ = 0.0;
  last_odom_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
}

void PoseAdapterNode::publishHealth(bool healthy, const std::string & diagnostic)
{
  sentry_interfaces::msg::SensorHealth h;
  h.header.stamp = now();  // 节点自身状态心跳，非传感器派生数据，允许 now()。
  h.header.frame_id = fake_base_frame_;
  h.sensor_name = "pose_adapter";
  h.healthy = healthy;
  h.degraded = !healthy;
  h.diagnostic = diagnostic;
  health_pub_->publish(h);
}

}  // namespace sentry_localization
