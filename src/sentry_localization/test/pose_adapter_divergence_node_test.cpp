// 节点级集成测试：用假 LIO odometry 驱动真实 PoseAdapterNode，验证发散门控的
// **运行时行为**，而不只是 DivergenceDetector 这个纯逻辑类。
//
// 为什么需要它：divergence_detector_test.cpp 有 23 条用例，但全部只测那个类本身。
// 以下环节此前**零覆盖**，唯一证据是 2026-08-09 那两次手工仿真跑：
//   - 发散后 /odom 与两条动态 TF 是否真的停发
//   - /localization/status 是否降级、diagnostic 文本对不对
//   - 时钟回拨后锁存是否**保留**（这是 2026-08-12 定死的语义分歧点）
//   - ~/reset_divergence 是否真能解锁并让整条链恢复
//   - 节点是否把姿态合法性检查真正接到 TF/odom 输出之前
// 这些环节正是"车停住但没人知道为什么"的故障域。
//
// 不需要 Gazebo：自己广播 big_yaw_link -> mid360_imu_frame 静态外参、自己发
// /aft_mapped_to_init 即可，因此可以放进 ament_add_gtest 常规跑。

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_localization/pose_adapter_node.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace
{

/// 广播 pose_adapter 需要的静态外参，喂假 LIO odometry，并收集 /odom 与健康状态。
class Harness : public rclcpp::Node
{
public:
  Harness()
  : Node("pose_adapter_divergence_harness")
  {
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      "/aft_mapped_to_init", rclcpp::SensorDataQoS());
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr) { ++odom_count_; });
    health_sub_ = create_subscription<sentry_interfaces::msg::SensorHealth>(
      "/localization/status", rclcpp::QoS(10).reliable(),
      [this](sentry_interfaces::msg::SensorHealth::ConstSharedPtr msg) {
        last_healthy_ = msg->healthy;
        last_diagnostic_ = msg->diagnostic;
        ++health_count_;
      });
    // 直接数 /tf 上由 pose_adapter 发出的两条动态 TF。用 child_frame_id 区分：
    // fake_yaw_base 与 big_yaw_link 只有 pose_adapter 会发，本 Harness 自己广播的
    // 那条 child 是 mid360_imu_frame，不会混进来。
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
        for (const auto & t : msg->transforms) {
          if (t.child_frame_id == "fake_yaw_base") {
            ++tf_fake_count_;
          } else if (t.child_frame_id == "big_yaw_link") {
            ++tf_big_count_;
          }
        }
      });
    reset_client_ = create_client<std_srvs::srv::Trigger>("/pose_adapter/reset_divergence");
  }

  /// URDF 里 big_yaw_link -> mid360_imu_frame 是纯平移；数值不影响本测试的判定。
  void broadcastExtrinsic()
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = "big_yaw_link";
    tf.child_frame_id = "mid360_imu_frame";
    tf.transform.translation.x = 0.011;
    tf.transform.translation.y = 0.15488;
    tf.transform.translation.z = 0.13690;
    tf.transform.rotation.w = 1.0;
    broadcaster_->sendTransform(tf);
  }

  /// stamp_offset_s < 0 表示这一帧的戳比上一帧早，用来制造"时钟回拨"。
  void publishOdom(double x, double stamp_offset_s = 0.0, double z = 0.0)
  {
    publishOdomAt(
      x, rclcpp::Time(now()) + rclcpp::Duration::from_seconds(stamp_offset_s), z);
  }

  /// 用指定时间戳发布，供重复戳/亚毫秒戳的边界回归测试使用。
  void publishOdomAt(double x, const rclcpp::Time & stamp, double z = 0.0)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "camera_init";
    msg.child_frame_id = "body";
    msg.pose.pose.position.x = x;
    msg.pose.pose.position.z = z;
    msg.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(msg);
  }

  /// 位置完全正常、只有四元数烂掉。三道位置门看不见这种失效。
  void publishOdomWithBadOrientation(double x)
  {
    nav_msgs::msg::Odometry msg;
    msg.header.stamp = now();
    msg.header.frame_id = "camera_init";
    msg.child_frame_id = "body";
    msg.pose.pose.position.x = x;
    msg.pose.pose.orientation.x = std::numeric_limits<double>::quiet_NaN();
    msg.pose.pose.orientation.w = 1.0;
    odom_pub_->publish(msg);
  }

  int odom_count_{0};
  int health_count_{0};
  int tf_fake_count_{0};
  int tf_big_count_{0};
  bool last_healthy_{false};
  std::string last_diagnostic_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;

private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sentry_interfaces::msg::SensorHealth>::SharedPtr health_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
};

class PoseAdapterDivergenceNode : public ::testing::Test
{
protected:
  virtual rclcpp::NodeOptions nodeOptions() const
  {
    return rclcpp::NodeOptions{};
  }

  void SetUp() override
  {
    adapter_ = std::make_shared<sentry_localization::PoseAdapterNode>(nodeOptions());
    harness_ = std::make_shared<Harness>();
    exec_.add_node(adapter_);
    exec_.add_node(harness_);
    // 先把静态外参喂进去：外参未就绪时 pose_adapter 不发 /odom，
    // 那样后面的"停发"断言会变得没有意义（本来就没发过）。
    pumpTfOnly(40);
  }

  void TearDown() override
  {
    exec_.remove_node(harness_);
    exec_.remove_node(adapter_);
  }

  void pumpTfOnly(int iterations)
  {
    for (int i = 0; i < iterations; ++i) {
      harness_->broadcastExtrinsic();
      exec_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  /// 每次推进都同时广播外参与一帧 odom。step 是每帧的 x 增量。
  void pumpOdom(int iterations, double step, double stamp_offset_s = 0.0)
  {
    for (int i = 0; i < iterations; ++i) {
      harness_->broadcastExtrinsic();
      x_ += step;
      harness_->publishOdom(x_, stamp_offset_s);
      exec_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  /// 只沿 z 轴推进，供隔离高度门和 reset 服务副作用的测试使用。
  void pumpOdomZ(int iterations, double step)
  {
    for (int i = 0; i < iterations; ++i) {
      harness_->broadcastExtrinsic();
      z_ += step;
      harness_->publishOdom(0.0, 0.0, z_);
      exec_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  bool callReset()
  {
    if (!harness_->reset_client_->wait_for_service(std::chrono::seconds(2))) {
      return false;
    }
    auto future = harness_->reset_client_->async_send_request(
      std::make_shared<std_srvs::srv::Trigger::Request>());
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      exec_.spin_some(std::chrono::milliseconds(5));
      if (future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
        return future.get()->success;
      }
    }
    return false;
  }

  /// 只 spin 不发布，等到 /odom 与 /tf 的计数连续多轮不变为止。
  ///
  /// 为什么必须有：/tf 用 reliable QoS，消息会排队补投递。不等它稳定就去捕获
  /// "锁存时刻的计数"，会捕到一个还在追赶的中间值，随后到达的补投递看起来就像
  /// "锁存后 TF 仍在发"——一个纯粹由测试时序制造的假失败。
  void settleCounts()
  {
    int last_fake = -1;
    int last_big = -1;
    int last_odom = -1;
    int stable = 0;
    for (int i = 0; i < 300 && stable < 20; ++i) {
      exec_.spin_some(std::chrono::milliseconds(5));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      if (
        harness_->tf_fake_count_ == last_fake && harness_->tf_big_count_ == last_big &&
        harness_->odom_count_ == last_odom) {
        ++stable;
      } else {
        stable = 0;
        last_fake = harness_->tf_fake_count_;
        last_big = harness_->tf_big_count_;
        last_odom = harness_->odom_count_;
      }
    }
  }

  /// 把 LIO 估计推到明显超过帧间速度门（默认 5.0 m/s，连续 2 帧）。
  /// 每帧间隔约 15 ms，跳 2 m/帧 => 实测约 190 m/s，远超阈值。
  ///
  /// 中段刻意继续喂**正常**位姿：健康状态由 100 ms 的 wall timer 发布，
  /// 只跳 6 帧（约 90 ms）的话跳变还没被发出来，断言会读到旧值。
  /// 继续喂正常位姿不会影响锁存 —— 那正是锁存该做的事，顺带也验证了这一点。
  /// 末尾 settleCounts() 等计数收敛，理由见上。
  void driveDivergence()
  {
    pumpOdom(6, 2.0);
    pumpOdom(20, 0.002);
    settleCounts();
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<sentry_localization::PoseAdapterNode> adapter_;
  std::shared_ptr<Harness> harness_;
  double x_{0.0};
  double z_{0.0};
};

TEST(PoseAdapterParameterValidation, RejectsNonFiniteDivergenceThresholds)
{
  for (const char * name : {
         "divergence_max_speed_mps", "divergence_max_abs_z_m", "divergence_max_range_m"}) {
    rclcpp::NodeOptions options;
    options.append_parameter_override(name, std::numeric_limits<double>::quiet_NaN());
    EXPECT_THROW(
      {
        auto node = std::make_shared<sentry_localization::PoseAdapterNode>(options);
        (void)node;
      },
      std::invalid_argument)
      << "参数 " << name << " 接受 NaN";
  }
}

TEST(PoseAdapterParameterValidation, RejectsNonPositiveSpeedHitCount)
{
  rclcpp::NodeOptions options;
  options.append_parameter_override("divergence_speed_hits", 0);
  EXPECT_THROW(
    {
      auto node = std::make_shared<sentry_localization::PoseAdapterNode>(options);
      (void)node;
    },
    std::invalid_argument);
}

class PoseAdapterDivergenceZOnly : public PoseAdapterDivergenceNode
{
protected:
  rclcpp::NodeOptions nodeOptions() const override
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("divergence_max_speed_mps", 0.0);
    options.append_parameter_override("divergence_max_range_m", 0.0);
    return options;
  }
};

// 绝对距离门不得依赖历史：adapter 刚启动时收到的第一帧已在场外，
// 这一帧必须直接锁存，不能先流入 Nav2 再等第二帧拦截。
TEST_F(PoseAdapterDivergenceNode, FirstOutOfRangePoseIsGatedBeforeAnyOutput)
{
  harness_->broadcastExtrinsic();
  harness_->publishOdom(101.0);
  for (int i = 0; i < 30; ++i) {
    exec_.spin_some(std::chrono::milliseconds(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  settleCounts();

  EXPECT_EQ(harness_->odom_count_, 0) << "超界首帧不得发布 /odom";
  EXPECT_EQ(harness_->tf_fake_count_, 0) << "超界首帧不得发布动态 TF";
  EXPECT_EQ(harness_->tf_big_count_, 0) << "超界首帧不得发布动态 TF";
  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("range from lio origin"), std::string::npos);
}

// 重复时间戳不是发散锁存，但该帧也不能被发布；否则无法计算物理速度的
// 位置跳变会进入 /odom 与 TF buffer。
TEST_F(PoseAdapterDivergenceNode, DuplicateTimestampPoseIsDroppedWithoutOutput)
{
  const rclcpp::Time stamp = harness_->now();
  harness_->broadcastExtrinsic();
  harness_->publishOdomAt(0.0, stamp);
  for (int i = 0; i < 20; ++i) {
    exec_.spin_some(std::chrono::milliseconds(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  settleCounts();
  ASSERT_GT(harness_->odom_count_, 0) << "首帧基线未建立，丢帧断言无意义";
  ASSERT_GT(harness_->tf_fake_count_, 0);
  ASSERT_GT(harness_->tf_big_count_, 0);
  const int odom_before = harness_->odom_count_;
  const int tf_fake_before = harness_->tf_fake_count_;
  const int tf_big_before = harness_->tf_big_count_;

  harness_->publishOdomAt(5.0, stamp);
  settleCounts();

  EXPECT_EQ(harness_->odom_count_, odom_before) << "重复戳帧不得发布 /odom";
  EXPECT_EQ(harness_->tf_fake_count_, tf_fake_before) << "重复戳帧不得发布动态 TF";
  EXPECT_EQ(harness_->tf_big_count_, tf_big_before) << "重复戳帧不得发布动态 TF";
  EXPECT_EQ(harness_->last_diagnostic_.find("diverged"), std::string::npos)
    << "单帧丢弃不应误触发散锁存";
}

// 被丢弃的帧不得成为时钟回拨判据的参考点。
//
// `last_odom_time_` 若在丢帧时就被刷新，一个"比丢帧早、但比最后一次有效输出晚"的
// 乱序亚毫秒戳会被 `onOdom` 误判成时钟回拨，进而 `resetAfterClockRewind()` 清空
// 检测器历史；该帧随即以"首帧"身份绕过速度门与相对高度门被放行，保护等级静默降到
// 只剩绝对距离门。真实时钟并没有回拨，日志里那句回拨 WARN 也是假的。
//
// 注意这条路径才是该语义唯一可观测的地方：丢帧不推进检测器基线（见
// `divergence_detector.cpp` 的 kDrop 分支），所以连续亚毫秒帧的 dt 会累积，
// 第二帧就重新越过 1 ms 被接受 —— "持续丢帧把 health 拖成 healthy" 构造不出来。
TEST_F(PoseAdapterDivergenceNode, DroppedFrameDoesNotBecomeClockRewindReference)
{
  const rclcpp::Time base = harness_->now();
  harness_->broadcastExtrinsic();
  harness_->publishOdomAt(0.0, base);
  settleCounts();
  ASSERT_GT(harness_->odom_count_, 0) << "基线帧未发布，后面的断言无意义";

  // 相对最后一次有效输出前进 0.9 ms（< 1 ms）：丢弃，且不推进检测器基线。
  harness_->publishOdomAt(1.0, base + rclcpp::Duration::from_seconds(0.0009));
  settleCounts();
  const int odom_before = harness_->odom_count_;
  const int tf_fake_before = harness_->tf_fake_count_;
  const int tf_big_before = harness_->tf_big_count_;

  // 比上一个丢弃帧早，但仍比最后一次有效输出晚 0.5 ms。时钟没有回拨，相对有效
  // 输出也只前进了 0.5 ms，因此这一帧只能同样被丢弃，而不是被当成首帧放行。
  harness_->publishOdomAt(2.0, base + rclcpp::Duration::from_seconds(0.0005));
  settleCounts();

  EXPECT_EQ(harness_->odom_count_, odom_before)
    << "丢弃帧成了回拨基线：乱序亚毫秒帧被误判为回拨后当作首帧放行";
  EXPECT_EQ(harness_->tf_fake_count_, tf_fake_before) << "同上，动态 TF 也被放行";
  EXPECT_EQ(harness_->tf_big_count_, tf_big_before) << "同上，动态 TF 也被放行";
}

TEST_F(PoseAdapterDivergenceZOnly, HealthyResetDoesNotRebaseHeightGate)
{
  harness_->broadcastExtrinsic();
  harness_->publishOdom(0.0, 0.0, 0.0);
  exec_.spin_some(std::chrono::milliseconds(5));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));

  pumpOdomZ(20, 0.05);  // z=1.0，仍健康
  settleCounts();
  ASSERT_TRUE(harness_->last_healthy_);
  ASSERT_TRUE(callReset());  // 健康态应当是无副作用 no-op

  pumpOdomZ(42, 0.05);  // z=3.1；基准若仍为首帧 0，应触发高度门
  settleCounts();

  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("height from start"), std::string::npos)
    << "健康态 reset 不得悄悄移动 z 门基准，实际为: " << harness_->last_diagnostic_;
}

// 基线：正常位姿下 /odom 与两条动态 TF 必须都在发，状态必须 healthy。
// 没有这条，后面所有"停发/降级"的断言都可能是"本来就没工作"的假阳性。
TEST_F(PoseAdapterDivergenceNode, HealthyPosePublishesOdomAndTfAndReportsOk)
{
  pumpOdom(40, 0.002);  // 0.002 m / 15 ms ≈ 0.13 m/s，远低于 5.0 门限

  EXPECT_GT(harness_->odom_count_, 0);
  EXPECT_GT(harness_->tf_fake_count_, 0) << "odom->fake_yaw_base 应在广播";
  EXPECT_GT(harness_->tf_big_count_, 0) << "fake_yaw_base->big_yaw_link 应在广播";
  EXPECT_GT(harness_->health_count_, 0);
  EXPECT_TRUE(harness_->last_healthy_);
  EXPECT_EQ(harness_->last_diagnostic_, "ok");
}

// 核心用例：发散后 /odom **与两条动态 TF** 必须一起停发，且健康状态必须降级并说明原因。
// TF 那两条断言是刻意加的：onOdom 在 sendTransform 之前 return，只数 /odom
// 证明不了 TF 也停了，而 TF 停发对 Nav2 的影响比 /odom 停发更直接
// （costmap 与 controller 都要查 odom->base 链）。
TEST_F(PoseAdapterDivergenceNode, DivergenceStopsOdomAndTfAndDegradesHealth)
{
  pumpOdom(30, 0.002);
  ASSERT_GT(harness_->odom_count_, 0) << "基线未成立，后面的停发断言无意义";
  ASSERT_GT(harness_->tf_fake_count_, 0);
  ASSERT_GT(harness_->tf_big_count_, 0);

  driveDivergence();
  const int odom_at_latch = harness_->odom_count_;
  const int tf_fake_at_latch = harness_->tf_fake_count_;
  const int tf_big_at_latch = harness_->tf_big_count_;

  // 继续喂正常位姿：锁存必须让它们照样被挡住。
  pumpOdom(40, 0.002);

  EXPECT_EQ(harness_->odom_count_, odom_at_latch) << "发散后 /odom 必须停发";
  EXPECT_EQ(harness_->tf_fake_count_, tf_fake_at_latch)
    << "发散后 odom->fake_yaw_base 必须停发";
  EXPECT_EQ(harness_->tf_big_count_, tf_big_at_latch)
    << "发散后 fake_yaw_base->big_yaw_link 必须停发";
  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("diverged"), std::string::npos)
    << "诊断文本应说明是发散，实际为: " << harness_->last_diagnostic_;
}

// 语义分歧点：时钟回拨**不解锁**。
// 理由是回拨（重启 Gazebo / bag 重放）不重启 Point-LIO，ivox 地图仍是脏的。
// 这条同时锁住诊断文本必须能区分"正在发散"与"锁存跨回拨保留" —— 不区分的话，
// 回拨会把 received_any_ 清成 false，"no lio odom yet" 会盖住真实原因。
TEST_F(PoseAdapterDivergenceNode, ClockRewindKeepsLatchAndSaysSo)
{
  pumpOdom(30, 0.002);
  driveDivergence();
  ASSERT_FALSE(harness_->last_healthy_);
  const int odom_at_latch = harness_->odom_count_;
  const int tf_fake_at_latch = harness_->tf_fake_count_;

  // 制造一次回拨。偏移量要大于 settleCounts() 期间流逝的 wall clock，否则
  // "比上一帧早 0.2 s" 会被那段等待吃掉，根本构不成回拨（实测踩过）。
  // 取 5 s 也更贴近真实场景：重启 Gazebo 是跳回 0，本来就是大跳。
  pumpOdom(1, 0.002, -5.0);
  pumpOdom(40, 0.002);

  EXPECT_EQ(harness_->odom_count_, odom_at_latch) << "回拨不得让 /odom 重新放行";
  EXPECT_EQ(harness_->tf_fake_count_, tf_fake_at_latch) << "回拨不得让动态 TF 重新放行";
  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("across clock rewind"), std::string::npos)
    << "回拨后诊断必须明说锁存被保留，实际为: " << harness_->last_diagnostic_;
  EXPECT_EQ(harness_->last_diagnostic_.find("no lio odom yet"), std::string::npos)
    << "回拨清空 received_any_ 不得盖住真实原因";
}

// 解锁只有一条路：显式服务。解锁后整条链必须真的恢复（/odom 与两条 TF 重新发、
// 状态回 ok）。
TEST_F(PoseAdapterDivergenceNode, ResetServiceUnlatchesAndRestoresOutput)
{
  pumpOdom(30, 0.002);
  driveDivergence();
  ASSERT_FALSE(harness_->last_healthy_);
  const int odom_at_latch = harness_->odom_count_;
  const int tf_fake_at_latch = harness_->tf_fake_count_;
  const int tf_big_at_latch = harness_->tf_big_count_;

  ASSERT_TRUE(callReset()) << "~/reset_divergence 调用失败";

  pumpOdom(40, 0.002);

  EXPECT_GT(harness_->odom_count_, odom_at_latch) << "解锁后 /odom 必须恢复发布";
  EXPECT_GT(harness_->tf_fake_count_, tf_fake_at_latch) << "解锁后动态 TF 必须恢复";
  EXPECT_GT(harness_->tf_big_count_, tf_big_at_latch) << "解锁后动态 TF 必须恢复";
  EXPECT_TRUE(harness_->last_healthy_);
  EXPECT_EQ(harness_->last_diagnostic_, "ok");
}

// 解锁后再次发散必须能再次抓到 —— 防止复位把检测器打成永久失效。
TEST_F(PoseAdapterDivergenceNode, DetectorStillArmedAfterReset)
{
  pumpOdom(30, 0.002);
  driveDivergence();
  ASSERT_TRUE(callReset());
  pumpOdom(30, 0.002);
  ASSERT_TRUE(harness_->last_healthy_);

  driveDivergence();

  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("diverged"), std::string::npos);
}

// 位置正常但四元数是 NaN：三道位置门看不见，必须由姿态合法性检查挡住。
// 这条闭合的是**接线**——单测只证明检测器会拒，不证明节点真把四元数传了进去。
// 不挡的话，NaN 四元数会流进 tf2::fromMsg，Nav2 拿到的是全 NaN 的位姿，
// 而不是"没有位姿"，后者至少能 fail-closed，前者会让下游行为完全不可预期。
TEST_F(PoseAdapterDivergenceNode, NonFiniteOrientationIsGatedAtNodeLevel)
{
  pumpOdom(30, 0.002);
  ASSERT_GT(harness_->odom_count_, 0);
  ASSERT_GT(harness_->tf_fake_count_, 0);
  settleCounts();
  const int odom_before = harness_->odom_count_;
  const int tf_before = harness_->tf_fake_count_;

  for (int i = 0; i < 10; ++i) {
    harness_->broadcastExtrinsic();
    harness_->publishOdomWithBadOrientation(0.1);
    exec_.spin_some(std::chrono::milliseconds(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  pumpOdom(20, 0.002);  // 位置恢复正常也不该解锁

  EXPECT_EQ(harness_->odom_count_, odom_before) << "NaN 四元数后 /odom 必须停发";
  EXPECT_EQ(harness_->tf_fake_count_, tf_before) << "NaN 四元数后动态 TF 必须停发";
  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("orientation"), std::string::npos)
    << "诊断应指出是姿态问题，实际为: " << harness_->last_diagnostic_;
}

/// `divergence_latch:=false` 的隔离实验模式。这个参数 2026-08-12 才暴露到 launch，
/// 正是会被人拿去做隔离实验的时候，所以它的诊断文本必须也是对的。
class PoseAdapterDivergenceUnlatched : public PoseAdapterDivergenceNode
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.append_parameter_override("divergence_latch", false);
    adapter_ = std::make_shared<sentry_localization::PoseAdapterNode>(options);
    harness_ = std::make_shared<Harness>();
    exec_.add_node(adapter_);
    exec_.add_node(harness_);
    pumpTfOnly(40);
  }
};

// 非锁存模式下，"跨回拨保留锁存"这套说辞根本不成立，诊断不得说这句话。
//
// 抓的是这个序列：发散 -> 回拨 -> 自行恢复 -> **全新的一次**发散。
// 若跨回拨标志只在服务里清、且置位时不看是否真的启用了锁存，最后那次全新发散
// 会被报成 "latch held across clock rewind"，把运维引向"去调复位服务"，
// 而实际该查的是这次新发散本身 —— 方向完全相反。
//
// ⚠ 这条锁的是**对外契约**（诊断文本不得误导），它由两道独立机制共同保证：
// resetAfterClockRewind() 里的 divergence_latch_enabled_ 前置条件，以及 onOdom 里
// "过了三道门就清标志"。两者都在时它不会失败；单独去掉任一道也仍不会失败。
// 想验证某一道，得把两道一起去掉 —— 这是刻意的冗余，不是测试无效。
TEST_F(PoseAdapterDivergenceUnlatched, RewindFlagDoesNotLeakIntoLaterDivergence)
{
  pumpOdom(30, 0.002);
  ASSERT_TRUE(harness_->last_healthy_);

  // 持续发散约 300 ms，确保 100 ms 的健康计时器至少跑一拍。
  // 非锁存模式下只跳 6 帧的话，健康状态还没发出来就已经自行恢复了。
  pumpOdom(20, 2.0);
  ASSERT_FALSE(harness_->last_healthy_) << "非锁存模式下持续发散也应报降级";

  pumpOdom(1, 0.002, -5.0);  // 回拨（此刻检测器仍处于发散态）
  pumpOdom(40, 0.002);       // 非锁存模式：自行恢复
  ASSERT_TRUE(harness_->last_healthy_) << "非锁存模式应能自行恢复";

  pumpOdom(20, 2.0);  // 全新的一次发散

  EXPECT_FALSE(harness_->last_healthy_);
  EXPECT_NE(harness_->last_diagnostic_.find("diverged"), std::string::npos);
  EXPECT_EQ(harness_->last_diagnostic_.find("across clock rewind"), std::string::npos)
    << "非锁存模式不该提锁存，实际为: " << harness_->last_diagnostic_;
}

TEST(PoseAdapterParameterValidation, ReadOnlyStartupParametersRejectRuntimeSet)
{
  // P4：lio_timeout_s 为构造期只读——冷启动覆盖照常生效，运行 set 明确拒绝。
  // 默认值锁定：与 sentry_config.components.DEFAULTS["pose"]["lio_timeout_s"] 同为 0.5；
  // 直接启动（无计划覆盖）的后备默认不得与显式输入猜偏。
  auto bare = std::make_shared<sentry_localization::PoseAdapterNode>(rclcpp::NodeOptions{});
  EXPECT_DOUBLE_EQ(bare->get_parameter("lio_timeout_s").as_double(), 0.5);
  rclcpp::NodeOptions options;
  options.append_parameter_override("lio_timeout_s", 0.25);
  auto node = std::make_shared<sentry_localization::PoseAdapterNode>(options);
  EXPECT_DOUBLE_EQ(node->get_parameter("lio_timeout_s").as_double(), 0.25)
    << "冷启动覆盖必须在 read_only 声明下照常生效";
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("lio_timeout_s", 0.4)).successful)
    << "lio_timeout_s 必须在运行期拒绝 set";
  EXPECT_FALSE(node->set_parameter(rclcpp::Parameter("divergence_max_speed_mps", 4.0)).successful)
    << "发散阈值必须保持只读";
  EXPECT_DOUBLE_EQ(node->get_parameter("lio_timeout_s").as_double(), 0.25);
}

}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
