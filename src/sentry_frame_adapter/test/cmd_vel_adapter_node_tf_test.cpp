// 节点级集成测试：用假 TF broadcaster 驱动真实 CmdVelAdapterNode，验证非零 yaw 下
// 整条路径（TF 查询 -> yaw 提取 -> 速度旋转 -> 发布）成立。
//
// 为什么需要它：cmd_vel_adapter_test.cpp 只测 makeCmdVelAdapterOutput 这个纯函数。
// 纯函数收到的 yaw 是**测试直接喂的**，所以以下环节全部无覆盖：
//   - lookupTransform 的 source/target 方向有没有搞反（写反了纯函数照样对）
//   - 四元数到 yaw 的提取（extractYaw 用的是 RPY 分解）
//   - TF 时间戳新鲜度判定与 tf_timeout_s 的交互
//
// 而这三处恰恰是"仿真里车朝错误方向走"的历史故障域。不需要 Gazebo：自己广播
// fake_yaw_base -> big_yaw_link 即可，因此可以放进 ament_add_gtest 常规跑。

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sentry_frame_adapter/cmd_vel_adapter_node.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"

namespace
{
constexpr double kTolerance = 1e-3;

/// 广播 fake_yaw_base -> big_yaw_link，并把 Nav2 速度打进 adapter 的输入话题。
class Harness : public rclcpp::Node
{
public:
  Harness()
  : Node("cmd_vel_adapter_tf_harness")
  {
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel_nav2_result", 10);
    out_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        last_output_ = *msg;
        ++output_count_;
      });
  }

  void broadcastYaw(double yaw)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = "fake_yaw_base";
    tf.child_frame_id = "big_yaw_link";
    tf.transform.translation.z = 0.20;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    broadcaster_->sendTransform(tf);
  }

  void publishCmd(double vx, double vy)
  {
    geometry_msgs::msg::Twist msg;
    msg.linear.x = vx;
    msg.linear.y = vy;
    cmd_pub_->publish(msg);
  }

  geometry_msgs::msg::Twist last_output_{};
  int output_count_{0};

private:
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr out_sub_;
};

/// 驱动两个节点若干周期，期间持续广播 TF 与速度。
void pump(
  rclcpp::executors::SingleThreadedExecutor & exec, Harness & harness, double yaw,
  bool publish_cmd, int iterations)
{
  for (int i = 0; i < iterations; ++i) {
    harness.broadcastYaw(yaw);
    if (publish_cmd) {
      harness.publishCmd(0.4, 0.0);
    }
    exec.spin_some(std::chrono::milliseconds(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

class CmdVelAdapterNodeTf : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    // 提高发布频率，缩短单个用例的等待时间。
    options.append_parameter_override("publish_rate_hz", 100.0);
    adapter_ = std::make_shared<sentry_frame_adapter::CmdVelAdapterNode>(options);
    harness_ = std::make_shared<Harness>();
    exec_.add_node(adapter_);
    exec_.add_node(harness_);
  }

  void TearDown() override
  {
    exec_.remove_node(harness_);
    exec_.remove_node(adapter_);
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<sentry_frame_adapter::CmdVelAdapterNode> adapter_;
  std::shared_ptr<Harness> harness_;
};

// 零 yaw 下必须是恒等变换。这条同时锁住"没有把旋转方向整体写反"——
// 写反时零 yaw 仍然恒等，所以它单独不够，要和下面的非零用例合起来看。
TEST_F(CmdVelAdapterNodeTf, ZeroYawPassesVelocityThrough)
{
  pump(exec_, *harness_, 0.0, true, 60);

  ASSERT_GT(harness_->output_count_, 0);
  EXPECT_NEAR(harness_->last_output_.linear.x, 0.4, kTolerance);
  EXPECT_NEAR(harness_->last_output_.linear.y, 0.0, kTolerance);
}

// 核心用例：真实 TF 查询下的非零 yaw。期望 v_out = R(yaw)^T · v_in，
// 即 yaw=+30° 时 (0.4, 0) -> (0.4cos30, -0.4sin30) = (0.3464, -0.2000)。
//
// 若 lookupTransform 的 source/target 写反，这里会得到 +0.2000（符号相反）——
// 纯函数测试抓不到这种错，因为它直接被喂了正确的 yaw。
TEST_F(CmdVelAdapterNodeTf, PositiveYawRotatesVelocityIntoBigYawFrame)
{
  const double yaw = 30.0 * std::acos(-1.0) / 180.0;
  pump(exec_, *harness_, yaw, true, 60);

  ASSERT_GT(harness_->output_count_, 0);
  EXPECT_NEAR(harness_->last_output_.linear.x, 0.4 * std::cos(yaw), kTolerance);
  EXPECT_NEAR(harness_->last_output_.linear.y, -0.4 * std::sin(yaw), kTolerance);
}

// 负 yaw 必须给出相反符号的横向分量。与上一条构成方向的双向约束。
TEST_F(CmdVelAdapterNodeTf, NegativeYawFlipsTheLateralComponent)
{
  const double yaw = -45.0 * std::acos(-1.0) / 180.0;
  pump(exec_, *harness_, yaw, true, 60);

  ASSERT_GT(harness_->output_count_, 0);
  EXPECT_NEAR(harness_->last_output_.linear.x, 0.4 * std::cos(yaw), kTolerance);
  EXPECT_NEAR(harness_->last_output_.linear.y, -0.4 * std::sin(yaw), kTolerance);
  EXPECT_GT(harness_->last_output_.linear.y, 0.0);  // -sin(-45°) > 0
}

// TF 存在但速度断流 -> 必须归零。这是实车的失效语义：绝不能复读上一条命令。
TEST_F(CmdVelAdapterNodeTf, StaleCommandZerosOutputEvenWithValidTf)
{
  const double yaw = 30.0 * std::acos(-1.0) / 180.0;
  pump(exec_, *harness_, yaw, true, 40);
  ASSERT_GT(harness_->output_count_, 0);
  ASSERT_NEAR(harness_->last_output_.linear.x, 0.4 * std::cos(yaw), kTolerance);

  // 停发速度，只保留 TF；默认 cmd_vel_timeout_s = 0.5 s。
  pump(exec_, *harness_, yaw, false, 160);

  EXPECT_NEAR(harness_->last_output_.linear.x, 0.0, kTolerance);
  EXPECT_NEAR(harness_->last_output_.linear.y, 0.0, kTolerance);
}

// 完全没有 TF 时也必须持续输出零速，而不是沉默或复读。
TEST_F(CmdVelAdapterNodeTf, MissingTfKeepsPublishingZeros)
{
  for (int i = 0; i < 60; ++i) {
    harness_->publishCmd(0.4, 0.0);
    exec_.spin_some(std::chrono::milliseconds(5));
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  ASSERT_GT(harness_->output_count_, 0);
  EXPECT_NEAR(harness_->last_output_.linear.x, 0.0, kTolerance);
  EXPECT_NEAR(harness_->last_output_.linear.y, 0.0, kTolerance);
}

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
