// 实际节点验证：健康心跳不能替代障碍来源，低速限制应覆盖所有上游速度。
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

#include <gtest/gtest.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sentry_frame_adapter/safety_gate_node.hpp"
#include "sentry_interfaces/msg/bridge_status.hpp"
#include "sentry_interfaces/msg/sensor_health.hpp"
#include "sentry_interfaces/msg/tf_contract_status.hpp"

namespace
{
using Health = sentry_interfaces::msg::SensorHealth;
using Cloud = sensor_msgs::msg::PointCloud2;
using Twist = geometry_msgs::msg::Twist;
using Bridge = sentry_interfaces::msg::BridgeStatus;
using Frame = sentry_interfaces::msg::TfContractStatus;

class SafetyGateReadiness : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "-r", "__ns:=/readiness_gate_test"});
    options.append_parameter_override("publish_rate_hz", 100.0);
    options.append_parameter_override("recovery_hold_s", 0.05);
    options.append_parameter_override("health_timeout_s", 0.2);
    options.append_parameter_override("cmd_vel_timeout_s", 0.2);
    options.append_parameter_override("require_bridge_status", true);
    options.append_parameter_override("require_terrain", true);
    options.append_parameter_override("terrain_timeout_s", 0.12);
    options.append_parameter_override("max_planar_speed_mps", 0.35);
    options.append_parameter_override("max_angular_speed_radps", 0.0);
    gate_ = std::make_shared<sentry_frame_adapter::SafetyGateNode>(options);
    harness_ = std::make_shared<rclcpp::Node>("harness", "/readiness_gate_test");
    command_ = harness_->create_publisher<Twist>("cmd_vel_in", 10);
    sensor_ = harness_->create_publisher<Health>("sensor_health", 10);
    localization_ = harness_->create_publisher<Health>("localization_status", 10);
    bridge_ = harness_->create_publisher<Bridge>("bridge_status", 10);
    frame_ = harness_->create_publisher<Frame>("frame_status", 10);
    local_ = harness_->create_publisher<Cloud>("terrain_map", 10);
    extended_ = harness_->create_publisher<Cloud>("terrain_map_ext", 10);
    output_sub_ = harness_->create_subscription<Twist>(
      "cmd_vel_out", 10, [this](Twist::ConstSharedPtr msg) {
        output_ = *msg;
        ++count_;
      });
    status_sub_ = harness_->create_subscription<Health>(
      "safety_gate/status", 10, [this](Health::ConstSharedPtr msg) { status_ = *msg; });
    exec_.add_node(gate_);
    exec_.add_node(harness_);
  }

  void TearDown() override
  {
    exec_.remove_node(gate_);
    exec_.remove_node(harness_);
  }

  void pump(double seconds, bool local = true, bool extended = true)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (std::chrono::steady_clock::now() < end) {
      Health health;
      health.header.stamp = harness_->now();
      health.healthy = true;
      health.degraded = false;
      sensor_->publish(health);
      localization_->publish(health);
      Frame frame;
      frame.header.stamp = harness_->now();
      frame.healthy = true;
      frame_->publish(frame);
      Bridge bridge;
      bridge.header.stamp = harness_->now();
      bridge.mode = Bridge::MODE_SERIAL;
      bridge.online = true;
      bridge.degraded = false;
      bridge_->publish(bridge);
      Twist command;
      command.linear.x = vx_;
      command.linear.y = vy_;
      command.angular.z = wz_;
      command_->publish(command);
      Cloud cloud;
      cloud.header.frame_id = cloud_frame_;
      cloud.header.stamp = freeze_stamp_ ? frozen_stamp_ : harness_->now();
      if (future_) {
        cloud.header.stamp.sec += 5;
      }
      if (local) {local_->publish(cloud);}
      if (extended) {extended_->publish(cloud);}
      exec_.spin_some(std::chrono::milliseconds(2));
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  void expectStopped()
  {
    ASSERT_GT(count_, 0);
    EXPECT_DOUBLE_EQ(output_.linear.x, 0.0);
    EXPECT_DOUBLE_EQ(output_.linear.y, 0.0);
    EXPECT_DOUBLE_EQ(output_.angular.z, 0.0);
    EXPECT_FALSE(status_.healthy) << status_.diagnostic;
  }

  rclcpp::executors::SingleThreadedExecutor exec_;
  std::shared_ptr<sentry_frame_adapter::SafetyGateNode> gate_;
  rclcpp::Node::SharedPtr harness_;
  rclcpp::Publisher<Twist>::SharedPtr command_;
  rclcpp::Publisher<Health>::SharedPtr sensor_, localization_;
  rclcpp::Publisher<Bridge>::SharedPtr bridge_;
  rclcpp::Publisher<Frame>::SharedPtr frame_;
  rclcpp::Publisher<Cloud>::SharedPtr local_, extended_;
  rclcpp::Subscription<Twist>::SharedPtr output_sub_;
  rclcpp::Subscription<Health>::SharedPtr status_sub_;
  Twist output_;
  Health status_;
  int count_{0};
  double vx_{0.2}, vy_{0.0}, wz_{0.0};
  bool future_{false}, freeze_stamp_{false};
  std::string cloud_frame_{"odom"};
  rclcpp::Time frozen_stamp_{0, 0, RCL_ROS_TIME};
};

TEST_F(SafetyGateReadiness, GateModeCannotBeChangedAtRuntime)
{
  const auto result = gate_->set_parameter(rclcpp::Parameter("enabled", false));
  EXPECT_FALSE(result.successful);
  EXPECT_TRUE(gate_->get_parameter("enabled").as_bool());
  EXPECT_TRUE(gate_->set_parameter(rclcpp::Parameter("startup_inhibit", true)).successful);
}

TEST_F(SafetyGateReadiness, FreshTerrainAllowsMotion)
{
  pump(0.35);
  ASSERT_GT(count_, 0);
  EXPECT_NEAR(output_.linear.x, 0.2, 1e-6);
  EXPECT_TRUE(status_.healthy) << status_.diagnostic;
}

TEST_F(SafetyGateReadiness, StartupInhibitHoldsMotionAndReleasePreservesFaultGates)
{
  ASSERT_TRUE(gate_->set_parameter(rclcpp::Parameter("startup_inhibit", true)).successful);
  pump(0.35);
  expectStopped();
  EXPECT_EQ(status_.diagnostic, "startup_inhibit:ok");
  ASSERT_TRUE(gate_->set_parameter(rclcpp::Parameter("startup_inhibit", false)).successful);
  pump(0.15);
  EXPECT_GT(output_.linear.x, 0.1);
  pump(0.3, false, false);
  expectStopped();
}

TEST_F(SafetyGateReadiness, HealthHeartbeatsWithoutTerrainCannotPermitMotion)
{
  pump(0.35, false, false);
  expectStopped();
}

TEST_F(SafetyGateReadiness, LocalOutageStopsEvenWhenExtendedAndHealthContinue)
{
  pump(0.35);
  ASSERT_GT(output_.linear.x, 0.1);
  pump(0.3, false, true);
  expectStopped();
  pump(0.25);
  EXPECT_GT(output_.linear.x, 0.1);
}

TEST_F(SafetyGateReadiness, ExtendedOutageStopsEvenWhenLocalAndHealthContinue)
{
  pump(0.35);
  ASSERT_GT(output_.linear.x, 0.1);
  pump(0.3, true, false);
  expectStopped();
}

TEST_F(SafetyGateReadiness, RepeatedOldStampDoesNotRefreshMeasurement)
{
  pump(0.35);
  ASSERT_GT(output_.linear.x, 0.1);
  frozen_stamp_ = harness_->now();
  freeze_stamp_ = true;
  pump(0.3);
  expectStopped();
}

TEST_F(SafetyGateReadiness, FutureMeasurementsAreRejected)
{
  future_ = true;
  pump(0.35);
  expectStopped();
}

TEST_F(SafetyGateReadiness, WrongFrameIsRejected)
{
  cloud_frame_ = "camera_init";
  pump(0.35);
  expectStopped();
}

TEST_F(SafetyGateReadiness, FinalLimitPreservesTranslationDirectionAndStopsSpin)
{
  vx_ = 0.6;
  vy_ = 0.8;
  wz_ = 2.0;
  pump(0.35);
  ASSERT_GT(count_, 0);
  EXPECT_NEAR(output_.linear.x, 0.21, 1e-6);
  EXPECT_NEAR(output_.linear.y, 0.28, 1e-6);
  EXPECT_NEAR(std::hypot(output_.linear.x, output_.linear.y), 0.35, 1e-6);
  EXPECT_DOUBLE_EQ(output_.angular.z, 0.0);
}
}  // namespace

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
