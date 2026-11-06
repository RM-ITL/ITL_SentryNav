// Copyright 2026 ITL
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/msgs/twist.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace sentry_simulation
{

namespace
{

double clamp(double value, double limit)
{
  if (value > limit) {
    return limit;
  }
  if (value < -limit) {
    return -limit;
  }
  return value;
}

}  // namespace

class PlanarForceControlPrivate
{
public:
  void OnCommand(const ignition::msgs::Twist & message)
  {
    std::lock_guard<std::mutex> lock(command_mutex);
    last_command = std::chrono::steady_clock::now();
    if (
      !std::isfinite(message.linear().x()) ||
      !std::isfinite(message.linear().y()) ||
      !std::isfinite(message.angular().z()))
    {
      target_vx = 0.0;
      target_vy = 0.0;
      target_wz = 0.0;
      if (!reported_nonfinite_command) {
        ignwarn << "PlanarForceControl 收到非有限速度指令，已 fail-closed 为零。"
                << std::endl;
        reported_nonfinite_command = true;
      }
      return;
    }
    reported_nonfinite_command = false;
    target_vx = message.linear().x();
    target_vy = message.linear().y();
    target_wz = message.angular().z();
  }

  ignition::gazebo::Model model{ignition::gazebo::kNullEntity};
  ignition::gazebo::Link chassis{ignition::gazebo::kNullEntity};
  std::string chassis_link_name{"chassis"};
  std::string topic{"/model/sentry/cmd_vel"};
  double kp_x{100.0};
  double kp_y{3000.0};
  double kp_yaw{200.0};
  double max_force_x{100.0};
  double max_force_y{200.0};
  double max_torque_yaw{100.0};
  bool configured{false};

  double command_timeout_s{0.2};
  std::chrono::steady_clock::time_point last_command{};
  double target_vx{0.0};
  double target_vy{0.0};
  double target_wz{0.0};
  bool reported_nonfinite_command{false};
  std::mutex command_mutex;
  ignition::transport::Node node;
};

/// 平面速度的限幅 P 力控。
///
/// 与 VelocityControl 的接口和坐标语义相同，但不写刚体速度。控制器读取物理求解后的
/// chassis 实际速度，计算局部系力/力矩后用 AddWorldWrench 施加；接触反力因此能与驱动力
/// 在同一个物理求解中平衡，IMU 不会看到“先赋速、后拉回”的数值脉冲。
class PlanarForceControl :
  public ignition::gazebo::System,
  public ignition::gazebo::ISystemConfigure,
  public ignition::gazebo::ISystemPreUpdate
{
public:
  PlanarForceControl()
  : data_(std::make_unique<PlanarForceControlPrivate>())
  {
  }

  void Configure(
    const ignition::gazebo::Entity & entity,
    const std::shared_ptr<const sdf::Element> & sdf,
    ignition::gazebo::EntityComponentManager & ecm,
    ignition::gazebo::EventManager &) override
  {
    data_->model = ignition::gazebo::Model(entity);
    if (!data_->model.Valid(ecm)) {
      ignerr << "PlanarForceControl 必须挂在 model entity 上。" << std::endl;
      return;
    }

    if (sdf->HasElement("chassis_link")) {
      data_->chassis_link_name = sdf->Get<std::string>("chassis_link");
    }
    data_->chassis =
      ignition::gazebo::Link(data_->model.LinkByName(ecm, data_->chassis_link_name));
    if (!data_->chassis.Valid(ecm)) {
      ignerr << "PlanarForceControl 找不到 chassis link ["
             << data_->chassis_link_name << "]。" << std::endl;
      return;
    }

    if (sdf->HasElement("topic")) {
      data_->topic = sdf->Get<std::string>("topic");
    }
    if (data_->topic.empty()) {
      ignerr << "PlanarForceControl 的 <topic> 不能为空。" << std::endl;
      return;
    }
    if (sdf->HasElement("kp_x")) {
      data_->kp_x = sdf->Get<double>("kp_x");
    }
    if (sdf->HasElement("kp_y")) {
      data_->kp_y = sdf->Get<double>("kp_y");
    }
    if (sdf->HasElement("kp_yaw")) {
      data_->kp_yaw = sdf->Get<double>("kp_yaw");
    }
    if (sdf->HasElement("max_force_x")) {
      data_->max_force_x = sdf->Get<double>("max_force_x");
    }
    if (sdf->HasElement("max_force_y")) {
      data_->max_force_y = sdf->Get<double>("max_force_y");
    }
    if (sdf->HasElement("max_torque_yaw")) {
      data_->max_torque_yaw = sdf->Get<double>("max_torque_yaw");
    }

    if (sdf->HasElement("command_timeout_s")) {
      data_->command_timeout_s = sdf->Get<double>("command_timeout_s");
    }

    const bool valid =
      std::isfinite(data_->command_timeout_s) && data_->command_timeout_s > 0.0 &&
      std::isfinite(data_->kp_x) && data_->kp_x > 0.0 &&
      std::isfinite(data_->kp_y) && data_->kp_y > 0.0 &&
      std::isfinite(data_->kp_yaw) && data_->kp_yaw > 0.0 &&
      std::isfinite(data_->max_force_x) && data_->max_force_x > 0.0 &&
      std::isfinite(data_->max_force_y) && data_->max_force_y > 0.0 &&
      std::isfinite(data_->max_torque_yaw) && data_->max_torque_yaw > 0.0;
    if (!valid) {
      ignerr << "PlanarForceControl 的增益和限幅必须是有限正数。" << std::endl;
      return;
    }

    data_->chassis.EnableVelocityChecks(ecm);
    if (!data_->node.Subscribe(
        data_->topic, &PlanarForceControlPrivate::OnCommand, data_.get()))
    {
      ignerr << "PlanarForceControl 无法订阅 [" << data_->topic << "]。" << std::endl;
      return;
    }
    data_->configured = true;
    ignmsg << "PlanarForceControl subscribing on [" << data_->topic << "]"
           << "; limits force=(" << data_->max_force_x << ", " << data_->max_force_y
           << ") N, torque_z=" << data_->max_torque_yaw << " Nm" << std::endl;
  }

  void PreUpdate(
    const ignition::gazebo::UpdateInfo & info,
    ignition::gazebo::EntityComponentManager & ecm) override
  {
    if (!data_->configured || info.paused) {
      return;
    }

    const auto pose = data_->chassis.WorldPose(ecm);
    const auto linear_world = data_->chassis.WorldLinearVelocity(ecm);
    const auto angular_world = data_->chassis.WorldAngularVelocity(ecm);
    if (!pose || !linear_world || !angular_world) {
      return;
    }

    double target_vx;
    double target_vy;
    double target_wz;
    {
      std::lock_guard<std::mutex> lock(data_->command_mutex);
      const double age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - data_->last_command).count();
      if (age > data_->command_timeout_s || age < 0.0) {
        data_->target_vx = data_->target_vy = data_->target_wz = 0.0;
      }
      target_vx = data_->target_vx;
      target_vy = data_->target_vy;
      target_wz = data_->target_wz;
    }

    const auto world_to_chassis = pose->Rot().Inverse();
    const auto linear_chassis = world_to_chassis.RotateVector(*linear_world);
    const auto angular_chassis = world_to_chassis.RotateVector(*angular_world);

    const ignition::math::Vector3d force_chassis(
      clamp(data_->kp_x * (target_vx - linear_chassis.X()), data_->max_force_x),
      clamp(data_->kp_y * (target_vy - linear_chassis.Y()), data_->max_force_y),
      0.0);
    const ignition::math::Vector3d torque_chassis(
      0.0,
      0.0,
      clamp(
        data_->kp_yaw * (target_wz - angular_chassis.Z()),
        data_->max_torque_yaw));

    data_->chassis.AddWorldWrench(
      ecm,
      pose->Rot().RotateVector(force_chassis),
      pose->Rot().RotateVector(torque_chassis));
  }

private:
  std::unique_ptr<PlanarForceControlPrivate> data_;
};

}  // namespace sentry_simulation

IGNITION_ADD_PLUGIN(
  sentry_simulation::PlanarForceControl,
  ignition::gazebo::System,
  sentry_simulation::PlanarForceControl::ISystemConfigure,
  sentry_simulation::PlanarForceControl::ISystemPreUpdate)

IGNITION_ADD_PLUGIN_ALIAS(
  sentry_simulation::PlanarForceControl,
  "sentry_simulation::PlanarForceControl")
