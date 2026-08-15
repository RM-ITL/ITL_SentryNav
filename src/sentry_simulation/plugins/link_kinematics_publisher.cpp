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

#include <chrono>
#include <memory>
#include <string>

#include <ignition/gazebo/Conversions.hh>
#include <ignition/gazebo/Link.hh>
#include <ignition/gazebo/Model.hh>
#include <ignition/gazebo/System.hh>
#include <ignition/msgs/odometry.pb.h>
#include <ignition/plugin/Register.hh>
#include <ignition/transport/Node.hh>

namespace sentry_simulation
{

/// 发布指定 link 的后求解世界位姿与速度。
///
/// 这个插件刻意不读取 Gazebo IMU system 的加速度结果。verify_imu_consistency
/// 会对相邻两帧后求解速度做差分，独立反算 IMU 原点的真实比力；因此能识别
/// VelocityControl 在同一物理步内“先赋速、后被接触约束拉回”造成的伪加速度。
class LinkKinematicsPublisherPrivate
{
public:
  ignition::gazebo::Model model{ignition::gazebo::kNullEntity};
  ignition::gazebo::Link link{ignition::gazebo::kNullEntity};
  std::string link_name;
  std::string topic{"/sim/imu_link_gt"};
  std::string frame_id{"world"};
  std::string child_frame_id{"mid360_imu"};
  double update_rate_hz{1000.0};
  bool configured{false};
  bool has_next_publish_time{false};
  std::chrono::steady_clock::duration publish_period{0};
  std::chrono::steady_clock::duration next_publish_time{0};
  ignition::transport::Node node;
  ignition::transport::Node::Publisher publisher;
};

class LinkKinematicsPublisher :
  public ignition::gazebo::System,
  public ignition::gazebo::ISystemConfigure,
  public ignition::gazebo::ISystemPostUpdate
{
public:
  LinkKinematicsPublisher()
  : data_(std::make_unique<LinkKinematicsPublisherPrivate>())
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
      ignerr << "LinkKinematicsPublisher 必须挂在 model entity 上。" << std::endl;
      return;
    }
    if (!sdf->HasElement("link_name")) {
      ignerr << "LinkKinematicsPublisher 缺少 <link_name>。" << std::endl;
      return;
    }

    data_->link_name = sdf->Get<std::string>("link_name");
    data_->link = ignition::gazebo::Link(data_->model.LinkByName(ecm, data_->link_name));
    if (!data_->link.Valid(ecm)) {
      ignerr << "LinkKinematicsPublisher 找不到 link [" << data_->link_name << "]。"
             << std::endl;
      return;
    }

    if (sdf->HasElement("topic")) {
      data_->topic = sdf->Get<std::string>("topic");
    }
    if (sdf->HasElement("frame_id")) {
      data_->frame_id = sdf->Get<std::string>("frame_id");
    }
    if (sdf->HasElement("child_frame_id")) {
      data_->child_frame_id = sdf->Get<std::string>("child_frame_id");
    }
    if (sdf->HasElement("update_rate")) {
      data_->update_rate_hz = sdf->Get<double>("update_rate");
    }
    if (!(data_->update_rate_hz > 0.0)) {
      ignerr << "LinkKinematicsPublisher 的 <update_rate> 必须大于 0。" << std::endl;
      return;
    }
    data_->publish_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / data_->update_rate_hz));
    if (data_->publish_period.count() <= 0) {
      ignerr << "LinkKinematicsPublisher 的发布周期低于时钟分辨率。" << std::endl;
      return;
    }

    // WorldLinearVelocity 默认不生成；显式启用后，PostUpdate 读到的是物理求解完成后的
    // link 原点速度。IMU link 本身就是被测点，所以 alpha×r 和 omega×(omega×r)
    // 已包含在这条速度里，不需再从底盘原点近似外推。
    data_->link.EnableVelocityChecks(ecm);
    data_->publisher = data_->node.Advertise<ignition::msgs::Odometry>(data_->topic);
    data_->configured = true;

    ignmsg << "LinkKinematicsPublisher publishing [" << data_->link_name << "] on ["
           << data_->topic << "] at " << data_->update_rate_hz << " Hz" << std::endl;
  }

  void PostUpdate(
    const ignition::gazebo::UpdateInfo & info,
    const ignition::gazebo::EntityComponentManager & ecm) override
  {
    if (!data_->configured || info.paused) {
      return;
    }

    if (
      data_->has_next_publish_time &&
      info.simTime < data_->next_publish_time - data_->publish_period)
    {
      data_->has_next_publish_time = false;
    }
    if (!data_->has_next_publish_time) {
      // 对齐到全局 sim time 栅格，而不是从模型 spawn 时刻起算。IMU sensor 同样按
      // 全局 200 Hz 栅格发布；对齐后动态比较不需要人为猜一个固定时移。
      const auto period_count = data_->publish_period.count();
      const auto sim_count = info.simTime.count();
      const auto next_tick = (sim_count + period_count - 1) / period_count;
      data_->next_publish_time =
        std::chrono::steady_clock::duration(next_tick * period_count);
      data_->has_next_publish_time = true;
    }
    if (info.simTime < data_->next_publish_time) {
      return;
    }

    const auto pose = data_->link.WorldPose(ecm);
    const auto linear_world = data_->link.WorldLinearVelocity(ecm);
    const auto angular_world = data_->link.WorldAngularVelocity(ecm);
    if (!pose || !linear_world || !angular_world) {
      return;
    }

    const auto world_to_link = pose->Rot().Inverse();
    const auto linear_link = world_to_link.RotateVector(*linear_world);
    const auto angular_link = world_to_link.RotateVector(*angular_world);

    ignition::msgs::Odometry msg;
    msg.mutable_pose()->mutable_position()->set_x(pose->Pos().X());
    msg.mutable_pose()->mutable_position()->set_y(pose->Pos().Y());
    msg.mutable_pose()->mutable_position()->set_z(pose->Pos().Z());
    ignition::msgs::Set(msg.mutable_pose()->mutable_orientation(), pose->Rot());
    ignition::msgs::Set(msg.mutable_twist()->mutable_linear(), linear_link);
    ignition::msgs::Set(msg.mutable_twist()->mutable_angular(), angular_link);
    msg.mutable_header()->mutable_stamp()->CopyFrom(
      ignition::gazebo::convert<ignition::msgs::Time>(info.simTime));

    auto * frame = msg.mutable_header()->add_data();
    frame->set_key("frame_id");
    frame->add_value(data_->frame_id);
    auto * child = msg.mutable_header()->add_data();
    child->set_key("child_frame_id");
    child->add_value(data_->child_frame_id);

    data_->publisher.Publish(msg);
    do {
      data_->next_publish_time += data_->publish_period;
    } while (data_->next_publish_time <= info.simTime);
  }

private:
  std::unique_ptr<LinkKinematicsPublisherPrivate> data_;
};

}  // namespace sentry_simulation

IGNITION_ADD_PLUGIN(
  sentry_simulation::LinkKinematicsPublisher,
  ignition::gazebo::System,
  sentry_simulation::LinkKinematicsPublisher::ISystemConfigure,
  sentry_simulation::LinkKinematicsPublisher::ISystemPostUpdate)

IGNITION_ADD_PLUGIN_ALIAS(
  sentry_simulation::LinkKinematicsPublisher,
  "sentry_simulation::LinkKinematicsPublisher")
