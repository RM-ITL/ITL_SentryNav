// 只读 TF 来源采样。Humble 的 rclpy 不提供 publisher_gid，使用 rclcpp 的正式接口取证。
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <stdexcept>

#include "nlohmann/json.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace
{
volatile std::sig_atomic_t stop_requested = 0;
void stop_probe(int) {stop_requested = 1;}
}

class TfOwnershipProbe final : public rclcpp::Node
{
public:
  TfOwnershipProbe() : Node("sentry_tf_ownership_probe")
  {
    dynamic_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", rclcpp::QoS(100).reliable(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        observe(*msg, info, false);
      });
    static_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(100).reliable().transient_local(),
      [this](tf2_msgs::msg::TFMessage::ConstSharedPtr msg, const rclcpp::MessageInfo & info) {
        observe(*msg, info, true);
      });
  }

  nlohmann::json snapshot() const
  {
    nlohmann::json result = nlohmann::json::object();
    const double sample_time = now().seconds();
    for (const auto & entry : edges_) {
      auto value = entry.second.latest;
      value["来源数"] = entry.second.owners.size();
      value["来源GUID"] = entry.second.owners;
      value["来源可辨识"] = entry.second.known;
      // 在仍然接收 TF 的采样终点判断年龄，不把进程清理耗时算成 TF 延迟。
      value["采样ROS时间秒"] = sample_time;
      value["年龄"] = sample_time - value["来源时间秒"].get<double>();
      result[entry.first] = value;
    }
    return result;
  }

private:
  struct Edge
  {
    nlohmann::json latest;
    std::set<std::string> owners;
    bool known{true};
  };

  void observe(
    const tf2_msgs::msg::TFMessage & message, const rclcpp::MessageInfo & info, bool is_static)
  {
    std::ostringstream gid;
    bool known = false;
    for (const auto byte : info.get_rmw_message_info().publisher_gid.data) {
      gid << std::hex << std::setw(2) << std::setfill('0') << static_cast<unsigned>(byte);
      known = known || byte != 0;
    }
    for (const auto & transform : message.transforms) {
      auto & edge = edges_[transform.header.frame_id + "->" + transform.child_frame_id];
      edge.owners.insert(gid.str());
      edge.known = edge.known && known;
      const auto & p = transform.transform.translation;
      const auto & q = transform.transform.rotation;
      const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
      const bool valid = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        std::isfinite(norm) && norm >= 0.9 && norm <= 1.1 &&
        transform.header.stamp.sec >= 0 && transform.header.stamp.nanosec < 1000000000U;
      edge.latest = {
        {"静态", is_static}, {"合法", valid},
        {"来源时间秒", transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9},
        {"平移", {p.x, p.y, p.z}}, {"旋转", {q.x, q.y, q.z, q.w}}};
    }
  }

  std::map<std::string, Edge> edges_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr dynamic_, static_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, stop_probe);
  std::signal(SIGTERM, stop_probe);
  try {
    const auto arguments = rclcpp::remove_ros_arguments(argc, argv);
    if (arguments.size() != 3) {
      throw std::invalid_argument("用法：tf_ownership_probe <输出JSON> <最长采样秒数>");
    }
    const double seconds = std::stod(arguments[2]);
    if (!std::isfinite(seconds) || seconds <= 0.0) {
      throw std::invalid_argument("采样时长必须为有限正数");
    }
    auto node = std::make_shared<TfOwnershipProbe>();
    const auto end = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    rclcpp::WallRate rate(100.0);
    while (rclcpp::ok() && !stop_requested && std::chrono::steady_clock::now() < end) {
      rclcpp::spin_some(node);
      rate.sleep();
    }
    std::ofstream output(arguments[1]);
    output << node->snapshot().dump(2) << '\n';
    output.close();
    if (!output) {
      throw std::runtime_error("TF 来源证据写入失败");
    }
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 0;
  } catch (const std::exception & error) {
    std::cerr << "TF 来源采样失败：" << error.what() << '\n';
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
