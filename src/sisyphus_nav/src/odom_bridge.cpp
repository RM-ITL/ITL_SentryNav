#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>

class OdomBridge : public rclcpp::Node
{
public:
  OdomBridge()
  : Node("odom_bridge")
  {
    sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "~/input_odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) { callback(msg); });

    pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "~/output_odom", rclcpp::SensorDataQoS());

    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
  }

private:
  void callback(nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    nav_msgs::msg::Odometry out = *msg;
    out.header.frame_id = "odom";
    out.child_frame_id = "fake_yaw_base";
    pub_->publish(out);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg->header.stamp;
    tf.header.frame_id = "odom";
    tf.child_frame_id = "fake_yaw_base";
    tf.transform.translation.x = msg->pose.pose.position.x;
    tf.transform.translation.y = msg->pose.pose.position.y;
    tf.transform.translation.z = msg->pose.pose.position.z;
    tf.transform.rotation = msg->pose.pose.orientation;
    tf_broadcaster_->sendTransform(tf);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomBridge>());
  rclcpp::shutdown();
  return 0;
}
