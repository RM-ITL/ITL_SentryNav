"""取证录制的只读实时探针：验证发布者、类型、真实消息和测量时间推进。"""

import time

from check_bag_contents import RAW_TYPES


class RawInputProbe:
    """不使用话题存在性代替数据；不发布传感器或控制消息。"""

    def __init__(self, use_sim_time=False):
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.parameter import Parameter
        from livox_ros_driver2.msg import CustomMsg
        from sensor_msgs.msg import Imu, PointCloud2

        self.rclpy = rclpy
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('real_evidence_probe', parameter_overrides=[
            Parameter('use_sim_time', value=use_sim_time)])
        self.samples = {name: {'数量': 0, '推进次数': 0, '回退次数': 0,
                               '非法时间次数': 0, '最后测量戳': 0, '最后接收': 0.0}
                        for name in RAW_TYPES}
        classes = (CustomMsg, PointCloud2, Imu, Imu)
        self.subscriptions = []
        for name, kind in zip(RAW_TYPES, classes):
            def callback_for(topic):
                return lambda message: self.observe(topic, message)
            self.subscriptions.append(self.node.create_subscription(
                kind, name, callback_for(name), qos_profile_sensor_data))

    def observe(self, topic, message):
        sample = self.samples[topic]
        stamp = message.header.stamp
        current = stamp.sec * 1_000_000_000 + stamp.nanosec
        if stamp.sec < 0 or stamp.nanosec >= 1_000_000_000 or current <= 0:
            sample['非法时间次数'] += 1
            return
        previous = sample['最后测量戳']
        sample['推进次数'] += int(previous > 0 and current > previous)
        sample['回退次数'] += int(previous > 0 and current < previous)
        sample['数量'] += 1
        sample['最后测量戳'] = current
        sample['最后接收'] = time.monotonic()

    def spin_once(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.02)

    def snapshot(self):
        now = time.monotonic()
        ros_now = self.node.get_clock().now().nanoseconds
        rows = {}
        for name, expected in RAW_TYPES.items():
            data = dict(self.samples[name])
            publishers = self.node.get_publishers_info_by_topic(name)
            data['发布者数'] = len(publishers)
            data['发布类型'] = sorted(set(info.topic_type for info in publishers))
            age = (ros_now-data['最后测量戳']) * 1e-9
            data['测量年龄'] = age
            data['接收年龄'] = now-data.pop('最后接收')
            data['就绪'] = (len(publishers) > 0 and data['发布类型'] == [expected] and
                            data['数量'] >= 3 and data['推进次数'] >= 2 and
                            data['回退次数'] == 0 and data['非法时间次数'] == 0 and
                            -0.05 <= age <= 0.7 and data['接收年龄'] <= 0.7)
            rows[name] = data
        return {'就绪': all(row['就绪'] for row in rows.values()), '话题': rows}

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()
