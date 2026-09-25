#!/usr/bin/env python3
"""保留有效期的建图投影（A 批 task-2026-09-14-near-cloud-software.md §3 A2）。

与冻结的 pointcloud_to_laserscan 的区别：
- 输入 terrain_map_ext 必须携带 t_sec/t_nsec 到期字段（terrain_analysis A 批输出）；
  缺字段整帧拒绝，不静默退回只看帧戳。
- 与 terrain_map_ext_status 同帧配对后携带地面状态；截止时间取参与返回与
  地面/覆盖证据的最小值，输出 ExpiringLaserScan 封装。
- TF 等待返回后、实际选射线及发布前用当前时钟重查有效期；
  strict_validity=true 时过期/地面不可用整帧保守拒绝，被丢弃的返回不转换为
  +inf/最大量程清空射线。
- strict_validity=false（shadow）只发布元数据不拒绝，供运维观察。

几何行为与 pointcloud_to_laserscan 对齐：intensity 门（离地高度）、目标系 z 窗口、
逐 bin 取最近返回、空 bin 为 +inf（use_inf）或 range_max + inf_epsilon。
"""

import math
import time
from collections import OrderedDict

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sentry_interfaces.msg import ExpiringLaserScan, TerrainCloudStatus, TerrainConsumerStatus
from tf2_ros import Buffer, TransformListener, TransformException


class MappingProjection(Node):
    def __init__(self):
        super().__init__('mapping_projection')
        self.declare_parameter('target_frame', 'fake_yaw_base')
        self.declare_parameter('transform_tolerance', 0.5)
        self.declare_parameter('min_intensity', 0.05)
        self.declare_parameter('max_intensity', 0.65)
        self.declare_parameter('min_height', -10.0)
        self.declare_parameter('max_height', 10.0)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', math.radians(1.0))
        self.declare_parameter('scan_time', 0.1)
        self.declare_parameter('range_min', 0.4)
        self.declare_parameter('range_max', 6.0)
        self.declare_parameter('use_inf', True)
        self.declare_parameter('inf_epsilon', 1.0)
        self.declare_parameter('strict_validity', False)
        self.declare_parameter('source_timeout', 0.3)
        self.declare_parameter('pending_limit', 32)
        p = lambda name: self.get_parameter(name).value
        self.target_frame = p('target_frame')
        self.transform_tolerance = float(p('transform_tolerance'))
        self.min_intensity = float(p('min_intensity'))
        self.max_intensity = float(p('max_intensity'))
        self.min_height = float(p('min_height'))
        self.max_height = float(p('max_height'))
        self.angle_min = float(p('angle_min'))
        self.angle_max = float(p('angle_max'))
        self.angle_increment = float(p('angle_increment'))
        self.scan_time = float(p('scan_time'))
        self.range_min = float(p('range_min'))
        self.range_max = float(p('range_max'))
        self.use_inf = bool(p('use_inf'))
        self.inf_epsilon = float(p('inf_epsilon'))
        self.strict_validity = bool(p('strict_validity'))
        self.source_timeout = float(p('source_timeout'))
        self.pending_limit = int(p('pending_limit'))
        if (not math.isfinite(self.source_timeout) or self.source_timeout <= 0 or
                not math.isfinite(self.transform_tolerance) or self.transform_tolerance <= 0 or
                self.pending_limit < 1):
            raise ValueError('source/TF timeout 和 pending_limit 必须为正')
        if self.angle_increment <= 0 or self.angle_max <= self.angle_min:
            raise ValueError('angle_increment 必须为正且 angle_max > angle_min')
        if self.range_min < 0 or self.range_max <= self.range_min:
            raise ValueError('range_max 必须大于 range_min（>=0）')

        self.bin_count = int(round((self.angle_max - self.angle_min) / self.angle_increment))
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.status = None
        self.statuses = OrderedDict()
        self.pending = OrderedDict()
        self.generation = None
        self.last_output_stamp = 0
        self.last_now = 0
        self.status_sub = self.create_subscription(
            TerrainCloudStatus, 'cloud_status_in', self._on_status, 10)
        self.cloud_sub = self.create_subscription(
            PointCloud2, 'cloud_in', self._on_cloud, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            ExpiringLaserScan, 'scan_expiring_out', qos_profile_sensor_data)
        self.consumer_pub = self.create_publisher(
            TerrainConsumerStatus, 'consumer_status', 10)
        self.timer = self.create_timer(0.01, self._drain)

    def _on_status(self, msg):
        if (msg.source != 'terrain_analysis_ext' or msg.header.frame_id != 'odom' or
                msg.header.stamp != msg.watermark):
            return
        if self.generation is not None and msg.reset_generation < self.generation:
            return
        if self.generation is not None and msg.reset_generation > self.generation:
            self.pending.clear()
            self.statuses.clear()
            self.last_output_stamp = 0
        self.generation = msg.reset_generation
        stamp = self._stamp_ns(msg.header.stamp)
        if stamp in self.statuses and msg.ground_valid and msg.output_valid and not msg.degraded:
            return  # Duplicate healthy cannot extend or rehabilitate evidence.
        self.statuses[stamp] = msg
        while len(self.statuses) > self.pending_limit:
            self.statuses.popitem(last=False)

    def _on_cloud(self, cloud):
        stamp = self._stamp_ns(cloud.header.stamp)
        if stamp <= self.last_output_stamp or stamp in self.pending:
            return
        self.pending[stamp] = (cloud, time.monotonic())
        while len(self.pending) > self.pending_limit:
            _, (old, _) = self.pending.popitem(last=False)
            self._report(old, False, 'pending_overflow')

    def _drain(self):
        now = self._now_ns()
        if now < self.last_now:
            self.pending.clear()
            self.statuses.clear()
            self.last_output_stamp = 0
        self.last_now = now
        for stamp, (cloud, received) in list(self.pending.items()):
            status = self.statuses.get(stamp)
            timed_out = time.monotonic() - received > self.transform_tolerance
            if status is None and not timed_out:
                continue
            # Poll TF without blocking the executor which receives TF and status.
            ready = self.tf_buffer.can_transform(
                self.target_frame, cloud.header.frame_id, cloud.header.stamp)
            if not ready and not timed_out:
                continue
            del self.pending[stamp]
            self.status = status
            if not ready:
                self._report(cloud, False, 'tf_timeout')
                continue
            self._process_cloud(cloud)

    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    def _parse_cloud(self, cloud):
        """解析带 t_sec/t_nsec 的输出云；返回 (x,y,z,intensity,expiry_ns) 数组。"""
        offsets = {}
        for field in cloud.fields:
            offsets[field.name] = (field.offset, field.datatype)
        expected = ('x', 'y', 'z', 'intensity', 't_sec', 't_nsec')
        types = {
            'x': PointField.FLOAT32, 'y': PointField.FLOAT32,
            'z': PointField.FLOAT32, 'intensity': PointField.FLOAT32,
            't_sec': PointField.INT32, 't_nsec': PointField.UINT32,
        }
        for name in expected:
            entry = offsets.get(name)
            if entry is None or entry[0] + 4 > cloud.point_step or entry[1] != types[name]:
                return None
        if (cloud.point_step < 24 or cloud.is_bigendian or cloud.height != 1 or
                cloud.row_step != cloud.width * cloud.point_step or
                any(f.count != 1 for f in cloud.fields if f.name in expected)):
            return None
        count = cloud.width * cloud.height
        if len(cloud.data) != count * cloud.point_step:
            return None
        dtype = np.dtype({'names': expected, 'formats': ['<f4'] * 4 + ['<i4', '<u4'],
                          'offsets': [offsets[n][0] for n in expected],
                          'itemsize': cloud.point_step})
        records = np.frombuffer(bytes(cloud.data), dtype=dtype, count=count)
        if any(not np.all(np.isfinite(records[n])) for n in expected[:4]):
            return None
        sec = records['t_sec'].astype(np.int64)
        nsec = records['t_nsec'].astype(np.int64)
        if np.any(sec < 0) or np.any(nsec >= 1000000000):
            return None
        expiry = sec * 1000000000 + nsec
        return records['x'], records['y'], records['z'], records['intensity'], expiry

    def _process_cloud(self, cloud):
        if cloud.header.frame_id != 'odom':
            self._throttle('cloud frame %s != odom，拒绝整帧' % cloud.header.frame_id)
            return
        parsed = self._parse_cloud(cloud)
        if parsed is None:
            self._throttle('terrain_map_ext 缺少/错位 t_sec/t_nsec 到期字段；拒绝整帧')
            self._report(cloud, False, 'missing_or_invalid_fields')
            return
        x, y, z, intensity, expiry = parsed
        count = x.size

        # 状态与数据同帧配对。
        stamp_ns = self._stamp_ns(cloud.header.stamp)
        status = self.status
        paired = (status is not None
                  and self._stamp_ns(status.header.stamp) == stamp_ns)
        ground_valid = bool(paired and status.ground_valid and status.output_valid
                            and not status.degraded)
        status_valid_until = self._stamp_ns(status.valid_until) if paired else None

        now_ns = self._now_ns()
        expired_any = bool(count and np.any(expiry <= now_ns))
        diagnostic = 'ok'
        if not paired:
            diagnostic = 'status_unpaired'
        elif not ground_valid:
            diagnostic = 'ground_invalid'
        elif now_ns < stamp_ns or now_ns - stamp_ns > self.source_timeout * 1e9:
            diagnostic = 'source_stale_or_future'
        elif expired_any:
            diagnostic = 'member_expired'
        if self.strict_validity and diagnostic != 'ok':
            self._report(cloud, False, diagnostic)
            self._throttle('严格模式拒绝整帧：%s（不能把过期/无地面支持的返回转成清空射线）'
                           % diagnostic)
            return

        # TF 等待（与 pointcloud_to_laserscan 一致的容差语义）。
        try:
            transform = self.tf_buffer.lookup_transform(
                self.target_frame, cloud.header.frame_id, cloud.header.stamp)
        except TransformException as error:
            self._throttle('TF 不可用：%s' % error)
            return

        # TF 等待返回后重查有效期（计划 §3 A2：等待后、选射线及发布时重查）。
        now_ns = self._now_ns()
        expired_after_tf = bool(count and np.any(expiry <= now_ns))
        if self.strict_validity:
            if expired_after_tf or not paired or not ground_valid:
                self._throttle('TF 等待后严格重查拒绝整帧（expired=%s paired=%s ground=%s）'
                               % (expired_after_tf, paired, ground_valid))
                return

        tr = transform.transform
        # 平移 + 旋转（四元数）作用于点集。
        tx, ty, tz = tr.translation.x, tr.translation.y, tr.translation.z
        qw, qx, qy, qz = tr.rotation.w, tr.rotation.x, tr.rotation.y, tr.rotation.z
        # 旋转矩阵（列主序展开）
        r00 = 1 - 2 * (qy * qy + qz * qz)
        r01 = 2 * (qx * qy - qz * qw)
        r02 = 2 * (qx * qz + qy * qw)
        r10 = 2 * (qx * qy + qz * qw)
        r11 = 1 - 2 * (qx * qx + qz * qz)
        r12 = 2 * (qy * qz - qx * qw)
        r20 = 2 * (qx * qz - qy * qw)
        r21 = 2 * (qy * qz + qx * qw)
        r22 = 1 - 2 * (qx * qx + qy * qy)
        px = r00 * x + r01 * y + r02 * z + tx
        py = r10 * x + r11 * y + r12 * z + ty
        pz = r20 * x + r21 * y + r22 * z + tz

        # 参与判定：intensity（离地高度）门 + 目标系 z 窗口 + 角度窗口。
        participate = (
            (intensity >= self.min_intensity) & (intensity <= self.max_intensity)
            & (pz >= self.min_height) & (pz <= self.max_height))
        angles = np.arctan2(py, px)
        in_window = (
            (angles >= self.angle_min) & (angles < self.angle_max) & participate)
        ranges_pts = np.hypot(px, py)
        in_range = (ranges_pts >= self.range_min) & (ranges_pts <= self.range_max)
        selected = in_window & in_range

        # 空bin默认值
        empty = float('inf') if self.use_inf else self.range_max + self.inf_epsilon
        bins = np.full(self.bin_count, empty, dtype=np.float64)
        if np.any(selected):
            bin_index = np.floor(
                (angles[selected] - self.angle_min) / self.angle_increment).astype(np.int64)
            np.minimum.at(bins, bin_index, ranges_pts[selected])

        scan = LaserScan()
        scan.header.stamp = cloud.header.stamp
        scan.header.frame_id = self.target_frame
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = self.scan_time
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        scan.ranges = bins.tolist()

        # 截止时间 = 参与返回与地面/覆盖证据的最小值。
        valid_until_ns = None
        if np.any(selected):
            valid_until_ns = int(np.min(expiry[selected]))
        if status_valid_until is not None:
            valid_until_ns = (status_valid_until if valid_until_ns is None
                              else min(valid_until_ns, status_valid_until))
        if valid_until_ns is None:
            valid_until_ns = stamp_ns

        # 发布时重查（严格模式）：水位有效不等于稍后消费有效，这里只做最后一致性检查。
        if self.strict_validity and valid_until_ns <= self._now_ns():
            self._report(cloud, False, 'expired_at_publication', valid_until_ns)
            self._throttle('发布时重查发现证据已到期；拒绝整帧')
            return

        message = ExpiringLaserScan()
        message.header.stamp = cloud.header.stamp
        message.header.frame_id = self.target_frame
        message.scan = scan
        message.source = 'mapping_projection'
        message.reset_generation = status.reset_generation if paired else 0
        message.valid_until = self._stamp_msg(valid_until_ns)
        message.ground_valid = ground_valid
        if diagnostic != 'ok':
            message.diagnostic = diagnostic
        elif expired_after_tf:
            message.diagnostic = 'member_expired_after_tf'
        elif not ground_valid:
            message.diagnostic = 'ground_invalid'
        else:
            message.diagnostic = 'ok'
        self.pub.publish(message)
        self.last_output_stamp = stamp_ns
        self._report(cloud, ground_valid, message.diagnostic, valid_until_ns)

    def _report(self, cloud, usable, reason, valid_until_ns=0):
        result = TerrainConsumerStatus()
        result.header = cloud.header
        result.consumer = 'mapping_projection'
        result.reset_generation = self.generation or 0
        result.consumed_at = self.get_clock().now().to_msg()
        result.valid_until = self._stamp_msg(valid_until_ns)
        result.usable = usable
        result.accepted_points = cloud.width if usable else 0
        result.rejected_points = 0 if usable else cloud.width
        result.diagnostic = reason
        self.consumer_pub.publish(result)

    @staticmethod
    def _stamp_ns(stamp):
        return int(stamp.sec) * 1000000000 + int(stamp.nanosec)

    @staticmethod
    def _stamp_msg(ns):
        from builtin_interfaces.msg import Time
        stamp = Time()
        if ns > 0:
            stamp.sec = int(ns // 1000000000)
            stamp.nanosec = int(ns % 1000000000)
        return stamp

    def _throttle(self, text):
        self.get_logger().warning(text, throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = MappingProjection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
