#!/usr/bin/env python3
"""把 Ignition gpu_lidar 的点云补成 Point-LIO 可解析的 Velodyne 布局。

为什么需要这一层：

  * Ignition 的 gpu_lidar 发出的 PointCloud2 字段是 x/y/z/intensity/ring，**没有
    per-point `time` 字段**。Point-LIO 的 VELO16 分支用 `pcl::fromROSMsg` 转成
    `velodyne_ros::Point`，而那个结构体要求 (x, y, z, intensity, time, ring)。
    字段缺失时 PCL 静默填 0，`given_offset_time` 被判为 false，Point-LIO 会退化到
    "按 yaw 反推每点时间"的路径——那条路径假设机械式旋转扫描，与 Mid360 的实际
    扫描图样无关，在仿真里会给出错误的去畸变。

  * 上游 pb2025 用 `ign_sim_pointcloud_tool` 做同一件事（把 Ignition 点云重排成
    Velodyne 格式）。本仓不复用它：那个包按固定 n_scan/horizon_scan 网格重排并依赖
    上游 workspace，而我们只需要补一个 time 字段，直接在本包里做更少耦合。

  * 同时过滤 inf/nan：Ignition 对无回波方向填 ±inf，Point-LIO 的下采样不做有限性
    检查，inf 会污染 ivox 体素索引。

本节点只补字段和过滤，不改点的坐标、frame 或消息时间戳。注意 Point-LIO 会把
header.stamp 加上最大逐点 time 当作该帧末端时刻；Ignition gpu_lidar 的原始 header 是
接近当前的离散快照，而不是 100 ms 扫描开始。因此默认只写入 1 us 的正时间跨度以选择
given_offset_time 路径，不能把它解释为 Mid360 的真实扫描模型。
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


DEFAULT_POINT_TIME_SPAN_S = 0.000001


def validate_point_time_span_s(value: object) -> float:
    """验证仿真伪逐点时间的总跨度，不能让 Point-LIO 静默退回 yaw 推断路径。"""
    try:
        span_s = float(value)
    except (TypeError, ValueError) as error:
        raise ValueError(f"point_time_span_s 必须是有限正数，实际为 {value!r}") from error
    if not math.isfinite(span_s) or span_s <= 0.0:
        raise ValueError(f"point_time_span_s 必须是有限正数，实际为 {span_s!r}")
    return span_s


class SimCloudAdapter(Node):
    """Ignition gpu_lidar PointCloud2 -> Velodyne 布局 PointCloud2。"""

    def __init__(self) -> None:
        super().__init__("sim_cloud_adapter")

        self._input_topic = self.declare_parameter(
            "input_topic", "/livox/lidar/pointcloud_raw"
        ).value
        self._output_topic = self.declare_parameter(
            "output_topic", "/livox/lidar/pointcloud"
        ).value
        # Ignition gpu_lidar 不提供逐点采样时刻。这个参数是人为写入 Point-LIO VELO16
        # 布局的时间跨度，不等于真实 Mid360 扫描模型；它必须正，保证末点 time > 0，
        # 让 Point-LIO 走 given_offset_time=true 而非错误的机械雷达 yaw 推断分支。
        self._point_time_span_s = validate_point_time_span_s(
            self.declare_parameter("point_time_span_s", DEFAULT_POINT_TIME_SPAN_S).value
        )
        self._output_frame = self.declare_parameter("output_frame", "").value

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(PointCloud2, self._output_topic, qos)
        self._sub = self.create_subscription(
            PointCloud2, self._input_topic, self._on_cloud, qos
        )

        self.get_logger().info(
            f"sim_cloud_adapter: {self._input_topic} -> {self._output_topic} "
            f"(point_time_span_s={self._point_time_span_s}s), adding per-point `time` field"
        )

    def _on_cloud(self, msg: PointCloud2) -> None:
        offsets = {field.name: field.offset for field in msg.fields}
        for required in ("x", "y", "z"):
            if required not in offsets:
                self.get_logger().error(
                    f"input cloud lacks `{required}` field; fields="
                    f"{[f.name for f in msg.fields]}"
                )
                return

        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.point_step == 0 or raw.size == 0:
            return
        count = raw.size // msg.point_step
        rows = raw[: count * msg.point_step].reshape(count, msg.point_step)

        def read_f32(offset: int) -> np.ndarray:
            return rows[:, offset : offset + 4].copy().view(np.float32).reshape(-1)

        xyz = np.stack(
            [read_f32(offsets["x"]), read_f32(offsets["y"]), read_f32(offsets["z"])],
            axis=1,
        )
        intensity = (
            read_f32(offsets["intensity"])
            if "intensity" in offsets
            else np.zeros(count, dtype=np.float32)
        )
        if "ring" in offsets:
            ring = (
                rows[:, offsets["ring"] : offsets["ring"] + 2]
                .copy()
                .view(np.uint16)
                .reshape(-1)
            )
        else:
            ring = np.zeros(count, dtype=np.uint16)

        finite = np.isfinite(xyz).all(axis=1)
        # 距离为 0 的点是"无回波"占位，保留会在原点堆出一团假障碍。
        nonzero = np.linalg.norm(xyz, axis=1) > 1e-6
        keep = finite & nonzero
        if not keep.any():
            return

        xyz = xyz[keep]
        intensity = intensity[keep]
        ring = ring[keep]
        kept = xyz.shape[0]

        # time 单位是秒，与 velodyne_ros::Point 的约定一致（Point-LIO 内部再换算）。
        # 按索引均匀铺开：这里只建模“有单调时间字段”，不声称复现 Mid360 的扫描图样。
        times = np.linspace(
            0.0, self._point_time_span_s, num=kept, endpoint=False, dtype=np.float32
        )

        out_dtype = np.dtype(
            {
                "names": ["x", "y", "z", "intensity", "time", "ring"],
                "formats": ["<f4", "<f4", "<f4", "<f4", "<f4", "<u2"],
                "offsets": [0, 4, 8, 12, 16, 20],
                "itemsize": 24,
            }
        )
        structured = np.zeros(kept, dtype=out_dtype)
        structured["x"] = xyz[:, 0]
        structured["y"] = xyz[:, 1]
        structured["z"] = xyz[:, 2]
        structured["intensity"] = intensity
        structured["time"] = times
        structured["ring"] = ring

        out = PointCloud2()
        out.header = msg.header
        if self._output_frame:
            out.header.frame_id = self._output_frame
        out.height = 1
        out.width = kept
        out.is_dense = True
        out.is_bigendian = False
        out.point_step = out_dtype.itemsize
        out.row_step = out.point_step * kept
        out.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="time", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
        ]
        out.data = structured.tobytes()
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimCloudAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
