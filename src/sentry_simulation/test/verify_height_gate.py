#!/usr/bin/env python3
"""高度门运行时判据：在仿真里断言障碍点真的穿过了 costmap 的高度门。

这不是 pytest 用例，而是需要仿真+定位+terrain 链已在运行的**运行时**检查脚本
（放在 test/ 下是为了跟随包一起安装）。用法：

    # 终端 1
    ros2 launch sentry_simulation gazebo.launch.py
    # 终端 2
    ros2 launch sentry_sensor_pipeline mid360_pipeline.launch.py use_sim_time:=true
    # 终端 3
    ros2 launch sentry_localization localization.launch.py use_sim_time:=true \
        localization_mode:=lio_only \
        point_lio_cfg:=<share>/sentry_localization/config/point_lio_mid360_simulation.yaml
    # 终端 4
    ros2 launch sisyphus_nav sisyphus_bringup.launch.py use_sim_time:=true \
        start_terrain_obstacles:=true start_localization:=false use_rviz:=false
    # 终端 5
    ros2 run sentry_simulation verify_height_gate

为什么需要运行时判据：高度门错位时，**每个节点都在跑、话题都有、路径照样规划出来**。
频率级与存在性级的检查全部通过。只有"障碍点的绝对 z 是否落在 [min, max] 窗口内"
这一条能抓到它。历史实测（worlds/height_gate_test.sdf，Ignition Fortress）：

    loam_interface 前缀 = 单位变换（错）: terrain 点 z ∈ [-0.553, -0.186]，窗内 0 点
    loam_interface 前缀 = 落地平移（对）: terrain 点 z ∈ [-0.079,  0.699]，窗内 38.2%

退出码 0 表示全部判据通过，非 0 表示有判据失败并打印原因。
"""

import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

# 与 nav2_params_terrain*.yaml 的 intensity_voxel_layer 保持一致。
MIN_OBSTACLE_HEIGHT = 0.0
MAX_OBSTACLE_HEIGHT = 2.0
MIN_OBSTACLE_INTENSITY = 0.1

# 地面在 odom 中应落在 0 附近。容差覆盖 Point-LIO 初始化误差与仿真地面厚度。
GROUND_Z_TOLERANCE = 0.15

# 窗内点占比下限。height_gate_test 世界里实测 38%，取 5% 作为"明显非空"的门槛，
# 避免把判据绑死在具体世界的几何上。
MIN_FRACTION_IN_WINDOW = 0.05

TIMEOUT_S = 40.0


def _read_xyzi(msg: PointCloud2) -> np.ndarray:
    offsets = {field.name: field.offset for field in msg.fields}
    for required in ("x", "y", "z", "intensity"):
        if required not in offsets:
            raise RuntimeError(f"cloud lacks `{required}`: {[f.name for f in msg.fields]}")
    dtype = np.dtype(
        {
            "names": ["x", "y", "z", "intensity"],
            "formats": ["<f4"] * 4,
            "offsets": [offsets["x"], offsets["y"], offsets["z"], offsets["intensity"]],
            "itemsize": msg.point_step,
        }
    )
    array = np.frombuffer(msg.data, dtype=dtype)
    finite = (
        np.isfinite(array["x"])
        & np.isfinite(array["y"])
        & np.isfinite(array["z"])
        & np.isfinite(array["intensity"])
    )
    return array[finite]


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("verify_height_gate")
    samples: dict = {}

    def on_terrain(msg: PointCloud2) -> None:
        if "terrain" in samples:
            return
        data = _read_xyzi(msg)
        if data.size == 0:
            return
        samples["terrain"] = {"frame": msg.header.frame_id, "data": data}

    node.create_subscription(
        PointCloud2, "/terrain_map", on_terrain, qos_profile_sensor_data
    )

    deadline = time.time() + TIMEOUT_S
    while "terrain" not in samples and time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)

    node.destroy_node()
    rclpy.shutdown()

    if "terrain" not in samples:
        print(f"FAIL: {TIMEOUT_S:.0f}s 内没收到 /terrain_map 上的有效点云")
        return 2

    sample = samples["terrain"]
    z = sample["data"]["z"]
    intensity = sample["data"]["intensity"]
    total = int(z.size)

    in_window = (z >= MIN_OBSTACLE_HEIGHT) & (z <= MAX_OBSTACLE_HEIGHT)
    count_in_window = int(in_window.sum())
    fraction = count_in_window / total

    ground_z = float(np.percentile(z, 5))
    passes_intensity = int(((intensity >= MIN_OBSTACLE_INTENSITY) & in_window).sum())

    print(f"frame            = {sample['frame']}")
    print(f"points           = {total}")
    print(f"z range          = [{z.min():.3f}, {z.max():.3f}]")
    print(f"ground z (p05)   = {ground_z:.3f}")
    print(
        f"in z window      = {count_in_window} / {total} "
        f"({100 * fraction:.1f}%)  window=[{MIN_OBSTACLE_HEIGHT}, {MAX_OBSTACLE_HEIGHT}]"
    )
    print(f"also passes intensity >= {MIN_OBSTACLE_INTENSITY} = {passes_intensity}")

    failures = []

    # 判据 1：地面必须在 odom 的 0 附近。若地面落在 -0.5 附近，说明 loam_interface
    # 的落地平移没生效（odom 原点还在 IMU 高度）。
    if abs(ground_z) > GROUND_Z_TOLERANCE:
        failures.append(
            f"地面在 odom 中的 z 是 {ground_z:.3f}，超出 ±{GROUND_Z_TOLERANCE}。"
            " loam_interface 的落地平移可能未生效（odom 原点仍在 IMU 高度）。"
        )

    # 判据 2：必须有相当比例的点落在高度窗内。这是最直接的"障碍看得见"判据。
    if fraction < MIN_FRACTION_IN_WINDOW:
        failures.append(
            f"只有 {100 * fraction:.1f}% 的 terrain 点落在高度窗内，"
            f"低于 {100 * MIN_FRACTION_IN_WINDOW:.0f}%。costmap 障碍层将近乎恒空。"
        )

    # 判据 3：intensity 门也要能过。intensity 是 terrain_analysis 算的离地高度，
    # 全为 0 说明 terrain 没识别出任何高于地面的东西。
    if passes_intensity == 0:
        failures.append(
            "没有任何点同时通过高度门与 intensity 门；"
            "terrain_analysis 未识别出高于地面的障碍。"
        )

    if failures:
        print()
        for item in failures:
            print(f"FAIL: {item}")
        return 1

    print()
    print("PASS: 障碍点穿过了高度门与 intensity 门，costmap 障碍层可见。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
