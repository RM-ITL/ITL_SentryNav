"""A 批 costmap 消费端迟消费反例（task-2026-09-14-near-cloud-software.md §3 A3.3/A3.4）。

用真实 nav2_costmap_2d 节点 + pb_nav2 IntensityVoxelLayer（require_point_expiry:=true）
验证计划中的迟消费算术反例：
- 10.0 发布、10.1 到期、10.2 消费：observation_persistence 把观察留在 ObservationBuffer，
  帧龄 0.2 s 仍满足 expected_update_rate=0.3 s 门，但成员已到期——不得写 254。
  （延迟注入点 1/4：ObservationBuffer 观察缓存驻留。）
- 混合有效/过期成员：同一条观察里只有未过期成员标障，过期成员不得重新标障。
- 正控：新鲜成员正常产生 lethal（254 → OccupancyGrid 值 100）。

注意：不设 ROS_LOCALHOST_ONLY（本机 FastDDS 下会隔断 python↔C++ 发现），
只用独立 DOMAIN_ID 隔离。
"""

import math
import os
import signal
import struct
import subprocess
import time
from pathlib import Path

import pytest

os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_COSTMAP_EXPIRY_TEST_DOMAIN_ID', '208')

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sentry_interfaces.msg import TerrainCloudStatus, TerrainConsumerStatus
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

from ament_index_python.packages import get_package_prefix

REPO = Path(__file__).resolve().parents[2]
TERRAIN_PARAMS = REPO / 'sentry_localization/config/mapping_terrain.yaml'
OUT = Path('/tmp/near_cloud_costmap_expiry_test')

FIELDS = [PointField(name=name, offset=offset, datatype=datatype, count=1)
          for name, offset, datatype in (
              ('x', 0, PointField.FLOAT32), ('y', 4, PointField.FLOAT32),
              ('z', 8, PointField.FLOAT32), ('intensity', 12, PointField.FLOAT32),
              ('t_sec', 16, PointField.INT32), ('t_nsec', 20, PointField.UINT32))]


def make_cloud(stamp, points):
    """points: (x, y, z, intensity, expiry_ns)；stamp 为 builtin Time。"""
    cloud = PointCloud2()
    cloud.header = Header(stamp=stamp, frame_id='odom')
    cloud.height = 1
    cloud.width = len(points)
    cloud.is_dense = True
    cloud.is_bigendian = False
    cloud.point_step = 24
    cloud.row_step = 24 * len(points)
    payload = bytearray()
    for x, y, z, intensity, expiry_ns in points:
        payload += struct.pack('<ffffiI', x, y, z, intensity,
                               int(expiry_ns // 1000000000), int(expiry_ns % 1000000000))
    cloud.data = bytes(payload)
    cloud.fields = FIELDS
    return cloud


def obstacle(x, y, expiry_ns):
    """terrain 语义：intensity=离地高度 0.3 m（0.05..0.65 门内），z=绝对高度。"""
    return (x, y, 0.3, 0.3, expiry_ns)


COSTMAP_PARAMS = """
/**:
  ros__parameters:
    use_sim_time: false
    update_frequency: 10.0
    publish_frequency: 10.0
    always_send_full_costmap: true
    global_frame: odom
    robot_base_frame: fake_yaw_base
    rolling_window: true
    width: 5
    height: 5
    resolution: 0.05
    track_unknown_space: false
    transform_tolerance: 0.3
    plugins: ["obstacle_layer"]
    obstacle_layer:
      plugin: pb_nav2_costmap_2d::IntensityVoxelLayer
      enabled: true
      require_point_expiry: true
      terrain_status_topic: /costmap_expiry_test/terrain_status
      consumer_status_topic: /costmap_expiry_test/consumer_status
      footprint_clearing_enabled: false
      combination_method: 1
      z_voxels: 16
      origin_z: 0.0
      z_resolution: 0.125
      min_obstacle_height: 0.0
      max_obstacle_height: 2.0
      min_obstacle_intensity: 0.05
      max_obstacle_intensity: 0.65
      mark_threshold: 0
      observation_sources: terrain_map
      terrain_map:
        topic: /costmap_expiry_test/terrain_map
        data_type: PointCloud2
        sensor_frame: odom
        expected_update_rate: 0.3
        observation_persistence: 1.0
        max_obstacle_height: 2.0
        min_obstacle_height: 0.0
        obstacle_max_range: 4.5
        obstacle_min_range: 0.2
        raytrace_max_range: 10.0
        raytrace_min_range: 0.0
"""


def lethal_cells(grid):
    """254 → OccupancyGrid 值 100（cost_translation_table）。"""
    return sum(1 for value in grid.data if value >= 99)


def cells_near(grid, x, y, radius=0.3):
    """(x, y) 附近半径内的 lethal 格数。"""
    info = grid.info
    count = 0
    for index, value in enumerate(grid.data):
        if value < 99:
            continue
        cell_x = info.origin.position.x + (index % info.width) * info.resolution
        cell_y = info.origin.position.y + (index // info.width) * info.resolution
        if math.hypot(cell_x - x, cell_y - y) <= radius:
            count += 1
    return count


class CostmapHarness:
    def __init__(self, tmp_path, partial=False):
        OUT.mkdir(parents=True, exist_ok=True)
        self.log = open(OUT / 'costmap.log', 'w')
        params = tmp_path / 'costmap_params.yaml'
        params.write_text(COSTMAP_PARAMS.replace('require_point_expiry: true',
                          'require_point_expiry: true\n      allow_partial_terrain: ' + str(partial).lower()))
        binary = Path(get_package_prefix('nav2_costmap_2d')) / \
            'lib/nav2_costmap_2d/nav2_costmap_2d'
        # nav2_costmap_2d 可执行不接受 __ns remap（实证：节点固定 /costmap/costmap）；
        # 输入话题用参数里的绝对名隔离，domain 独立防串扰。
        self.process = subprocess.Popen(
            [str(binary), '--ros-args', '--params-file', str(params)],
            stdout=self.log, stderr=self.log, start_new_session=True)
        rclpy.init()
        self.node = rclpy.create_node('costmap_expiry_test_harness')
        self.grids = []
        self.consumer_statuses = []
        latched = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(
            OccupancyGrid, '/costmap/costmap', self.grids.append, latched)
        self.cloud_pub = self.node.create_publisher(
            PointCloud2, '/costmap_expiry_test/terrain_map', 10)
        self.status_pub = self.node.create_publisher(
            TerrainCloudStatus, '/costmap_expiry_test/terrain_status', 10)
        self.node.create_subscription(
            TerrainConsumerStatus, '/costmap_expiry_test/consumer_status',
            self.consumer_statuses.append, 10)
        broadcaster = StaticTransformBroadcaster(self.node)
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'fake_yaw_base'
        transform.transform.rotation.w = 1.0
        broadcaster.sendTransform(transform)
        self.spin(1.0)
        # lifecycle: configure + activate。
        client = self.node.create_client(
            ChangeState, '/costmap/costmap/change_state')
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline and not client.service_is_ready():
            self.spin(0.1)
        assert client.service_is_ready(), 'costmap lifecycle 服务不可用'
        for state_id in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = state_id
            future = client.call_async(request)
            deadline = time.monotonic() + 8.0
            while time.monotonic() < deadline and not future.done():
                self.spin(0.05)
            assert future.done() and future.result().success, 'costmap 未能激活'
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline and (
                self.cloud_pub.get_subscription_count() < 1 or
                self.status_pub.get_subscription_count() < 1):
            self.spin(0.05)
        assert self.cloud_pub.get_subscription_count() >= 1, 'costmap 点云订阅未发现'
        assert self.status_pub.get_subscription_count() >= 1, 'costmap 状态订阅未发现'
        # 图发现先于底层 reader 完全就绪；首条证据只发布一次，故再留出握手窗口。
        self.spin(0.5)

    def spin(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_for_grid(self, predicate, timeout=1.0):
        begin = len(self.grids)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            for grid in self.grids[begin:]:
                if predicate(grid):
                    return grid
        return None

    def now_ns(self):
        return self.node.get_clock().now().nanoseconds

    def stamp(self):
        return self.node.get_clock().now().to_msg()

    def publish(self, cloud, paired=True):
        if paired:
            status = TerrainCloudStatus()
            status.header = cloud.header
            status.watermark = cloud.header.stamp
            status.source = 'terrain_analysis'
            status.ground_valid = status.output_valid = True
            status.valid_until = self.node.get_clock().now().to_msg()
            status.valid_until.sec += 30
            if cloud.width and len(cloud.fields) >= 6:
                expiries = [sec * 10**9 + nsec for _, _, _, _, sec, nsec in
                            struct.iter_unpack('<ffffiI', bytes(cloud.data))]
                expiry = min(expiries)
                status.valid_until.sec = expiry // 10**9
                status.valid_until.nanosec = expiry % 10**9
            self.status_pub.publish(status)
        self.cloud_pub.publish(cloud)

    def close(self):
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=5)
        self.node.destroy_node()
        rclpy.shutdown()
        self.log.close()


def test_partial_terrain_blocks_all_unknown_cells_and_expiry_revokes_permission(tmp_path):
    harness = CostmapHarness(tmp_path, partial=True)
    try:
        now = harness.now_ns()
        cloud = make_cloud(harness.stamp(), [obstacle(-1., 0., now+10**9)])
        status = TerrainCloudStatus()
        status.header = cloud.header
        status.watermark = cloud.header.stamp
        status.source = 'terrain_analysis'
        status.output_valid = status.partial_output = True
        status.ground_valid = False
        status.unknown_bounds = [1.0, -.2, 1.4, .2]
        expiry = now+250000000
        status.valid_until.sec, status.valid_until.nanosec = divmod(expiry,10**9)
        harness.status_pub.publish(status)
        harness.cloud_pub.publish(cloud)
        grid = harness.wait_for_grid(lambda g: cells_near(g, -1., 0.)>0 and cells_near(g, 1.2, 0.)>0)
        assert grid is not None
        # Entire rectangle, including boundaries, must be blocked.
        for y in (-.175,-.075,.025,.125):
            for x in (1.025,1.125,1.225,1.325):
                ix=int((x-grid.info.origin.position.x)/grid.info.resolution)
                iy=int((y-grid.info.origin.position.y)/grid.info.resolution)
                assert grid.data[iy*grid.info.width+ix] == 100
        assert any(s.usable and s.diagnostic=='ok_unknown_regions_blocked' for s in harness.consumer_statuses)
        harness.spin(.3)
        assert not harness.consumer_statuses[-1].usable
        assert harness.consumer_statuses[-1].consumed_at.sec*10**9 + \
            harness.consumer_statuses[-1].consumed_at.nanosec >= expiry
        # A malformed mask cannot authorize even otherwise live known points.
        cloud = make_cloud(harness.stamp(), [obstacle(-1., 0., harness.now_ns()+10**9)])
        status.header=cloud.header;status.watermark=cloud.header.stamp
        status.unknown_bounds=[1.,0.,float('nan'),.2]
        status.valid_until.sec+=2
        harness.status_pub.publish(status);harness.cloud_pub.publish(cloud)
        harness.spin(.2)
        assert not harness.consumer_statuses[-1].usable
    finally:
        harness.close()


def test_partial_terrain_is_rejected_by_default_consumer(tmp_path):
    harness = CostmapHarness(tmp_path)
    try:
        cloud=make_cloud(harness.stamp(),[obstacle(1.,0.,harness.now_ns()+10**9)])
        status=TerrainCloudStatus()
        status.header=cloud.header;status.watermark=cloud.header.stamp
        status.source='terrain_analysis';status.output_valid=status.partial_output=True
        status.unknown_bounds=[1.5,-.1,1.7,.1]
        status.valid_until=harness.stamp();status.valid_until.sec+=1
        harness.status_pub.publish(status);harness.cloud_pub.publish(cloud)
        harness.spin(.2)
        assert harness.consumer_statuses and not any(s.usable for s in harness.consumer_statuses)
        assert not any(cells_near(g,1.,0.) for g in harness.grids)
    finally:
        harness.close()


def test_delayed_observation_does_not_mark_expired_points(tmp_path):
    """迟消费反例：单条观察（成员 +0.1 s 到期）留在缓存，0.2 s 后消费帧龄仍新鲜但
    成员已过期——不得写 254；对照段同几何新鲜成员正常标障。"""
    harness = CostmapHarness(tmp_path)
    try:
        # 对照：新鲜成员（+30 s）→ lethal 出现在 (2, 0)。
        harness.grids.clear()
        now = harness.now_ns()
        harness.publish(make_cloud(
            harness.stamp(), [obstacle(2.0, 0.0, now + int(30.0e9))]))
        marked = harness.wait_for_grid(lambda grid: cells_near(grid, 2.0, 0.0) > 0)
        assert marked is not None, '新鲜成员应标障（正控）'
        # 在构造下一段前让这条观察确定退出 1.0 s 的 ObservationBuffer；
        # 后续不能把正控残留误认为迟消费段的新证据。
        harness.spin(1.2)
        assert harness.grids and cells_near(harness.grids[-1], 2.0, 0.0) == 0

        # 迟消费：只发一条观察（成员 +0.1 s 到期）；observation_persistence=1.0
        # 使其留在 ObservationBuffer；等待 0.2 s（帧龄 0.2 < expected_update_rate 0.3，
        # 观察仍被消费）后，成员已过期——不得写 254。
        harness.grids.clear()
        now = harness.now_ns()
        harness.publish(make_cloud(
            harness.stamp(), [obstacle(-2.0, 0.0, now + int(0.1e9))]))
        harness.spin(0.5)
        assert harness.grids, '应收到 costmap'
        assert cells_near(harness.grids[-1], -2.0, 0.0) == 0, (
            '帧龄 0.2 s 仍满足 0.3 s 新鲜度门，但成员已到期：不得写 254')
        rejected = [s for s in harness.consumer_statuses if s.rejected_points > 0 and
                    s.header.stamp.sec * 10**9 + s.header.stamp.nanosec >= now]
        assert rejected, '必须取得真实 updateBounds 消费证据'
        assert any(not s.usable and
                   (s.consumed_at.sec - s.header.stamp.sec) * 10**9 +
                   s.consumed_at.nanosec - s.header.stamp.nanosec < 300000000
                   for s in rejected), '应在帧龄仍小于 0.3 s 时因成员到期拒绝'
        # 早先的正控标记在每轮 resetMaps 后也不得由过期成员重建。
        assert cells_near(harness.grids[-1], 2.0, 0.0) == 0, (
            '对照成员的过期重建同样不允许（发布已停止）')
    finally:
        harness.close()


def test_mixed_fresh_and_expired_members(tmp_path):
    """混合有效/过期成员：同一条观察里过期成员不标障，新鲜成员仍按各自有效期判断。"""
    harness = CostmapHarness(tmp_path)
    try:
        harness.grids.clear()
        now = harness.now_ns()
        harness.publish(make_cloud(harness.stamp(), [
            obstacle(1.5, 1.0, now - int(1.0e9)),      # 已过期（-1 s）
            obstacle(-1.5, 1.0, now + int(30.0e9)),    # 新鲜
        ]))
        mixed = harness.wait_for_grid(
            lambda grid: cells_near(grid, -1.5, 1.0) > 0 and
            cells_near(grid, 1.5, 1.0) == 0)
        assert mixed is not None, '同一观察中应仅由新鲜成员标障'
    finally:
        harness.close()


def test_unpaired_and_missing_fields_cannot_mark_or_report_current(tmp_path):
    harness = CostmapHarness(tmp_path)
    try:
        now = harness.now_ns()
        harness.publish(make_cloud(harness.stamp(), [obstacle(1.5, 0, now + 10**9)]),
                        paired=False)
        harness.spin(0.3)
        assert not any(s.usable for s in harness.consumer_statuses)
        assert not any(cells_near(g, 1.5, 0) for g in harness.grids)
        cloud = make_cloud(harness.stamp(), [obstacle(-1.5, 0, now + 10**9)])
        cloud.fields = cloud.fields[:4]
        cloud.point_step = cloud.row_step = 16
        cloud.data = bytes(cloud.data[:16])
        harness.publish(cloud)
        harness.spin(0.3)
        assert not harness.consumer_statuses[-1].usable
        assert not any(cells_near(g, -1.5, 0) for g in harness.grids)
    finally:
        harness.close()
