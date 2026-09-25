"""Real-node A3 chain: ground loss, continued obstacles, stop, mapping pause and recovery."""

import os
import signal
import subprocess
import sys
import time
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml

os.environ['ROS_DOMAIN_ID'] = os.environ.get('SENTRY_TERRAIN_CHAIN_TEST_DOMAIN_ID', '219')

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from sentry_interfaces.msg import SensorHealth, TerrainCloudStatus, TerrainConsumerStatus
from tf2_ros import StaticTransformBroadcaster

ROOT = Path(__file__).resolve().parents[3]


class Chain:
    def __init__(self, directory):
        self.directory = directory
        self.processes = []
        self.logs = []
        self.messages = defaultdict(list)
        rclpy.init()
        self.node = rclpy.create_node('terrain_chain_test')
        self.cloud_pub = self.node.create_publisher(
            PointCloud2, '/joint/registered_scan', 10)
        self.odom_pub = self.node.create_publisher(Odometry, '/joint/lidar_odometry', 10)
        self.command_pub = self.node.create_publisher(Twist, '/joint/command', 10)
        self.health_pub = self.node.create_publisher(SensorHealth, '/joint/sensor_health', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.node.create_publisher(OccupancyGrid, '/joint/static_map', latched)
        self.broadcaster = StaticTransformBroadcaster(self.node)
        transforms = []
        for parent, child in [('map', 'odom'), ('odom', 'fake_yaw_base')]:
            transform = TransformStamped()
            transform.header.stamp = self.node.get_clock().now().to_msg()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        self.broadcaster.sendTransform(transforms)
        for topic in ('terrain_map_status', 'terrain_map_ext_status'):
            self.subscribe(TerrainCloudStatus, '/joint/' + topic, 10)
        for topic in ('local_consumer', 'global_consumer', 'projection_status', 'slam_status'):
            self.subscribe(TerrainConsumerStatus, '/joint/' + topic, 10)
        self.subscribe(Twist, '/joint/velocity', 10)
        self.subscribe(SensorHealth, '/joint/safety_gate/status', 10)
        self.subscribe(OccupancyGrid, '/joint/local/costmap', latched)
        self.subscribe(OccupancyGrid, '/joint/global/costmap', latched)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.node.get_clock().now().to_msg()
        grid.info.resolution = 0.05
        grid.info.width = grid.info.height = 100
        grid.info.origin.position.x = grid.info.origin.position.y = -2.5
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 10000
        grid.data[85 * 100 + 15] = 100
        grid.data[15 * 100 + 15] = -1
        self.map_pub.publish(grid)
        self.ground = np.array([[x, y, 0.0, 1.0]
                                for x in np.arange(-2.24, 2.25, 0.07)
                                for y in np.arange(-2.24, 2.25, 0.07)], dtype='<f4')
        self.obstacle = np.array([[2.0, y, 0.15, 1.0]
                                  for y in np.arange(-0.56, 0.57, 0.07)], dtype='<f4')
        self.next_cloud = self.next_command = 0.0

    def subscribe(self, kind, topic, qos):
        self.node.create_subscription(kind, topic, lambda msg: self.messages[topic].append(msg), qos)

    def launch(self, name, command, params=None, remaps=None):
        namespace = (remaps or {}).get('__ns', '/joint')
        args = [*map(str, command), '--ros-args', '-r', '__ns:=' + namespace]
        if params is not None:
            path = self.directory / (name + '.yaml')
            path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
            args += ['--params-file', str(path)]
        for source, target in (remaps or {}).items():
            if source == '__ns':
                continue
            args += ['-r', source + ':=' + target]
        log = open(self.directory / (name + '.log'), 'w')
        self.logs.append(log)
        self.processes.append(subprocess.Popen(args, stdout=log, stderr=log, start_new_session=True))

    def binary(self, package, executable):
        return [Path(get_package_prefix(package)) / 'lib' / package / executable]

    def start(self):
        terrain = dict(decayTime=0.5, noDecayDis=0.0, strict_validity=True,
                       useSorting=False, scanVoxelSize=0.05, vehicleHeight=0.65,
                       clearDyObs=False, ground_required_radius=4.0, minBlockPointNum=10,
                       minRelZ=-1.5, maxRelZ=0.5)
        self.launch('terrain', self.binary('terrain_analysis', 'terrainAnalysis'), terrain)
        ext = dict(decayTime=0.2, noDecayDis=0.0, strict_validity=True,
                   useSorting=False, scanVoxelSize=0.1, vehicleHeight=0.65,
                   checkTerrainConn=False, ground_required_radius=6.0,
                   localTerrainMapRadius=4.0, localTerrainMapTimeout=0.3)
        self.launch('ext', self.binary('terrain_analysis_ext', 'terrainAnalysisExt'), ext)
        self.launch('projection', [sys.executable, ROOT / 'src/sentry_sensor_pipeline/scripts/mapping_projection.py'],
                    dict(strict_validity=True, range_min=0.4, range_max=6.0),
                    dict(cloud_in='/joint/terrain_map_ext', cloud_status_in='/joint/terrain_map_ext_status',
                         scan_expiring_out='/joint/projected', consumer_status='/joint/projection_status'))
        self.launch('scan_gate', [sys.executable, ROOT / 'src/sentry_sensor_pipeline/scripts/mapping_scan_gate.py'],
                    remaps=dict(expiring_in='/joint/projected', expiring_out='/joint/expiring'))
        slam_params = yaml.safe_load((ROOT / 'src/sentry_localization/config/slam_toolbox_lio_mapping.yaml').read_text())['slam_toolbox']['ros__parameters']
        slam_params.update(strict_validity=True, minimum_time_interval=0.0, map_update_interval=0.2)
        self.launch('slam', self.binary('sentry_localization', 'expiring_slam_toolbox'), slam_params,
                    dict(expiring_scan='/joint/expiring', consumer_status='/joint/slam_status',
                         map='/joint/slam_map'))
        gate = dict(require_sensor_health=True, require_localization_status=False,
                    require_frame_status=False, require_bridge_status=False, require_terrain=True,
                    require_terrain_status=True, require_terrain_consumers=True, recovery_hold_s=0.05)
        self.launch('gate', self.binary('sentry_frame_adapter', 'safety_gate_node'), gate,
                    dict(cmd_vel_in='/joint/command', cmd_vel_out='/joint/velocity',
                         **{'local_costmap/terrain_consumer_status': '/joint/local_consumer',
                            'global_costmap/terrain_consumer_status': '/joint/global_consumer'}))
        for label, source in [('local', 'terrain_map'), ('global', 'terrain_map_ext')]:
            layer = dict(plugin='pb_nav2_costmap_2d::IntensityVoxelLayer', enabled=True,
                         require_point_expiry=True, footprint_clearing_enabled=False,
                         combination_method=1, origin_z=0.0, z_resolution=0.125, z_voxels=16,
                         min_obstacle_intensity=0.05, max_obstacle_intensity=0.65,
                         terrain_source='terrain_analysis' + ('_ext' if label == 'global' else ''),
                         terrain_status_topic='/joint/' + source + '_status',
                         consumer_status_topic='/joint/' + label + '_consumer',
                         consumer_name=label + '_costmap', observation_sources='terrain')
            layer['terrain'] = dict(topic='/joint/' + source, data_type='PointCloud2',
                                    sensor_frame='odom', expected_update_rate=0.3,
                                    observation_persistence=0.0, obstacle_max_range=5.0,
                                    min_obstacle_height=0.0, max_obstacle_height=1.0)
            params = dict(global_frame='odom' if label == 'local' else 'map',
                          robot_base_frame='fake_yaw_base', rolling_window=True, width=5, height=5,
                          resolution=0.05, track_unknown_space=True, update_frequency=10.0,
                          publish_frequency=10.0, always_send_full_costmap=True,
                          plugins=['static_layer', 'obstacle_layer'], obstacle_layer=layer,
                          static_layer=dict(plugin='nav2_costmap_2d::StaticLayer',
                                            map_topic='/joint/static_map', map_subscribe_transient_local=True,
                                            footprint_clearing_enabled=False))
            self.launch(label, [ROOT / 'build/pb_nav2_plugins/costmap_test_node'], params,
                        {'__ns': '/joint/' + label})
        self.run(1.0)
        for label in ('local', 'global'):
            client = self.node.create_client(ChangeState, '/joint/' + label + '/costmap/change_state')
            deadline = time.monotonic() + 5
            while not client.service_is_ready() and time.monotonic() < deadline:
                self.run(0.05)
            assert client.service_is_ready()
            for transition in (1, 3):
                req = ChangeState.Request()
                req.transition.id = transition
                future = client.call_async(req)
                deadline = time.monotonic() + 5
                while not future.done() and time.monotonic() < deadline:
                    self.run(0.05)
                assert future.done() and future.result().success

    def run(self, duration, ground=True, obstacle=True):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            assert all(p.poll() is None for p in self.processes), 'chain process exited; see logs'
            if time.monotonic() >= self.next_command:
                cmd = Twist()
                cmd.linear.x = 0.2
                self.command_pub.publish(cmd)
                health = SensorHealth()
                health.header.stamp = self.node.get_clock().now().to_msg()
                health.healthy = True
                self.health_pub.publish(health)
                self.next_command = time.monotonic() + 0.02
            if time.monotonic() >= self.next_cloud:
                stamp = self.node.get_clock().now().to_msg()
                odom = Odometry()
                odom.header.frame_id = 'odom'
                odom.header.stamp = stamp
                odom.pose.pose.position.z = 0.5
                odom.pose.pose.orientation.w = 1.0
                self.odom_pub.publish(odom)
                arrays = ([self.ground] if ground else []) + ([self.obstacle] if obstacle else [])
                points = np.concatenate(arrays) if arrays else np.empty((0, 4), dtype='<f4')
                cloud = PointCloud2()
                cloud.header.frame_id = 'odom'
                cloud.header.stamp = stamp
                cloud.height, cloud.width, cloud.point_step = 1, len(points), 16
                cloud.row_step = cloud.width * 16
                cloud.is_dense = True
                cloud.fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                                for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
                cloud.data = points.tobytes()
                self.cloud_pub.publish(cloud)
                self.next_cloud = time.monotonic() + 0.1
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def adopted(self):
        return sum(s.diagnostic == 'adopted' for s in self.messages['/joint/slam_status'])

    def close(self):
        for process in self.processes:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
        for process in self.processes:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5)
        for log in self.logs:
            log.close()
        self.node.destroy_node()
        rclpy.shutdown()


def test_ground_loss_stops_navigation_and_mapping_then_new_ground_recovers(tmp_path):
    chain = Chain(tmp_path)
    try:
        chain.start()
        chain.run(3.0)
        assert chain.adopted() > 0, 'valid terrain must actually reach SLAM'
        assert any(v.linear.x > 0.1 for v in chain.messages['/joint/velocity'][-50:]), str({
            topic: [(s.usable, s.accepted_points, s.diagnostic,
                     (s.valid_until.sec - s.consumed_at.sec) +
                     (s.valid_until.nanosec - s.consumed_at.nanosec) / 1e9)
                    for s in chain.messages[topic][-10:]]
            for topic in ('/joint/local_consumer', '/joint/global_consumer')}) + str(
                [s.diagnostic for s in chain.messages['/joint/safety_gate/status'][-20:]])
        chain.run(0.9, ground=False)
        assert not chain.messages['/joint/terrain_map_status'][-1].ground_valid
        assert not chain.messages['/joint/terrain_map_ext_status'][-1].output_valid
        assert all(v.linear.x == 0 for v in chain.messages['/joint/velocity'][-5:])
        adopted = chain.adopted()
        chain.run(0.5, ground=False)
        assert chain.adopted() == adopted, 'ground loss must not create new map evidence'
        chain.run(2.0)
        assert chain.adopted() > adopted
        assert any(v.linear.x > 0.1 for v in chain.messages['/joint/velocity'][-50:])
        chain.run(0.9, obstacle=False)
        assert chain.messages['/joint/terrain_map_status'][-1].ground_valid
        assert chain.messages['/joint/terrain_map_ext_status'][-1].output_valid
        assert any(v.linear.x > 0.1 for v in chain.messages['/joint/velocity'][-30:])
        for topic in ('/joint/local/costmap', '/joint/global/costmap'):
            grid = chain.messages[topic][-1]
            def value(x, y):
                col = int((x - grid.info.origin.position.x) / grid.info.resolution)
                row = int((y - grid.info.origin.position.y) / grid.info.resolution)
                return grid.data[row * grid.info.width + col]
            assert value(-1.725, 1.775) == 100, 'static forbidden cell must remain'
            assert value(-1.725, -1.725) == -1, 'static unknown cell must remain'
    finally:
        chain.close()
