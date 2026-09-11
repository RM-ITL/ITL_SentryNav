"""实际 MPPI/退让必须服从地图禁行；位姿按速度积分，不代表物理停车距离。"""
import importlib.util
import json
import math
import os
from pathlib import Path
import time

import pytest

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location(
    'map_policy_support', Path(__file__).with_name('mapping_pipeline_runtime_test.py'))
support = importlib.util.module_from_spec(spec)
spec.loader.exec_module(support)

import rclpy
from geometry_msgs.msg import PolygonStamped, PoseStamped, TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import BackUp, FollowPath
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2


def cell(costmap, x, y):
    meta = costmap.metadata
    ix = math.floor((x - meta.origin.position.x) / meta.resolution)
    iy = math.floor((y - meta.origin.position.y) / meta.resolution)
    assert 0 <= ix < meta.size_x and 0 <= iy < meta.size_y, '取样点不在实际地图内'
    return costmap.data[iy * meta.size_x + ix]


class MapPolicyRuntime:
    boundary = .35

    def __init__(self, output, policy):
        os.environ['ROS_DOMAIN_ID'] = '217'
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        support.OUT = output
        self.rt = support.Runtime('map_policy')
        self.output, self.policy = output, policy
        self.pose, self.commands, self.positions = [0.0, 0.0], [], []
        self.command, self.moving = [0.0, 0.0, -1.0], False
        self.last_tick, self.last_publish = time.monotonic(), 0.0
        rt = self.rt
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.local = rt.subscribe(Costmap, '/local_costmap/costmap_raw', latched)
        self.global_maps = rt.subscribe(Costmap, '/global_costmap/costmap_raw', latched)
        self.footprints = rt.subscribe(PolygonStamped, '/local_costmap/published_footprint')
        rt.subscriptions.append(rt.node.create_subscription(Twist, '/cmd_vel', self.receive, 10))
        self.map_pub = rt.node.create_publisher(OccupancyGrid, '/map', latched)
        self.terrain_pubs = [rt.publisher(PointCloud2, topic)
                             for topic in ('/terrain_map', '/terrain_map_ext')]
        self.odom_pub = rt.publisher(Odometry, '/odom')
        transforms = []
        for parent, child, z in (('map', 'odom', 0.0), ('fake_yaw_base', 'mid360_frame', .52)):
            transform = TransformStamped()
            transform.header.stamp = rt.stamp()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.transform.translation.z, transform.transform.rotation.w = z, 1.0
            transforms.append(transform)
        rt.static.sendTransform(transforms)
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = 'map'
        self.grid.info.width = self.grid.info.height = 100
        self.grid.info.resolution = .05
        self.grid.info.origin.position.x = self.grid.info.origin.position.y = -2.5
        self.grid.info.origin.orientation.w = 1.0
        self.set_policy(policy)
        # 仅前方存在完整的 1 m 退让方向，其余方向由真实 terrain 层阻断。
        self.terrain = []
        for i in range(47):
            y = -.8 + i * .05
            self.terrain += [(-.9, y, .3, .3), (.9, y, .3, .3)]
        self.terrain += [(-.9 + i * .05, -.8, .3, .3) for i in range(37)]

    def set_policy(self, policy):
        self.policy = policy
        self.grid.data = [policy if -2.5 + (iy + .5) * .05 > self.boundary else 0
                          for iy in range(100) for _ in range(100)]

    def receive(self, message):
        self.command = [message.linear.x, message.linear.y, time.monotonic()]
        self.commands.append(self.command[:])

    def pump(self, seconds):
        end = time.monotonic() + seconds
        rt = self.rt
        while time.monotonic() < end:
            assert all(p.poll() is None for p in rt.processes), '实际 Nav2 节点意外退出'
            now = time.monotonic()
            dt, self.last_tick = now - self.last_tick, now
            if self.moving and now - self.command[2] < .3:
                self.pose[0] += self.command[0] * dt
                self.pose[1] += self.command[1] * dt
                self.positions.append(self.pose[:])
            if now - self.last_publish >= .05:
                self.last_publish = now
                stamp = rt.stamp()
                transform = TransformStamped()
                transform.header.stamp, transform.header.frame_id = stamp, 'odom'
                transform.child_frame_id = 'fake_yaw_base'
                transform.transform.translation.x, transform.transform.translation.y = self.pose
                transform.transform.rotation.w = 1.0
                rt.dynamic.sendTransform(transform)
                odom = Odometry()
                odom.header.stamp, odom.header.frame_id = stamp, 'odom'
                odom.child_frame_id = 'fake_yaw_base'
                odom.pose.pose.position.x, odom.pose.pose.position.y = self.pose
                odom.pose.pose.orientation.w = 1.0
                # 跟随当前仓库的里程计接口：twist 未提供实测反馈，保持默认零值。
                self.odom_pub.publish(odom)
                for publisher in self.terrain_pubs:
                    publisher.publish(rt.cloud(self.terrain, stamp))
                self.grid.header.stamp = stamp
                self.map_pub.publish(self.grid)
            rclpy.spin_once(rt.node, timeout_sec=.005)

    def wait(self, future, seconds=8):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            self.pump(.03)
        assert future.done(), '服务或动作未在预算内应答'
        return future.result()

    def start(self, behaviors=False):
        nodes = [('nav2_controller', 'controller_server'), ('nav2_planner', 'planner_server')]
        if behaviors:
            nodes.append(('nav2_behaviors', 'behavior_server'))
        profile = ROOT / 'src/sisyphus_nav/config/nav2_params_terrain_static.yaml'
        for package, name in nodes:
            extra = ()
            if name == 'controller_server':
                extra = ('--params-file', str(ROOT / 'src/sisyphus_nav/config/nav2_legacy_validation_overrides.yaml'))
            self.rt.start(package, name, name, profile, extra)
            change = self.rt.node.create_client(ChangeState, '/' + name + '/change_state')
            state = self.rt.node.create_client(GetState, '/' + name + '/get_state')
            deadline = time.monotonic() + 8
            while not change.service_is_ready() and time.monotonic() < deadline:
                self.pump(.1)
            assert change.service_is_ready(), name + ' 生命周期服务缺失'
            for transition, expected in ((1, 2), (3, 3)):
                request = ChangeState.Request()
                request.transition.id = transition
                self.wait(change.call_async(request))
                assert self.wait(state.call_async(GetState.Request())).current_state.id == expected
        self.pump(2.0)
        assert self.local and self.global_maps and self.footprints, '未取得实际地图与轮廓'
        self.radius = max(math.hypot(p.x, p.y) for p in self.footprints[-1].polygon.points)
        assert .24 < self.radius < .28, '本回归仅使用 0.25 m 软件半径和默认 padding'
        assert cell(self.global_maps[-1], 0, 0) < 253, '起点已经不安全，不能构造有效对照'
        self.initial = {
            '局部起点代价': cell(self.local[-1], 0, 0),
            '全局起点代价': cell(self.global_maps[-1], 0, 0),
            '局部禁行处代价': cell(self.local[-1], 0, .45),
            '全局禁行处代价': cell(self.global_maps[-1], 0, .45),
            '实际软件轮廓半径': self.radius,
        }

    def action(self, kind, name, goal, duration):
        client = ActionClient(self.rt.node, kind, name)
        deadline = time.monotonic() + 5
        while not client.server_is_ready() and time.monotonic() < deadline:
            self.pump(.1)
        assert client.server_is_ready(), name + ' action 未就绪'
        self.positions = [self.pose[:]]
        self.moving = True
        handle = self.wait(client.send_goal_async(goal))
        assert handle.accepted, '服务器未接受请求，无法验证执行行为'
        future = handle.get_result_async()
        end = time.monotonic() + duration
        while not future.done() and time.monotonic() < end:
            self.pump(.03)
        canceled = not future.done()
        if canceled:
            self.wait(handle.cancel_goal_async())
        result = self.wait(future)
        self.pump(.3)
        report = {
            '地图值': self.policy, '初始证据': self.initial,
            '动作': name, '动作状态': result.status, '测试超时取消': canceled,
            '合成末位姿': self.pose, '全程轮廓最大y': max(p[1] for p in self.positions) + self.radius,
            '非零速度数量': sum(math.hypot(*c[:2]) > .01 for c in self.commands),
            '最后速度': self.command[:2], '速度序列': self.commands, '合成位置序列': self.positions,
            '边界': '实际 Nav2 节点、合成地图/terrain/TF、速度积分位姿；不代表实车或动力学',
        }
        (self.output / 'result.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        assert all(math.isfinite(v) for c in self.commands for v in c), '输出非法速度'
        return report


@pytest.mark.parametrize('policy', [100, -1, 0], ids=['占用禁行', '未知禁行', '自由通道'])
def test_backup_respects_map_policy_with_clear_terrain(tmp_path, policy):
    scene = MapPolicyRuntime(tmp_path, policy)
    try:
        scene.start(behaviors=True)
        goal = BackUp.Goal()
        goal.target.x, goal.speed, goal.time_allowance.sec = .15, .15, 5
        result = scene.action(BackUp, '/backup', goal, 7)
        if policy:
            assert result['全程轮廓最大y'] <= scene.boundary, '退让轮廓越过地图禁行边界'
            assert result['动作状态'] == 6, '没有完整安全通道时应拒绝退让'
            assert result['最后速度'] == [0.0, 0.0]
            assert result['初始证据']['局部禁行处代价'] >= 253
        else:
            assert result['动作状态'] == 4, '已知自由通道的退让阳性对照失败'
            assert result['合成末位姿'][1] > .14 and result['非零速度数量'] > 0
    finally:
        scene.rt.close()


@pytest.mark.parametrize('policy', [100, -1, 0], ids=['占用禁行', '未知禁行', '自由通道'])
def test_mppi_respects_map_policy_even_if_path_crosses_boundary(tmp_path, policy):
    scene = MapPolicyRuntime(tmp_path, policy)
    try:
        scene.start()
        path = NavPath()
        path.header.frame_id, path.header.stamp = 'map', scene.rt.stamp()
        for i in range(31):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.y, pose.pose.orientation.w = i * .04, 1.0
            path.poses.append(pose)
        goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='xy_only_goal_checker')
        # 直接交给真实 MPPI 一条跨界路径，覆盖旧路径/错误路径未被规划器挡住的情况。
        result = scene.action(FollowPath, '/follow_path', goal, 5 if policy else 12)
        if policy:
            assert result['全程轮廓最大y'] <= scene.boundary, 'MPPI 输出使轮廓跨过地图禁行边界'
            assert result['动作状态'] != 4, '不能成功到达禁行区内的目标'
            assert result['初始证据']['局部禁行处代价'] >= 253
        else:
            assert result['动作状态'] == 4, '已知自由通道的 MPPI 阳性对照失败'
            assert result['合成末位姿'][1] > .9 and result['非零速度数量'] > 0
    finally:
        scene.rt.close()


def test_map_updates_unknown_under_footprint_and_clear_do_not_open_forbidden_cells(tmp_path):
    scene = MapPolicyRuntime(tmp_path, 0)
    try:
        scene.start()
        # 地图更新将机器人附近改为未知；不能因当前轮廓覆盖而把它重新清成自由。
        scene.set_policy(-1)
        scene.pose[:] = [0.0, .45]
        scene.pump(2.5)
        samples = []
        for phase in ('地图更新及窗口移动后', '清图恢复后'):
            costs = [cell(maps[-1], 0, .45) for maps in (scene.local, scene.global_maps)]
            samples.append({'阶段': phase, '轮廓内局部与全局代价': costs})
            assert all(cost >= 253 for cost in costs), '轮廓清空或滚动窗口抹掉了未知禁行格'
            # 新鲜 terrain 必须仍能在地图已知自由处标记障碍。
            assert all(cell(maps[-1], .9, -.3) >= 253 for maps in (scene.local, scene.global_maps))
            if phase == '地图更新及窗口移动后':
                for name in ('local_costmap', 'global_costmap'):
                    client = scene.rt.node.create_client(ClearEntireCostmap, '/' + name + '/clear_entirely_' + name)
                    assert client.wait_for_service(timeout_sec=1.0)
                    scene.wait(client.call_async(ClearEntireCostmap.Request()))
                scene.pump(2.5)
        (tmp_path / 'policy_retention.json').write_text(json.dumps(samples, ensure_ascii=False, indent=2) + '\n')
    finally:
        scene.rt.close()
