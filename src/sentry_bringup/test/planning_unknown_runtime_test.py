"""实际 Smac/静态 costmap：未知带不能成为路线，已知侧保留圆形包络余量。"""
import importlib.util
import json
import os
from pathlib import Path
import time

ROOT = Path(__file__).parents[3]
spec = importlib.util.spec_from_file_location('planning_runtime', Path(__file__).with_name('mapping_pipeline_runtime_test.py'))
support = importlib.util.module_from_spec(spec)
spec.loader.exec_module(support)
os.environ['ROS_DOMAIN_ID'] = '213'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

from lifecycle_msgs.srv import ChangeState, GetState
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import PointCloud2


def test_static_navigation_refuses_unknown_and_keeps_boundary_margin(tmp_path):
    support.OUT = tmp_path
    rt = support.Runtime('unknown_boundary')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    map_pub = rt.node.create_publisher(OccupancyGrid, '/map', latched)
    terrain_pub = rt.publisher(PointCloud2, '/terrain_map_ext')
    costmaps = rt.subscribe(Costmap, '/global_costmap/costmap_raw', latched)
    # Humble Python 的静态广播器只保留最后一条消息，三条边必须合成一条锁存消息。
    transforms = []
    for parent, child, z in (('map', 'odom', 0.0), ('odom', 'fake_yaw_base', 0.0),
                             ('fake_yaw_base', 'mid360_frame', .52)):
        transform = TransformStamped()
        transform.header.stamp, transform.header.frame_id, transform.child_frame_id = rt.stamp(), parent, child
        transform.transform.translation.z, transform.transform.rotation.w = z, 1.0
        transforms.append(transform)
    rt.static.sendTransform(transforms)
    grid = OccupancyGrid()
    grid.header.frame_id = 'map'
    grid.info.resolution, grid.info.width, grid.info.height = .05, 80, 80
    grid.info.origin.position.x, grid.info.origin.position.y = -1.0, -2.0
    grid.info.origin.orientation.w = 1.0
    for y in range(80):
        for x in range(80):
            wx = -1+(x+.5)*.05
            grid.data.append(100 if x in (0,79) or y in (0,79) else (-1 if .6<wx<1.0 else 0))

    def publish():
        grid.header.stamp = rt.stamp()
        map_pub.publish(grid)
        terrain_pub.publish(rt.cloud([]))

    def pump(seconds): rt.pump(seconds, publish)

    def wait(future, timeout=5):
        end = time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:
            pump(.05)
        assert future.done(), '查询或 action 未在预算内应答'
        return future.result()

    def transition(identifier, expected):
        client = rt.node.create_client(ChangeState, '/planner_server/change_state')
        get = rt.node.create_client(GetState, '/planner_server/get_state')
        end = time.monotonic()+8
        while not client.service_is_ready() and time.monotonic()<end: pump(.1)
        assert client.service_is_ready()
        request = ChangeState.Request()
        request.transition.id = identifier
        wait(client.call_async(request))
        assert wait(get.call_async(GetState.Request())).current_state.id == expected

    def plan(x):
        request = ComputePathToPose.Goal()
        request.goal.header.frame_id = request.start.header.frame_id = 'map'
        request.goal.pose.position.x = x
        request.goal.pose.orientation.w = request.start.pose.orientation.w = 1.0
        request.planner_id, request.use_start = 'GridBased', True
        handle = wait(client.send_goal_async(request))
        assert handle.accepted
        return wait(handle.get_result_async())

    try:
        rt.start('nav2_planner', 'planner_server', 'planner_server',
                 ROOT/'src/sisyphus_nav/config/nav2_params_terrain_static.yaml')
        transition(1, 2)
        transition(3, 3)
        client = ActionClient(rt.node, ComputePathToPose, 'compute_path_to_pose')
        end = time.monotonic()+5
        while not client.server_is_ready() and time.monotonic()<end: pump(.1)
        assert client.server_is_ready()
        pump(1.5)
        known, crossing = plan(-.25), plan(1.5)
        assert costmaps, '没有实际 costmap 输出'
        costmap = costmaps[-1]
        x = int((.475-costmap.metadata.origin.position.x)/costmap.metadata.resolution)
        y = int((.025-costmap.metadata.origin.position.y)/costmap.metadata.resolution)
        cost = costmap.data[y*costmap.metadata.size_x+x]
        report = {'已知自由区域action状态':known.status, '跨未知带action状态':crossing.status,
                  '距未知边缘约0.125米处代价':cost, '跨未知带路径点数':len(crossing.result.path.poses)}
        (tmp_path/'result.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        assert known.status == 4, '已知自由区域的阳性对照失败'
        assert crossing.status == 6, '规划仍允许穿过未观测区域'
        assert cost >= 253, '未知区域边界没有保留机器人包络距离'
    finally:
        rt.close()
