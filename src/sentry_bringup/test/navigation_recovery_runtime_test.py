#!/usr/bin/env python3
"""实际恢复插件：非零锁定航向与新增横移障碍的运行回归。"""
import importlib.util
import json
import math
import os
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location('runtime', ROOT/'src/sentry_bringup/test/mapping_pipeline_runtime_test.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
os.environ['ROS_DOMAIN_ID'] = '94'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PolygonStamped, Point32, TransformStamped, Twist
from nav2_msgs.action import BackUp
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import GetCostmap
from lifecycle_msgs.srv import GetState, ChangeState

def trial(yaw, output_dir, fault="障碍"):
    publish_costmap = [True]
    module.OUT = output_dir
    rt = module.Runtime('yaw'+str(round(math.degrees(yaw))))
    obstacle = [False]
    phase = ['等待']
    values = []
    rt.subscriptions.append(rt.node.create_subscription(Twist,'/cmd_vel',
        lambda m: values.append((time.monotonic(),phase[0],m.linear.x,m.linear.y)),10))
    cost_pub = rt.node.create_publisher(Costmap,'/local_costmap/costmap_raw',
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    footprint_pub = rt.publisher(PolygonStamped,'/local_costmap/published_footprint')
    def costmap():
        msg = Costmap()
        msg.header.stamp, msg.header.frame_id = rt.stamp(),'odom'
        msg.metadata.resolution = 0.05
        msg.metadata.size_x = msg.metadata.size_y = 80
        msg.metadata.origin.position.x = msg.metadata.origin.position.y = -2.0
        msg.metadata.origin.orientation.w = 1.0
        data = []
        for j in range(80):
            for i in range(80):
                x,y = -2+(i+0.5)*0.05,-2+(j+0.5)*0.05
                free = abs(x)<0.30 and -0.35<y<1.5
                if obstacle[0] and 0.18<y<0.3: free = False
                data.append(0 if free else 254)
        msg.data = data
        return msg
    def serve(request,response):
        response.map = costmap()
        return response
    service = rt.node.create_service(GetCostmap,'/local_costmap/get_costmap',serve)
    def publish():
        transform = TransformStamped()
        transform.header.stamp,transform.header.frame_id,transform.child_frame_id = rt.stamp(),'odom','fake_yaw_base'
        transform.transform.rotation.z,transform.transform.rotation.w = math.sin(yaw/2),math.cos(yaw/2)
        rt.dynamic.sendTransform(transform)
        if publish_costmap[0]:
            cost_pub.publish(costmap())
        footprint = PolygonStamped()
        footprint.header.stamp,footprint.header.frame_id = rt.stamp(),'fake_yaw_base'
        footprint.polygon.points = [Point32(x=x,y=y,z=0.0) for x,y in
                                    ((-.1,-.1),(.1,-.1),(.1,.1),(-.1,.1))]
        footprint_pub.publish(footprint)
    def pump(seconds): rt.pump(seconds,publish)
    def wait_future(future,seconds=3.0):
        end = time.monotonic()+seconds
        while not future.done() and time.monotonic()<end: pump(.05)
        return future.result() if future.done() else None
    def transition(identifier,expected):
        client = rt.node.create_client(ChangeState,'/behavior_server/change_state')
        get = rt.node.create_client(GetState,'/behavior_server/get_state')
        deadline = time.monotonic()+8
        while not client.service_is_ready() and time.monotonic()<deadline: pump(.1)
        assert client.service_is_ready(),'恢复节点状态服务不可用'
        request = ChangeState.Request()
        request.transition.id = identifier
        response = wait_future(client.call_async(request))
        state = wait_future(get.call_async(GetState.Request()))
        assert state is not None and state.current_state.id==expected, '实际生命周期状态不符'
        return response is not None
    try:
        rt.start('nav2_behaviors','behavior_server','behavior_server',
                 ROOT/'src/sisyphus_nav/config/nav2_params_terrain_static.yaml')
        replies = [transition(1,2),transition(3,3)]
        client = ActionClient(rt.node,BackUp,'backup')
        deadline = time.monotonic()+5
        while not client.server_is_ready() and time.monotonic()<deadline: pump(.1)
        assert client.server_is_ready(),'恢复 action 未就绪'
        pump(.6)
        assert cost_pub.get_subscription_count()>0, '碰撞检查器未匹配代价地图'
        assert footprint_pub.get_subscription_count()>0, '碰撞检查器未匹配轮廓'
        goal = BackUp.Goal()
        goal.target.x,goal.speed,goal.time_allowance.sec = .6,.15,8
        handle = wait_future(client.send_goal_async(goal))
        assert handle is not None and handle.accepted,'恢复动作未被接受'
        result = handle.get_result_async()
        phase[0] = '通道空闲'
        pump(1.0)
        before = [v for v in values if v[1]=='通道空闲' and math.hypot(v[2],v[3])>.01]
        assert before,'阳性对照没有非零速度'
        vx,vy = before[-1][2:]
        world = [math.cos(yaw)*vx-math.sin(yaw)*vy,math.sin(yaw)*vx+math.cos(yaw)*vy]
        obstacle[0] = fault == '障碍'
        publish_costmap[0] = fault != '代价地图断流'
        phase[0] = fault
        pump(1.3 if fault == '代价地图断流' else .8)
        after = values[-1][2:]
        report = {'锁定yaw度':math.degrees(yaw),'有应答的生命周期转换':replies,
            '空闲阶段局部速度':[vx,vy],'空闲阶段世界速度':world,
            '故障':fault,'故障后最后速度':list(after),'action已结束':result.done(),
            'action状态':result.result().status if result.done() else None,
            '边界':'实际 BackUpFreeSpace/碰撞检查器，合成代价地图与 TF，未连接车辆'}
        (module.OUT/f'{rt.label}.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(report,ensure_ascii=False),flush=True)
        if not result.done():
            wait_future(handle.cancel_goal_async())
            pump(.2)
        return report
    finally:
        rt.close()

@pytest.mark.parametrize("yaw", [0.0, math.pi/2], ids=["零航向横移", "九十度锁定航向"])
def test_recovery_uses_base_frame_and_stops_for_new_obstacle(yaw, tmp_path):
    report = trial(yaw, tmp_path)
    vx, vy = report['空闲阶段世界速度']
    assert abs(vx) < 0.01 and 0.14 < vy < 0.16, '速度没有沿选定的世界通道运动'
    assert report['故障后最后速度'] == [0.0, 0.0], '碰撞预测未停止横移'
    assert report['action已结束'] and report['action状态'] == 6, '障碍出现后应终止退让动作'


def test_recovery_stops_when_costmap_publisher_disappears(tmp_path):
    report = trial(0.0, tmp_path, fault="代价地图断流")
    assert report['故障后最后速度'] == [0.0, 0.0], '退让仍在使用已经停止更新的代价地图'
    assert report['action已结束'] and report['action状态'] == 6
