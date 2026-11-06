"""真实 OccupancyGrid 采样：静止同内容的新图通过，缓存、冻戳和回退失败。"""

import importlib.util
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
import yaml

SOURCE = Path(__file__).parents[1]/'scripts/check_runtime_readiness.py'
spec = importlib.util.spec_from_file_location('mapping_readiness', SOURCE)
readiness = importlib.util.module_from_spec(spec)
spec.loader.exec_module(readiness)

PUBLISHER = '''
import sys,time,rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
rclpy.init()
node=rclpy.create_node('map_freshness_fixture')
qos=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pub=node.create_publisher(OccupancyGrid,'/map',qos)
case=sys.argv[1]; start=time.monotonic(); initial=node.get_clock().now().nanoseconds; count=0
while rclpy.ok():
    elapsed=time.monotonic()-start
    stamp=node.get_clock().now().nanoseconds
    if case=='old':stamp-=3600*10**9
    if case=='frozen':stamp=initial+(1500000000 if elapsed>1.5 else 0)
    if case=='backward' and 1.5<elapsed<1.8:stamp-=1000000000
    message=OccupancyGrid();message.header.frame_id='map'
    message.header.stamp.sec,message.header.stamp.nanosec=divmod(stamp,10**9)
    message.info.width=message.info.height=2;message.info.resolution=.05
    message.info.origin.orientation.w=1.;message.data=[0,0,-1,100]
    if case!='latched' or count==0:pub.publish(message)
    count+=1
    rclpy.spin_once(node,timeout_sec=.01);time.sleep(.04)
'''


@pytest.mark.parametrize('case', ['fresh', 'old', 'frozen', 'backward', 'latched'])
def test_mapping_map_must_advance_in_real_collection(case, tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '199')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    with (tmp_path/'publisher.log').open('w') as log:
        child = subprocess.Popen([sys.executable, '-c', PUBLISHER, case], stdout=log,
                                 stderr=log, start_new_session=True)
    try:
        time.sleep(.4)
        settings = yaml.safe_load((Path(__file__).parent / 'fixtures/application_test.yaml').read_text())['readiness']
        settings['sample_window_s'] = 3.0
        snapshot = readiness.collect('mapping', False, settings['sample_window_s'], settings=settings)
        data = snapshot['话题'].get('/map', {})
        # Only /map is under test; the other missing contracts must remain failed.
        check = next(row for row in readiness.evaluate(
            snapshot, mode='mapping', settings=settings, expected_parameters={}) if row['项目']=='/map')
        assert check['通过'] is (case == 'fresh'), data
        if case == 'fresh':
            assert data['推进次数'] >= 2 and data['数量'] >= 3
        elif case == 'frozen':
            assert 0 <= data['测量年龄'] <= 2.5 and data['推进次数'] < 2
        elif case == 'backward':
            assert data['回退次数'] > 0
        elif case == 'latched':
            assert data['数量'] == 1
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()
