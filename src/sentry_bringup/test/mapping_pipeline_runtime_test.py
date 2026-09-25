"""真实 ROS 节点回归：高度一致性、近场断流、静止覆盖和外参初始化。"""
import json
import math
import os
import re
from pathlib import Path
import signal
import subprocess
import time
os.environ["ROS_DOMAIN_ID"] = "209"
os.environ["ROS_LOCALHOST_ONLY"] = "1"
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
from sensor_msgs_py.point_cloud2 import create_cloud, read_points
from sentry_interfaces.msg import TerrainCloudStatus
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

OUT = None
ROOT = Path(__file__).resolve().parents[3]
TERRAIN = ROOT / "src/sentry_localization/config/mapping_terrain.yaml"
PROJECTION = ROOT / "src/sentry_localization/config/mapping_projection.yaml"
SLAM = ROOT / "src/sentry_localization/config/slam_toolbox_lio_mapping.yaml"
FIELDS = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
          for i, n in enumerate(("x", "y", "z", "intensity"))]
# A 批（task-2026-09-14-near-cloud-software.md）：terrain_analysis 输出布局，
# t_sec/t_nsec = 该证据的有效期截止时刻。
EXPIRY_FIELDS = [
    PointField(name=n, offset=offset, datatype=datatype, count=1)
    for n, offset, datatype in (
        ("x", 0, PointField.FLOAT32), ("y", 4, PointField.FLOAT32),
        ("z", 8, PointField.FLOAT32), ("intensity", 12, PointField.FLOAT32),
        ("t_sec", 16, PointField.INT32), ("t_nsec", 20, PointField.UINT32))]


def cloud_with_expiry(stamp, values, valid_until_ns, frame="odom"):
    """构造带到期字段的 terrain 输出云（A 批契约）。"""
    records = []
    for x, y, z, intensity in values:
        records.append((x, y, z, intensity,
                        int(valid_until_ns // 1000000000),
                        int(valid_until_ns % 1000000000)))
    return create_cloud(
        Header(stamp=stamp, frame_id=frame), EXPIRY_FIELDS, records)

def points(msg):
    return [tuple(float(row[n]) for n in ("x", "y", "z", "intensity"))
            for row in read_points(msg, field_names=("x", "y", "z", "intensity"))]

def save(label, data):
    (OUT / f"{label}.json").write_text(json.dumps(data, ensure_ascii=False, indent=2)+"\n")

class Runtime:
    def __init__(self, label):
        self.label = label
        rclpy.init()
        try:
            self.node = rclpy.create_node("mapping_audit_"+re.sub(r"[^a-zA-Z0-9_]", "_", label))
        except Exception:
            rclpy.shutdown()
            raise
        self.processes, self.logs, self.subscriptions = [], [], []
        self.static = StaticTransformBroadcaster(self.node)
        self.dynamic = TransformBroadcaster(self.node)
    def start(self, package, executable, name, config=None, extra=()):
        binary = Path(get_package_prefix(package)) / "lib" / package / executable
        command = [str(binary), "--ros-args", "-r", "__node:="+name]
        if config:
            command += ["--params-file", str(config)]
        command += list(extra)
        log = open(OUT / f"{self.label}_{name}.log", "w")
        self.logs.append(log)
        child = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
        self.processes.append(child)
    def subscribe(self, message_type, topic, qos=qos_profile_sensor_data):
        values = []
        self.subscriptions.append(self.node.create_subscription(message_type, topic, values.append, qos))
        return values
    def publisher(self, message_type, topic):
        return self.node.create_publisher(message_type, topic, 10)
    def stamp(self):
        return self.node.get_clock().now().to_msg()
    def cloud(self, values, stamp=None, frame="odom"):
        return create_cloud(Header(stamp=stamp or self.stamp(), frame_id=frame), FIELDS, values)
    def odom(self, stamp):
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id = stamp, "odom"
        msg.child_frame_id = "mid360_imu_level_frame"
        msg.pose.pose.position.z = 0.56412
        # 当前倒置候选；terrain 动态清理需要传感器姿态。
        msg.pose.pose.orientation.x = math.sqrt(0.5)
        msg.pose.pose.orientation.y = -math.sqrt(0.5)
        return msg
    def tf(self, parent, child, xyz=(0.0, 0.0, 0.0), stamp=None, static=True):
        msg = TransformStamped()
        msg.header.stamp, msg.header.frame_id = stamp or self.stamp(), parent
        msg.child_frame_id = child
        msg.transform.translation.x, msg.transform.translation.y, msg.transform.translation.z = xyz
        msg.transform.rotation.w = 1.0
        (self.static if static else self.dynamic).sendTransform(msg)
    def pump(self, duration, publish=None):
        deadline, next_publish = time.monotonic()+duration, 0.0
        while time.monotonic() < deadline:
            assert all(p.poll() is None for p in self.processes), "节点意外退出，不能据此判断算法"
            now = time.monotonic()
            if publish and now >= next_publish:
                publish()
                next_publish = now+0.1
            rclpy.spin_once(self.node, timeout_sec=0.01)
    def close(self):
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=4)
        self.node.destroy_node()
        rclpy.shutdown()
        for log in self.logs:
            log.close()

@pytest.fixture
def runtime(request, tmp_path):
    global OUT
    OUT = tmp_path
    rt = Runtime(request.node.name)
    try:
        yield rt
    finally:
        rt.close()

@pytest.mark.parametrize("terrain_profile", [
    TERRAIN,
    ROOT / "src/sisyphus_nav/config/nav2_params_terrain.yaml",
    ROOT / "src/sisyphus_nav/config/nav2_params_terrain_static.yaml",
    ROOT / "src/sisyphus_nav/config/nav2_params_simulation.yaml",
], ids=["建图", "导航滚动图", "导航静态图", "导航仿真"])
def test_declared_mapping_height_reaches_input(runtime, terrain_profile):
    rt = runtime
    local = rt.subscribe(PointCloud2, "/terrain_map")
    extended = rt.subscribe(PointCloud2, "/terrain_map_ext")
    scans = rt.subscribe(LaserScan, "/mapping/scan_raw")
    cloud_pub = rt.publisher(PointCloud2, "/registered_scan")
    odom_pub = rt.publisher(Odometry, "/lidar_odometry")
    rt.tf("odom", "fake_yaw_base", (0.0, 0.0, -0.40412))
    # 此处验证高度策略，仿真 profile 也在合成墙钟输入下运行，其余参数保持原样。
    rt.start("terrain_analysis", "terrainAnalysis", "terrain_analysis", terrain_profile,
             ("-p", "use_sim_time:=false"))
    rt.start("terrain_analysis_ext", "terrainAnalysisExt", "terrain_analysis_ext", terrain_profile,
             ("-p", "use_sim_time:=false"))
    rt.start("pointcloud_to_laserscan", "pointcloud_to_laserscan_node",
             "mapping_pointcloud_to_laserscan", PROJECTION,
             ("-r", "cloud_in:=/terrain_map_ext", "-r", "scan:=/mapping/scan_raw"))
    objects = {"近处0.3米": (1.4, -1.0, 0.3), "近处0.55米": (2.1, 0.7, 0.55),
               "远处0.55米": (4.8, 0.7, 0.55), "远处0.8米": (4.8, -0.9, 0.8), "近处0.8米": (2.1, -0.9, 0.8)}
    scene = []
    for cx, cy, height in objects.values():
        for ix in range(-8, 9):
            for iy in range(-8, 9):
                scene.append((cx+ix*0.08, cy+iy*0.08, 0.0, 20.0))
        for ix in range(-2, 3):
            for iy in range(-2, 3):
                scene.append((cx+ix*0.06, cy+iy*0.06, height, 20.0))
    def publish():
        stamp = rt.stamp()
        odom_pub.publish(rt.odom(stamp))
        cloud_pub.publish(rt.cloud(scene, stamp))
    rt.pump(0.7)
    rt.pump(3.5, publish)
    assert local and extended and scans, "未建立完整 terrain→投影链"
    def count_target(msg, cx, cy, height):
        return sum(abs(x-cx)<0.18 and abs(y-cy)<0.18 and abs(z-height)<0.03
                   for x,y,z,intensity in points(msg))
    result = {"每个目标原始点数":25, "每帧原始输入点数":len(scene),
              "输出帧数":{"local":len(local),"ext":len(extended),"scan":len(scans)},
              "各目标最近十帧最大保留点数":{}}
    for label,target in objects.items():
        result["各目标最近十帧最大保留点数"][label] = {
            "local":max(count_target(m,*target) for m in local[-10:]),
            "ext":max(count_target(m,*target) for m in extended[-10:])}
    save("height_window",result)
    counts=result["各目标最近十帧最大保留点数"]
    for name in ("近处0.3米", "近处0.55米", "远处0.55米"):
        assert counts[name]["ext"] > 0, name + " 被错误删除"
    for name in ("近处0.8米", "远处0.8米"):
        assert counts[name]["ext"] == 0, name + " 超出车高窗口仍被保留"


def test_stationary_new_coverage_updates_map(runtime):
    rt=runtime
    maps=rt.subscribe(OccupancyGrid,"/map",QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    poses=rt.subscribe(PoseWithCovarianceStamped,"/pose")
    forwarded=rt.subscribe(LaserScan,"/mapping/scan")
    publisher=rt.publisher(LaserScan,"/mapping_audit/raw_scan")
    rt.start("sentry_sensor_pipeline","mapping_scan_gate","mapping_scan_gate",extra=(
        "-r","scan_in:=/mapping_audit/raw_scan","-r","scan_out:=/mapping/scan"))
    rt.start("slam_toolbox","sync_slam_toolbox_node","slam_toolbox",SLAM)
    position,distance=[0.0],[2.0]
    def publish():
        stamp=rt.stamp()
        rt.tf("odom","fake_yaw_base",(position[0],0.0,0.0),stamp,static=False)
        scan=LaserScan()
        scan.header.stamp,scan.header.frame_id=stamp,"fake_yaw_base"
        scan.angle_min,scan.angle_max,scan.angle_increment=-math.pi,math.pi,math.pi/180.0
        scan.range_min,scan.range_max,scan.scan_time=0.4,6.0,0.1
        scan.ranges=[distance[0]]*360
        publisher.publish(scan)
    def snapshot():
        assert maps,"未收到地图"
        grid=maps[-1]
        return {"地图宽":grid.info.width,"地图高":grid.info.height,
                "占用格":sum(value==100 for value in grid.data),
                "已处理位姿数":len(poses),"门后扫描数":len(forwarded)}
    rt.pump(0.8)
    rt.pump(2.5,publish)
    initial=snapshot()
    distance[0]=4.0
    rt.pump(3.0,publish)
    stationary=snapshot()
    position[0]=0.2
    rt.pump(2.5,publish)
    translated=snapshot()
    save("stationary_update",
         {"首帧阶段":initial,"静止新覆盖阶段":stationary,
                              "平移0.2米阳性对照":translated})
    assert stationary["门后扫描数"]>initial["门后扫描数"]+15,"扫描未持续送达"
    assert translated["地图宽"]>initial["地图宽"]+20,"平移阳性对照未更新"
    assert stationary["地图宽"]>initial["地图宽"]+20,"静止新扫描覆盖没有进入地图"

@pytest.mark.parametrize("fault", ["断流", "未来戳", "错误frame", "冻结戳"])
def test_stale_local_terrain_is_not_retimestamped(runtime, fault):
    rt=runtime
    outputs=rt.subscribe(PointCloud2,"/terrain_map_ext")
    scans=rt.subscribe(LaserScan,"/mapping/scan")
    local_pub=rt.publisher(PointCloud2,"/terrain_map")
    local_status_pub=rt.publisher(TerrainCloudStatus,"/terrain_map_status")
    scan_pub=rt.publisher(PointCloud2,"/registered_scan")
    odom_pub=rt.publisher(Odometry,"/lidar_odometry")
    rt.start("terrain_analysis_ext","terrainAnalysisExt","terrain_analysis_ext",TERRAIN)
    rt.tf("odom","fake_yaw_base",(0.0,0.0,-0.40412))
    rt.start("pointcloud_to_laserscan","pointcloud_to_laserscan_node",
             "mapping_pointcloud_to_laserscan",PROJECTION,
             ("-r","cloud_in:=/terrain_map_ext","-r","scan:=/mapping/scan_raw"))
    rt.start("sentry_sensor_pipeline","mapping_scan_gate","mapping_scan_gate",extra=(
        "-r","scan_in:=/mapping/scan_raw","-r","scan_out:=/mapping/scan"))
    source_stamp=[None]
    def publish_local(stamp):
        """A 批契约：带到期字段的 local 云 + 同帧配对状态。"""
        source_stamp[0]=stamp
        stamp_ns=int(stamp.sec)*1000000000+int(stamp.nanosec)
        # local 寿命 0.5 s（mapping_terrain.yaml 的 decayTime）：到期时刻 = 戳 + 0.5 s。
        local_pub.publish(cloud_with_expiry(
            stamp,[(2.0,y,0.3,0.3) for y in (-0.5,0.0,0.5)],stamp_ns+500000000))
        status=TerrainCloudStatus()
        status.header.stamp=stamp
        status.header.frame_id="odom"
        status.source="terrain_analysis"
        status.ground_valid=True
        status.output_valid=True
        status.watermark=stamp
        status.valid_until.sec=int((stamp_ns+500000000)//1000000000)
        status.valid_until.nanosec=int((stamp_ns+500000000)%1000000000)
        status.oldest_source=stamp
        status.diagnostic="ok"
        local_status_pub.publish(status)
    def publish(with_local=False):
        stamp=rt.stamp()
        odom_pub.publish(rt.odom(stamp))
        scan_pub.publish(rt.cloud([],stamp))
        if with_local:
            publish_local(stamp)
    rt.pump(0.7)
    rt.pump(1.0,lambda:publish(True))
    assert outputs and any(points(m) for m in outputs),"近场缓存注入失败"
    def publish_fault():
        if fault == "冻结戳":
            scan_pub.publish(rt.cloud([], source_stamp[0]))
            odom_pub.publish(rt.odom(source_stamp[0]))
            return
        publish()
        if fault == "未来戳":
            future = rt.stamp()
            future.sec += 5
            local_pub.publish(rt.cloud([(2.0,0.0,0.3,0.3)], future))
        elif fault == "错误frame":
            local_pub.publish(rt.cloud([(2.0,0.0,0.3,0.3)], frame="错误坐标系"))
    rt.pump(1.0,publish_fault)
    paused_count = len(outputs)
    last_age = (outputs[-1].header.stamp.sec-source_stamp[0].sec +
                (outputs[-1].header.stamp.nanosec-source_stamp[0].nanosec)*1e-9)
    rt.pump(0.8,publish_fault)
    assert len(outputs) == paused_count, "近场断流后仍持续发布合成新帧"
    assert last_age <= 0.300001, "发布了超过近场有效期的点"
    rt.pump(1.0,lambda:publish(True))
    assert len(outputs) > paused_count, "新鲜近场恢复后未恢复发布"
    assert scans and sum(math.isfinite(v) for v in scans[-1].ranges) == 3


def test_loam_cloud_waits_for_extrinsic(runtime):
    rt=runtime
    outputs=rt.subscribe(PointCloud2,"/registered_scan")
    cloud_pub=rt.publisher(PointCloud2,"/cloud_registered")
    odom_pub=rt.publisher(Odometry,"/aft_mapped_to_init")
    rt.start("loam_interface","loam_interface_node","loam_interface",TERRAIN)
    scene=[(1.0,0.3,0.0,0.2),(2.0,0.8,0.3,0.3),(1.4,-1.2,-0.56412,0.0)]
    def publish():
        cloud_pub.publish(rt.cloud(scene,frame="camera_init"))
    rt.pump(0.6)
    rt.pump(1.0,publish)
    before=len(outputs)
    first=points(outputs[-1]) if outputs else []
    rt.tf("mid360_imu_ground_frame","mid360_imu_level_frame",(0.0,0.0,0.56412))
    def publish_ready():
        stamp=rt.stamp()
        odom=rt.odom(stamp)
        odom.header.frame_id,odom.child_frame_id="camera_init","body"
        odom.pose.pose.position.z=0.0
        odom_pub.publish(odom)
        publish()
    rt.pump(1.5,publish_ready)
    assert len(outputs)>before,"初始化后阳性对照无输出"
    after=points(outputs[-1])
    save("loam_initialization",{"外参初始化前发布帧数":before,"初始化前末帧":first,
                               "初始化后末帧":after})
    assert abs(after[0][2]-0.56412)<1e-4,"外参可用后转换不正确"
    assert before==0,"loam_interface 在落地变换初始化前已经发布错误点云"


def test_point_lio_initialization_counts_only_new_imu(runtime):
    from livox_ros_driver2.msg import CustomMsg, CustomPoint
    from sensor_msgs.msg import Imu

    rt = runtime
    imu_pub = rt.publisher(Imu, "/livox/imu_init_test")
    lidar_pub = rt.publisher(CustomMsg, "/livox/lidar_init_test")
    rt.start("point_lio", "pointlio_mapping", "point_lio",
             ROOT/"src/sentry_localization/config/point_lio_mid360.yaml", (
             "-p", "common.imu_topic:=/livox/imu_init_test",
             "-p", "common.lid_topic:=/livox/lidar_init_test"))
    deadline = time.monotonic()+8
    while time.monotonic()<deadline and (
            imu_pub.get_subscription_count()==0 or lidar_pub.get_subscription_count()==0):
        rt.pump(0.05)
    assert imu_pub.get_subscription_count()>0 and lidar_pub.get_subscription_count()>0
    base = rt.node.get_clock().now().nanoseconds

    def emit_batch(batch):
        start = base + batch*100_000_000
        for sample in range(20):
            msg = Imu()
            stamp = start + sample*5_000_000
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            msg.header.frame_id = "mid360_imu_frame"
            msg.linear_acceleration.z = -1.0
            imu_pub.publish(msg)
            rt.pump(0.005)
        cloud = CustomMsg()
        cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(start, 1_000_000_000)
        cloud.header.frame_id = "mid360_frame"
        cloud.timebase = start
        for index in range(500):
            angle = index*2*math.pi/500
            cloud.points.append(CustomPoint(x=2.0*math.cos(angle), y=2.0*math.sin(angle),
                z=0.3, reflectivity=20, tag=0, line=index%4,
                offset_time=index*95_000_000//499))
        cloud.point_num = len(cloud.points)
        lidar_pub.publish(cloud)
        rt.pump(0.08)

    for batch in range(3):
        emit_batch(batch)
    rt.pump(0.3)
    log = OUT/f"{rt.label}_point_lio.log"
    assert "IMU Initializing:" in log.read_text(), "未实际进入IMU初始化"
    assert "IMU Initializing: 100.0 %" not in log.read_text(), "不足100个新IMU样本就完成了初始化"
    for batch in range(3, 7):
        emit_batch(batch)
    rt.pump(0.5)
    assert "IMU Initializing: 100.0 %" in log.read_text(), "足够新样本到达后未完成初始化"
