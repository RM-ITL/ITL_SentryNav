"""Installed-node tests with local synthetic clouds, no robot or Gazebo."""
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

import numpy as np
import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from rcl_interfaces.srv import DescribeParameters, GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter, parameter_value_to_python
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster


def write_pcd(path, points):
    np.savetxt(
        path,
        points,
        fmt="%.7f",
        comments="",
        header=(
            "VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA ascii"
        ),
    )


def cloud_fixture():
    rng = np.random.default_rng(13)
    points = rng.uniform([-2.0, -1.0, -0.2], [3.0, 2.0, 1.5], (1800, 3))
    for block, axis, value in [
        (slice(0, 600), 2, -0.2),
        (slice(600, 1200), 0, -2.0),
        (slice(1200, 1800), 1, 2.0),
    ]:
        points[block, axis] = value
    return points


class Runtime:
    def __init__(self, directory, points, parameters=None):
        self.directory = Path(directory)
        self.namespace = "/gicp_test_" + uuid.uuid4().hex[:8]
        self.pcd = self.directory / "prior.pcd"
        write_pcd(self.pcd, points)
        binary = (
            Path(get_package_prefix("small_gicp_relocalization"))
            / "lib/small_gicp_relocalization/small_gicp_relocalization_node"
        )
        self.log = (self.directory / "node.log").open("w")
        self.process = subprocess.Popen(
            [
                str(binary),
                "--ros-args",
                "-r",
                "__ns:=" + self.namespace,
                "-p",
                "prior_pcd_file:=" + str(self.pcd),
                "-p",
                "robot_base_frame:=base",
                "-p",
                "input_cloud_topic:=cloud",
                "-p",
                "registered_cloud_frame_alias:=camera_init",
                "-p",
                "global_leaf_size:=0.08",
                "-p",
                "registered_leaf_size:=0.08",
                "-p",
                "num_neighbors:=10",
                "-p",
                "num_threads:=2",
                "-p",
                "registration_timeout:=0.7",
                *[argument for name, value in (parameters or {}).items()
                  for argument in ("-p", f"{name}:={value}")],
            ],
            stdout=self.log,
            stderr=subprocess.STDOUT,
        )
        self.node = rclpy.create_node("registration_test_" + uuid.uuid4().hex[:8])
        self.received = []
        self.node.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        self.cloud = self.node.create_publisher(
            PointCloud2, self.namespace + "/cloud", 10
        )
        self.seed = self.node.create_publisher(
            PoseWithCovarianceStamped, self.namespace + "/initialpose", 10
        )
        self.static = StaticTransformBroadcaster(self.node)
        deadline = time.monotonic() + 5.0
        while self.cloud.get_subscription_count() == 0 and time.monotonic() < deadline:
            self.spin(0.05)
        assert (
            self.cloud.get_subscription_count() > 0
        ), "Node did not start without live lidar TF"

    def on_tf(self, message):
        self.received.extend(
            t
            for t in message.transforms
            if t.header.frame_id == "map" and t.child_frame_id == "odom"
        )

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def initialize(self, translation, yaw):
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base"
        transform.transform.translation.x = 1.0
        transform.transform.translation.y = -0.5
        transform.transform.rotation.w = 1.0
        self.static.sendTransform(transform)
        self.spin(0.2)
        seed = PoseWithCovarianceStamped()
        seed.header.frame_id = "map"
        c, s = math.cos(yaw), math.sin(yaw)
        seed.pose.pose.position.x = translation[0] + c + 0.5 * s
        seed.pose.pose.position.y = translation[1] + s - 0.5 * c
        seed.pose.pose.position.z = translation[2]
        seed.pose.pose.orientation.z = math.sin(yaw / 2)
        seed.pose.pose.orientation.w = math.cos(yaw / 2)
        self.seed.publish(seed)
        self.spin(0.2)
        assert not self.received, "Initial pose alone must not certify registration"

    def send(self, points, frame="camera_init", age=0.0):
        now = self.node.get_clock().now()
        stamp = rclpy.time.Time(nanoseconds=now.nanoseconds - int(age * 1e9)).to_msg()
        self.cloud.publish(
            create_cloud_xyz32(Header(stamp=stamp, frame_id=frame), points.tolist())
        )
        self.spin(0.11)
        return stamp

    def close(self):
        self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.node.destroy_node()
        self.log.close()


@pytest.fixture(scope="module", autouse=True)
def ros_context():
    previous = {name: os.environ.get(name) for name in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY")}
    os.environ.update(ROS_DOMAIN_ID="222", ROS_LOCALHOST_ONLY="1")
    rclpy.init()
    try:
        yield
    finally:
        rclpy.shutdown()
        for name, value in previous.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value


def test_prior_frame_alias_seed_composition_and_measurement_expiry(tmp_path):
    target = cloud_fixture()
    runtime = Runtime(tmp_path, target)
    try:
        translation = np.array([1.8, -0.8, 0.1])
        yaw = 0.18
        runtime.initialize(translation, yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        source = (target - translation) @ rotation
        for _ in range(18):
            last = runtime.send(source)
        assert runtime.received, "Valid alias-frame clouds did not register"
        result = runtime.received[-1]
        position = result.transform.translation
        assert (
            np.linalg.norm(np.array([position.x, position.y, position.z]) - translation)
            < 0.035
        )
        q = result.transform.rotation
        actual = math.atan2(
            2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)
        )
        assert abs(actual - yaw) < 0.02
        assert (
            result.header.stamp.sec * 10 ** 9 + result.header.stamp.nanosec
            <= last.sec * 10 ** 9 + last.nanosec
        )
        runtime.spin(1.1)
        runtime.received.clear()
        runtime.spin(0.3)
        assert (
            not runtime.received
        ), "Registration continued to refresh after input stopped"
    finally:
        runtime.close()


@pytest.mark.parametrize("bad", ["frame", "stale", "empty", "nan"])
def test_invalid_input_cannot_publish_map_to_odom(tmp_path, bad):
    target = cloud_fixture()
    runtime = Runtime(tmp_path, target)
    try:
        points = (
            target
            if bad not in ("empty", "nan")
            else (np.empty((0, 3)) if bad == "empty" else np.full((20, 3), np.nan))
        )
        for _ in range(6):
            runtime.send(
                points,
                frame="wrong" if bad == "frame" else "camera_init",
                age=2.0 if bad == "stale" else 0.0,
            )
        assert not runtime.received
    finally:
        runtime.close()


def test_scheduling_parameters_accept_startup_overrides_but_reject_hot_changes(tmp_path):
    overrides = dict(registration_rate_hz=4.0, transform_publish_rate_hz=40.0, max_iterations=12)
    runtime = Runtime(tmp_path, cloud_fixture(), overrides)
    try:
        def call(kind, suffix, request):
            client = runtime.node.create_client(kind, runtime.namespace + "/small_gicp_relocalization/" + suffix)
            try:
                assert client.wait_for_service(timeout_sec=3)
                future = client.call_async(request)
                rclpy.spin_until_future_complete(runtime.node, future, timeout_sec=3)
                assert future.done() and future.exception() is None
                return future.result()
            finally:
                runtime.node.destroy_client(client)
        names = list(overrides) + ["registration_timeout", "max_correction_translation", "num_neighbors"]
        descriptions = call(DescribeParameters, "describe_parameters", DescribeParameters.Request(names=names))
        assert all(description.read_only for description in descriptions.descriptors)
        result = call(GetParameters, "get_parameters", GetParameters.Request(names=list(overrides)))
        assert [parameter_value_to_python(value) for value in result.values] == list(overrides.values())
        for name, value in overrides.items():
            response = call(SetParametersAtomically, "set_parameters_atomically",
                SetParametersAtomically.Request(parameters=[Parameter(name, value=value + 1).to_parameter_msg()]))
            assert not response.result.successful
        # Non-default scheduling still permits ordinary registration; it is not a dead ROS key.
        for _ in range(10):
            runtime.send(cloud_fixture())
        assert runtime.received
    finally:
        runtime.close()


@pytest.mark.parametrize("name,value", [
    ("registration_rate_hz", "0.0"), ("registration_rate_hz", "-1.0"),
    ("transform_publish_rate_hz", ".nan"), ("transform_publish_rate_hz", ".inf"),
    ("registration_rate_hz", "10000000000.0"), ("registration_rate_hz", "1.0e-100"),
    ("max_iterations", "0"), ("max_iterations", "-1"),
])
def test_invalid_scheduling_fails_before_map_loading(tmp_path, name, value):
    binary = Path(get_package_prefix("small_gicp_relocalization")) / "lib/small_gicp_relocalization/small_gicp_relocalization_node"
    result = subprocess.run([str(binary), "--ros-args", "-p", f"{name}:={value}"],
                            text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=5)
    assert result.returncode != 0
    assert "Couldn't read PCD" not in result.stdout, result.stdout


def test_negative_measurement_stamp_is_rejected_without_crashing(tmp_path):
    from builtin_interfaces.msg import Time

    target = cloud_fixture()
    runtime = Runtime(tmp_path, target)
    try:
        message = create_cloud_xyz32(
            Header(stamp=Time(sec=-1), frame_id="camera_init"), target.tolist()
        )
        for _ in range(4):
            runtime.cloud.publish(message)
            runtime.spin(0.15)
        assert runtime.process.poll() is None
        assert not runtime.received
    finally:
        runtime.close()
