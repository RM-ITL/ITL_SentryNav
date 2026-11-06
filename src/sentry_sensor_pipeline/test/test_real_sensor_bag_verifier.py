import importlib.util
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace

import numpy as np
import pytest


def _load_module():
    path = Path(__file__).parents[1] / "scripts" / "verify_real_sensor_bag.py"
    spec = importlib.util.spec_from_file_location("verify_real_sensor_bag", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


@pytest.fixture(scope="module")
def verifier():
    return _load_module()


def test_quaternion_matrix_matches_inverted_mount(verifier):
    half = math.sqrt(0.5)
    actual = verifier._quaternion_matrix((half, -half, 0.0, 0.0))
    expected = np.array(
        [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]
    )
    assert actual == pytest.approx(expected)


def test_quaternion_matrix_rejects_non_unit_transform(verifier):
    with pytest.raises(ValueError, match="non-unit quaternion"):
        verifier._quaternion_matrix((2.0, 0.0, 0.0, 0.0))


def test_fit_inverted_floor_recovers_height_and_ignores_wall(verifier):
    rng = np.random.default_rng(123)
    floor_xy = rng.uniform(-3.0, 3.0, size=(4000, 2))
    floor_z = 0.520 + 0.006 * rng.normal(size=(4000, 1))
    floor = np.hstack([floor_xy, floor_z])

    wall_yz = rng.uniform([-2.0, -0.5], [2.0, 1.5], size=(2000, 2))
    wall_x = np.full((2000, 1), 1.4) + 0.005 * rng.normal(size=(2000, 1))
    wall = np.column_stack([wall_x[:, 0], wall_yz[:, 0], wall_yz[:, 1]])

    result = verifier.fit_inverted_floor(np.vstack([floor, wall]))

    assert result is not None
    assert result["height_m"] == pytest.approx(0.520, abs=0.005)
    assert result["tilt_deg"] < 0.5
    assert result["rms_m"] < 0.01
    assert result["inliers"] > 3000
    assert result["x_span_m"] > 4.0
    assert result["y_span_m"] > 4.0


def test_fit_inverted_floor_rejects_wrong_height(verifier):
    rng = np.random.default_rng(321)
    xy = rng.uniform(-3.0, 3.0, size=(3000, 2))
    points = np.column_stack([xy, np.full(3000, -0.520)])
    assert verifier.fit_inverted_floor(points) is None


def test_stationary_imu_metrics_distinguish_inverted_direction(verifier):
    inverted = [
        verifier.ImuSample(
            stamp_ns=index,
            acceleration=(0.01, -0.01, -1.0),
            angular_velocity=(0.001, -0.002, 0.001),
        )
        for index in range(200)
    ]
    upright = [
        verifier.ImuSample(
            stamp_ns=index,
            acceleration=(0.01, -0.01, 1.0),
            angular_velocity=(0.001, -0.002, 0.001),
        )
        for index in range(200)
    ]

    inverted_metrics = verifier.stationary_imu_metrics(inverted)
    upright_metrics = verifier.stationary_imu_metrics(upright)

    assert inverted_metrics is not None
    assert upright_metrics is not None
    assert inverted_metrics["mean_acc_norm"] == pytest.approx(1.0, abs=0.001)
    assert inverted_metrics["tilt_deg"] < 2.0
    assert upright_metrics["tilt_deg"] > 170.0


def test_header_check_rejects_timestamp_regression(verifier):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [
        (10_000_000_000, 10_010_000_000),
        (9_000_000_000, 10_020_000_000),
    ]
    result = verifier._check_headers("/sample", stream)
    assert not result.passed
    assert "backwards" in result.detail


def test_header_check_rejects_duplicate_timestamp(verifier):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [
        (10_000_000_000, 10_010_000_000),
        (10_000_000_000, 10_020_000_000),
    ]
    result = verifier._check_headers("/sample", stream)
    assert not result.passed
    assert "duplicate" in result.detail


def test_lidar_formats_must_share_measurement_stamps(verifier):
    evidence = verifier.BagEvidence()
    evidence.streams["/livox/lidar"].header_record_ns = [
        (10_000_000_000, 10_005_000_000),
        (11_000_000_000, 11_005_000_000),
        (12_000_000_000, 12_005_000_000),
    ]
    evidence.streams["/livox/lidar/pointcloud"].header_record_ns = [
        (10_000_000_000, 10_005_000_000),
        (21_000_000_000, 21_005_000_000),
        (22_000_000_000, 22_005_000_000),
    ]

    result = verifier._check_lidar_stamp_alignment(evidence)

    assert not result.passed
    assert "matching stamps=1/3" in result.detail


def test_imu_copy_rejects_asymmetric_stream_loss(verifier):
    evidence = verifier.BagEvidence()
    evidence.raw_imu = [
        verifier.ImuSample(index, (0.0, 0.0, -1.0), (0.0, 0.0, 0.0))
        for index in range(100)
    ]
    evidence.normalized_imu = evidence.raw_imu + [
        verifier.ImuSample(index, (0.0, 0.0, -1.0), (0.0, 0.0, 0.0))
        for index in range(100, 140)
    ]

    result = verifier._check_imu_copy(evidence)

    assert not result.passed
    assert "100/140" in result.detail


def test_evaluate_fails_closed_on_empty_evidence(verifier):
    results = verifier.evaluate(verifier.BagEvidence())
    assert results
    assert all(not result.passed for result in results)
    assert any(result.name == "/tf_static type" for result in results)
    assert any(result.name == "raw cloud floor" for result in results)


def test_read_xyz_supports_real_mid360_mixed_point_layout(verifier):
    from sensor_msgs.msg import PointCloud2, PointField

    cloud = PointCloud2()
    cloud.height = 1
    cloud.width = 2
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name="tag", offset=16, datatype=PointField.UINT8, count=1),
        PointField(name="line", offset=17, datatype=PointField.UINT8, count=1),
        PointField(name="timestamp", offset=18, datatype=PointField.FLOAT64, count=1),
    ]
    cloud.point_step = 26
    cloud.row_step = 52
    cloud.is_dense = True
    cloud.data = b"".join(
        struct.pack("<ffffBBd", *point)
        for point in (
            (1.0, 2.0, 0.52, 30.0, 0, 1, 0.0),
            (-1.0, -2.0, 0.53, 20.0, 0, 2, 1000.0),
        )
    )

    xyz = verifier._read_xyz(cloud)

    assert verifier._pointcloud_layout_valid(cloud)
    np.testing.assert_allclose(
        xyz, np.array([[1.0, 2.0, 0.52], [-1.0, -2.0, 0.53]]), atol=1e-7
    )


def _complete_evidence(verifier):
    evidence = verifier.BagEvidence()
    evidence.topic_types = dict(verifier.EXPECTED_TYPES)
    base_ns = 1_700_000_000_000_000_000

    rates = {
        "/livox/lidar": 10,
        "/livox/lidar/pointcloud": 10,
        "/livox/imu": 200,
        "/sensor/mid360/imu": 200,
        "/sensor/mid360/health": 10,
    }
    for topic, rate in rates.items():
        step_ns = 1_000_000_000 // rate
        evidence.streams[topic].record_ns = [
            base_ns + index * step_ns for index in range(46 * rate + 1)
        ]

    expected_frames = {
        "/livox/lidar": "mid360_frame",
        "/livox/lidar/pointcloud": "mid360_frame",
        "/livox/imu": "livox_frame",
        "/sensor/mid360/imu": "mid360_imu_frame",
    }
    for topic, frame in expected_frames.items():
        evidence.streams[topic].frames = {frame}
        evidence.streams[topic].header_record_ns = [
            (base_ns, base_ns + 5_000_000),
            (base_ns + 1_000_000_000, base_ns + 1_005_000_000),
        ]
        if topic in verifier.LIDAR_TOPICS:
            evidence.streams[topic].header_record_ns = [
                (stamp, stamp + 101_000_000)
                for stamp, _ in evidence.streams[topic].header_record_ns
            ]
            evidence.streams[topic].lidar_end_ns = [
                stamp + 100_000_000
                for stamp, _ in evidence.streams[topic].header_record_ns
            ]
    evidence.streams["/sensor/mid360/health"].header_record_ns = [
        (base_ns, base_ns + 5_000_000),
        (base_ns + 1_000_000_000, base_ns + 1_005_000_000),
    ]

    imu_samples = [
        verifier.ImuSample(
            stamp_ns=base_ns + index * 5_000_000,
            acceleration=(0.002, -0.003, -0.998),
            angular_velocity=(0.001, -0.001, 0.0005),
        )
        for index in range(300)
    ]
    evidence.raw_imu = list(imu_samples)
    evidence.normalized_imu = list(imu_samples)
    evidence.custom_point_counts = [1000, 1100]
    evidence.cloud_point_counts = [1000, 1100]
    evidence.cloud_field_sets = [
        {"x", "y", "z", "intensity", "tag", "line", "timestamp"}
    ]
    evidence.cloud_layout_valid = [True]
    evidence.health = [
        (base_ns, True, False, "mid360", "mid360 streams ok"),
        (base_ns + 3_000_000_000, True, False, "mid360", "mid360 streams ok"),
    ]

    half = math.sqrt(0.5)
    for key, (translation, _) in verifier.EXPECTED_TFS.items():
        rotation = (half, -half, 0.0, 0.0) if key == (
            "big_yaw_link",
            "mid360_frame",
        ) else (0.0, 0.0, 0.0, 1.0)
        evidence.transforms[key] = [
            verifier.TransformSample(tuple(translation), rotation)
        ]

    x, y = np.meshgrid(np.linspace(-3.0, 3.0, 45), np.linspace(-2.5, 2.5, 40))
    evidence.ground_chunks = [
        np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 0.520)])
    ]
    return evidence


def test_complete_synthetic_evidence_passes_every_gate(verifier):
    results = verifier.evaluate(_complete_evidence(verifier))
    failures = [result for result in results if not result.passed]
    assert failures == []


def test_old_580_floor_height_fails_closed(verifier):
    evidence = _complete_evidence(verifier)
    x, y = np.meshgrid(np.linspace(-3.0, 3.0, 45), np.linspace(-2.5, 2.5, 40))
    evidence.ground_chunks = [
        np.column_stack([x.ravel(), y.ravel(), np.full(x.size, 0.580)])
    ]

    results = {result.name: result for result in verifier.evaluate(evidence)}

    assert not results["raw cloud floor"].passed
    assert "height=0.580m" in results["raw cloud floor"].detail


def test_conflicting_tf_parent_fails_closed(verifier):
    evidence = _complete_evidence(verifier)
    evidence.transforms[("chassis_link", "mid360_frame")] = [
        verifier.TransformSample((0.0, 0.0, 0.16), (0.0, 0.0, 0.0, 1.0))
    ]

    results = {result.name: result for result in verifier.evaluate(evidence)}

    result = results["TF big_yaw_link -> mid360_frame"]
    assert not result.passed
    assert "chassis_link" in result.detail


def test_invalid_pointcloud_layout_fails_closed(verifier):
    evidence = _complete_evidence(verifier)
    evidence.cloud_layout_valid = [False]

    results = {result.name: result for result in verifier.evaluate(evidence)}

    assert not results["PointCloud2 payload"].passed
    assert "26-byte Livox layout=False" in results["PointCloud2 payload"].detail


def test_wrong_inverted_520_tf_fails_closed(verifier):
    evidence = _complete_evidence(verifier)
    key = ("big_yaw_link", "mid360_frame")
    evidence.transforms[key] = [
        verifier.TransformSample((0.0, 0.0, 0.22), (0.0, 0.0, 0.0, 1.0))
    ]

    results = {result.name: result for result in verifier.evaluate(evidence)}

    assert not results["TF big_yaw_link -> mid360_frame"].passed
    assert results["raw cloud floor"].passed


def test_real_sensor_qos_contract():
    import yaml

    path = Path(__file__).parents[3] / 'config/sensors/recording/real_sensor_bag_qos.yaml'
    qos = yaml.safe_load(path.read_text(encoding="utf-8"))

    assert set(qos) == {
        "/livox/lidar",
        "/livox/lidar/pointcloud",
        "/livox/imu",
        "/sensor/mid360/imu",
        "/sensor/mid360/health",
        "/tf_static",
    }
    for topic in (
        "/livox/lidar",
        "/livox/lidar/pointcloud",
        "/livox/imu",
        "/sensor/mid360/imu",
    ):
        assert qos[topic]["reliability"] == "best_effort"
        assert qos[topic]["durability"] == "volatile"
    assert qos["/sensor/mid360/health"]["reliability"] == "reliable"
    assert qos["/tf_static"] == {
        "reliability": "reliable",
        "durability": "transient_local",
        "history": "keep_last",
        "depth": 1,
    }


@pytest.mark.parametrize("topic", ["/livox/lidar", "/livox/lidar/pointcloud"])
def test_lidar_acquisition_span_is_not_transport_delay(verifier, topic):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [(10_000_000_000, 10_101_000_000),
                               (10_100_000_000, 10_201_000_000)]
    stream.lidar_end_ns = [10_100_000_000, 10_200_000_000]
    result = verifier._check_headers(topic, stream)
    assert result.passed, result.detail
    assert "record-frame_end" in result.detail
    assert "0.0010s" in result.detail


@pytest.mark.parametrize("topic", ["/livox/lidar", "/livox/lidar/pointcloud"])
def test_lidar_extra_latency_still_fails(verifier, topic):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [(10_000_000_000, 10_201_000_000),
                               (10_100_000_000, 10_301_000_000)]
    stream.lidar_end_ns = [10_100_000_000, 10_200_000_000]
    assert not verifier._check_headers(topic, stream).passed


@pytest.mark.parametrize("topic", ["/livox/lidar", "/livox/lidar/pointcloud"])
def test_lidar_p99_latency_still_fails(verifier, topic):
    stream = verifier.StreamEvidence()
    for index in range(100):
        stamp = 10_000_000_000 + index * 100_000_000
        delay = 600_000_000 if index >= 98 else 1_000_000
        stream.header_record_ns.append((stamp, stamp + 100_000_000 + delay))
        stream.lidar_end_ns.append(stamp + 100_000_000)
    result = verifier._check_headers(topic, stream)
    assert not result.passed
    assert "p99=0.6000s" in result.detail


@pytest.mark.parametrize("span_ns", [0, 200_000_001, 500_000_000])
def test_invalid_frame_span_cannot_hide_old_data(verifier, span_ns):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [(10_000_000_000, 10_000_000_000 + span_ns + 1_000_000),
                               (11_000_000_000, 11_000_000_000 + span_ns + 1_000_000)]
    stream.lidar_end_ns = [10_000_000_000 + span_ns, 11_000_000_000 + span_ns]
    result = verifier._check_headers("/livox/lidar", stream)
    assert not result.passed
    assert "跨度" in result.detail


def test_lidar_requires_decoded_point_times(verifier):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [(10_000_000_000, 10_010_000_000),
                               (11_000_000_000, 11_010_000_000)]
    assert not verifier._check_headers("/livox/lidar", stream).passed
    stream.lidar_end_ns = [10_009_000_000, None]
    assert not verifier._check_headers("/livox/lidar", stream).passed


def test_custom_point_offsets_provide_frame_end(verifier):
    message = SimpleNamespace(points=[SimpleNamespace(offset_time=value)
                                      for value in (0, 25_000_000, 99_900_000)])
    assert verifier._custom_frame_end_ns(message, 10_000_000_000) == 10_099_900_000


@pytest.mark.parametrize("offsets", [[], [0, 500_000_000], [1_000_000, 100_000_000], [-1, 20]])
def test_custom_invalid_point_times_are_rejected(verifier, offsets):
    message = SimpleNamespace(points=[SimpleNamespace(offset_time=value) for value in offsets])
    with pytest.raises(ValueError):
        verifier._custom_frame_end_ns(message, 10_000_000_000)


def _timed_pointcloud(verifier, timestamps):
    from sensor_msgs.msg import PointCloud2, PointField

    cloud = PointCloud2()
    cloud.height, cloud.width = 1, len(timestamps)
    cloud.fields = [PointField(name=name, offset=spec[0], datatype=spec[1], count=spec[2])
                    for name, spec in verifier.EXPECTED_CLOUD_LAYOUT.items()]
    cloud.point_step, cloud.row_step = 26, 26 * len(timestamps)
    cloud.data = b"".join(struct.pack("<ffffBBd", 1.0, 0.0, 0.52, 20.0, 0, 1, value)
                          for value in timestamps)
    return cloud


def test_pointcloud_absolute_nanoseconds_support_epoch_float_rounding(verifier):
    header = 1_788_781_355_500_000_123
    cloud = _timed_pointcloud(verifier, [float(header), float(header + 99_900_000)])
    end = verifier._pointcloud_frame_end_ns(cloud, header)
    assert abs(end - (header + 99_900_000)) <= 256


@pytest.mark.parametrize("times", [
    [10_000_000_000, math.nan],
    [10_000_000_000, math.inf],
    [10_001_000_000, 10_100_000_000],
    [10_000_000_000, 10_500_000_000],
    [0, 100_000_000],
])
def test_pointcloud_invalid_absolute_times_are_rejected(verifier, times):
    cloud = _timed_pointcloud(verifier, times)
    with pytest.raises(ValueError):
        verifier._pointcloud_frame_end_ns(cloud, 10_000_000_000)


@pytest.mark.parametrize("ends", [[10_180_000_000, 10_180_000_000],
                                  [10_180_000_000, 10_150_000_000]])
def test_lidar_frame_end_must_increase_even_when_headers_increase(verifier, ends):
    stream = verifier.StreamEvidence()
    stream.header_record_ns = [(10_000_000_000, 10_190_000_000),
                               (10_100_000_000, 10_195_000_000)]
    stream.lidar_end_ns = ends
    result = verifier._check_headers("/livox/lidar", stream)
    assert not result.passed
    assert "帧末时间未严格递增" in result.detail
