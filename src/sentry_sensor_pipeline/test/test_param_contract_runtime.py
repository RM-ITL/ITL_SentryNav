"""P4：测量年龄/频率/窗口为构造期只读——冷启动覆盖生效、运行 set 明确拒绝。"""
import os
from pathlib import Path
import signal
import subprocess
import sys

import pytest

from ament_index_python.packages import get_package_prefix

sys.path.insert(0, str(Path(__file__).parents[3] / 'src/sentry_config/test'))
from parameter_services import ParameterServices

READ_ONLY = (
    "max_measurement_age_s", "max_future_s", "max_scan_span_s",
    "expected_cloud_hz", "expected_imu_hz", "min_cloud_hz", "min_imu_hz",
    "window_s", "health_publish_hz",
)
NODE = "/mid360_pipeline_node"


def executable():
    return str(Path(get_package_prefix('sentry_sensor_pipeline')) /
               'lib/sentry_sensor_pipeline/mid360_pipeline_node')


@pytest.mark.parametrize('future_tolerance,health_hz', [(0.05, 10.0), (0.0, 0.5)])
def test_read_only_contract_and_cold_start_override(monkeypatch, tmp_path, future_tolerance, health_hz):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '207')
    child = None
    services = ParameterServices()
    try:
        with (tmp_path / 'node.log').open('w') as log:
            child = subprocess.Popen(
                [executable(), '--ros-args', '-p', 'max_measurement_age_s:=0.6',
                 '-p', f'max_future_s:={future_tolerance}', '-p', f'health_publish_hz:={health_hz}'],
                stdout=log, stderr=log, start_new_session=True)
        # Wait for the actual endpoint in one bounded context, not a daemon cache or
        # a sequence of fresh CLI nodes with a too-short graph discovery window.
        got = services.get(NODE, 'max_measurement_age_s')
        assert type(got) is float and got == 0.6, (got, (tmp_path / 'node.log').read_text())
        assert child.poll() is None
        assert services.get(NODE, 'max_future_s') == future_tolerance
        assert services.get(NODE, 'health_publish_hz') == health_hz
        for name in READ_ONLY:
            result = services.set(NODE, name, 0.75 if name.endswith('_s') else 17.0)
            assert result.successful is False and 'read-only' in result.reason, (name, result)
        assert services.get(NODE, 'max_measurement_age_s') == 0.6
        # Unlisted wiring parameters remain settable: no blanket read-only change.
        result = services.set(NODE, 'require_custom_msg', False)
        assert result.successful is True, result.reason
    finally:
        services.close()
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=3)
