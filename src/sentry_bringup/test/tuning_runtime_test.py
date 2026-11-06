"""Real parameter services of installed nodes; isolated localhost domain, mock bridge, no commands."""
import os
from pathlib import Path
import signal
import subprocess
import uuid

import pytest
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter, parameter_value_to_python
from rcl_interfaces.srv import DescribeParameters, GetParameters, SetParametersAtomically
from sentry_config import resolve
from sentry_config.core import value_text

NODES = {
    "adapter": ("sentry_frame_adapter", "cmd_vel_adapter_node"),
    "gate": ("sentry_frame_adapter", "safety_gate_node"),
    "bridge": ("sentry_bridge", "sentry_bridge_node"),
    "pose_adapter": ("sentry_localization", "pose_adapter_node"),
}


@pytest.mark.parametrize("group", NODES)
def test_migrated_construction_parameters_are_read_only(tmp_path, monkeypatch, group):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "221")
    package, executable = NODES[group]
    binary = Path(get_package_prefix(package)) / "lib" / package / executable
    expected = resolve("first_trial").node_parameters(group)
    namespace = "/tuning_test_" + uuid.uuid4().hex[:12]
    arguments = [argument for name, value in expected.items() for argument in ("-p", name + ":=" + value_text(value))]
    # Bridge remains mock and no test publishes motion, health, or TF.
    if group == "bridge":
        arguments += ["-p", "use_serial:=false", "-p", "mock_serial:=true"]
    if group == "gate":
        arguments += ["-p", "startup_inhibit:=true"]
    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node("client", namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    child = None
    try:
        with (tmp_path / (group + ".log")).open("w") as log:
            child = subprocess.Popen([str(binary), "--ros-args", "-r", "__ns:=" + namespace,
                                      "-r", "__node:=" + group, *arguments],
                                     stdout=log, stderr=log, start_new_session=True)
        def call(service_type, suffix, request):
            client = node.create_client(service_type, namespace + "/" + group + "/" + suffix)
            try:
                assert client.wait_for_service(timeout_sec=5), (group, child.poll())
                future = client.call_async(request)
                executor.spin_until_future_complete(future, timeout_sec=3)
                assert future.done() and future.exception() is None
                return future.result()
            finally:
                node.destroy_client(client)

        def read(names):
            response = call(GetParameters, "get_parameters", GetParameters.Request(names=names))
            return {name: parameter_value_to_python(value) for name, value in zip(names, response.values)}

        names = list(expected)
        actual = read(names)
        assert actual == expected
        descriptors = call(DescribeParameters, "describe_parameters", DescribeParameters.Request(names=names)).descriptors
        assert len(descriptors) == len(names) and all(d.read_only for d in descriptors)
        for name, value in expected.items():
            changed = not value if type(value) is bool else value + 1
            response = call(SetParametersAtomically, "set_parameters_atomically",
                SetParametersAtomically.Request(parameters=[Parameter(name, value=changed).to_parameter_msg()]))
            assert not response.result.successful, (group, name, response.result.reason)
        assert read(names) == expected
        if group == "gate":
            for value in (False, True):
                response = call(SetParametersAtomically, "set_parameters_atomically",
                    SetParametersAtomically.Request(parameters=[Parameter("startup_inhibit", value=value).to_parameter_msg()]))
                assert response.result.successful
                assert read(["startup_inhibit"])["startup_inhibit"] is value
        assert child.poll() is None
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=3)
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
