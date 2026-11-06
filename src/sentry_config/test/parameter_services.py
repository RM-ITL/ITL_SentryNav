"""Test-only bounded parameter services; no ros2 CLI daemon/global context."""
import os
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rcl_interfaces.srv import GetParameters, SetParameters


class ParameterServices:
    def __init__(self):
        self.context = Context()
        rclpy.init(args=[], context=self.context)
        self.node = Node('pipeline_parameter_test_' + str(os.getpid()), context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.clients = {}

    def call(self, kind, path, request, timeout=10.0):
        key = (kind, path)
        if key not in self.clients:
            self.clients[key] = self.node.create_client(kind, path)
        client = self.clients[key]
        deadline = time.monotonic() + timeout
        assert client.wait_for_service(timeout_sec=timeout), 'Parameter service missing: ' + path
        future = client.call_async(request)
        self.executor.spin_until_future_complete(future, timeout_sec=max(0.0, deadline - time.monotonic()))
        assert future.done() and time.monotonic() <= deadline, 'Parameter service timed out: ' + path
        response = future.result()
        assert response is not None, 'Empty parameter response: ' + path
        return response

    def get(self, node, name):
        response = self.call(GetParameters, node + '/get_parameters', GetParameters.Request(names=[name]))
        assert len(response.values) == 1
        return parameter_value_to_python(response.values[0])

    def set(self, node, name, value):
        request = SetParameters.Request(parameters=[Parameter(name, value=value).to_parameter_msg()])
        response = self.call(SetParameters, node + '/set_parameters', request)
        assert len(response.results) == 1
        return response.results[0]

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
