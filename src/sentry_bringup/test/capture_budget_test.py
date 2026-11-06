"""A slow service leaves one unresolved request; capture must stop rather than retry."""
import threading
import time
import pytest


def test_pending_timeout_stops_before_any_other_service(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "220")
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rcl_interfaces.srv import GetParameters, ListParameters
    from sentry_config.plan import RunPlan
    from sentry_bringup.capture import capture

    context = Context()
    rclpy.init(args=[], context=context)
    node = rclpy.create_node("slow", context=context, start_parameter_services=False)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    calls = []

    def respond(request, response):
        calls.append(time.monotonic())
        time.sleep(1.0)
        return response

    service = node.create_service(GetParameters, "/slow/get_parameters", respond)

    def list_parameters(request, response):
        response.result.names = ["value"]
        return response

    listing = node.create_service(ListParameters, "/slow/list_parameters", list_parameters)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    p = lambda fqn: dict(
        package="test",
        executable="test",
        nodes={fqn: {"value": 1.0}},
        arguments=[],
        remappings=[],
        provenance={},
    )
    plan = RunPlan(
        dict(
            schema_version=1,
            entry="test",
            scope="test",
            policy="test",
            mode="source_preview",
            processes={"a_slow": p("/slow"), "b_unvisited": p("/unvisited")},
            inputs={},
            unresolved=[],
        )
    )
    try:
        started = time.monotonic()
        result = capture(plan, timeout=0.2, total_timeout=3.0)
        assert time.monotonic() - started < 2.0
        assert len(calls) == 1
        assert len(result["nodes"]) == 1
        assert "Pending request timed out" in result["errors"][0]["error"]
    finally:
        executor.shutdown(timeout_sec=3)
        node.destroy_node()
        context.shutdown()
        thread.join(timeout=3)


def test_shared_query_lease_prevents_overlapping_capture(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "220")
    from sentry_config.query_lease import acquire, release
    from sentry_bringup.capture import capture

    lease = acquire()
    assert lease is not None
    try:
        # No plan or ROS access is needed when ownership cannot be acquired.
        result = capture(None, total_timeout=0.1)
        assert result["errors"] and not result["nodes"]
    finally:
        release(lease)
