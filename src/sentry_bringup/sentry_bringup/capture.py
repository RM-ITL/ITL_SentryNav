"""Explicit bounded parameter capture: at most one pending service call, no retries after timeout."""
import time
from .attempt import verify_receipt, host_identity
from sentry_config.plan import receipt_roles


def _capture(plan, *, receipt=None, timeout=3.0, total_timeout=60.0, roles=None):
    if not 0 < timeout <= 30 or not 0 < total_timeout <= 300:
        raise ValueError("Invalid capture budgets")
    deadline = time.monotonic() + total_timeout
    data = plan.document
    selected = set(roles or data["processes"])
    if not selected <= data["processes"].keys():
        raise ValueError("Unknown capture roles")
    result = dict(
        schema_version=1,
        nodes=[],
        errors=[],
        identity={},
        phase="unknown",
        collector=host_identity(),
        clock_rewinds=0,
    )
    last_wall = time.time_ns()
    try:
        if receipt:
            result["identity"] = verify_receipt(receipt, plan)
            result["phase"] = result["identity"]["phase"]
            owned = receipt_roles(plan, result["identity"])
            if not selected <= owned:
                raise ValueError("Requested roles are outside the receipt stage: "
                                 + ", ".join(sorted(selected - owned)))
        if time.monotonic() >= deadline:
            raise TimeoutError("Receipt verification consumed the capture budget")
    except (OSError, ValueError, KeyError) as error:
        result["errors"].append(dict(kind="incomplete", error=str(error)))
        return result
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import parameter_value_to_python
    from rcl_interfaces.srv import GetParameters, ListParameters
    from lifecycle_msgs.srv import GetState
    from sentry_config.ros_yaml import parameter_type

    context = Context()
    node = None
    executor = None
    rclpy.init(args=[], context=context)
    try:
        node = rclpy.create_node("sentry_plan_capture", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        if data.get("request", {}).get("entry") in ("simulation", "production_sim"):
            from rosgraph_msgs.msg import Clock
            from rclpy.qos import qos_profile_sensor_data

            last_ros = [None]

            def clock(message):
                stamp = message.clock.sec * 10 ** 9 + message.clock.nanosec
                if last_ros[0] is not None and stamp < last_ros[0]:
                    result["clock_rewinds"] += 1
                last_ros[0] = stamp

            node.create_subscription(Clock, "/clock", clock, qos_profile_sensor_data)

        def request(service, path, message):
            nonlocal last_wall
            request_deadline = min(deadline, time.monotonic() + timeout)
            remaining = request_deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Global capture deadline")
            client = node.create_client(service, path)
            try:
                if not client.wait_for_service(timeout_sec=remaining):
                    raise TimeoutError("Service unavailable: " + path)
                remaining = request_deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Global capture deadline")
                future = client.call_async(message)
                executor.spin_until_future_complete(future, timeout_sec=remaining)
                if not future.done():
                    raise TimeoutError("Pending request timed out; capture terminated: " + path)
                if time.monotonic() >= request_deadline:
                    raise TimeoutError("Request completed after the capture deadline: " + path)
                now = time.time_ns()
                if now < last_wall:
                    result["clock_rewinds"] += 1
                last_wall = now
                return future.result()
            finally:
                node.destroy_client(client)

        # Bounded discovery without starting a daemon.
        discovery = min(deadline, time.monotonic() + max(1.0, timeout))
        wanted = [
            n for role, p in data["processes"].items() if role in selected for n in p["nodes"]
        ]
        while True:
            executor.spin_once(timeout_sec=0.05)
            graph = [
                ("/" + ns.strip("/") + "/" + name).replace("//", "/")
                for name, ns in node.get_node_names_and_namespaces()
            ]
            if any(graph.count(n) > 1 for n in wanted):
                raise ValueError("Duplicate observed FQN")
            if all(graph.count(n) == 1 for n in wanted) or time.monotonic() >= discovery:
                break
        for role, p in data["processes"].items():
            if role not in selected:
                continue
            for fqn, values in p["nodes"].items():
                if graph.count(fqn) != 1:
                    raise ValueError("Missing node FQN after bounded discovery: " + fqn)
                row = dict(
                    fqn=fqn,
                    parameters={},
                    interval={"start_ns": time.monotonic_ns(), "wall_start_ns": time.time_ns()},
                    lifecycle_before=None,
                    lifecycle_after=None,
                )
                result["nodes"].append(row)
                lifecycle = data.get("lifecycle", {}).get(fqn, False)
                if lifecycle:
                    row["lifecycle_before"] = request(
                        GetState, fqn + "/get_state", GetState.Request()
                    ).current_state.id
                names = list(dict.fromkeys([*values, *data.get("defaults", {}).get(fqn, {})]))
                listed = request(
                    ListParameters, fqn + "/list_parameters", ListParameters.Request(depth=0)
                )
                declared = set(listed.result.names)
                row["undeclared"] = [name for name in names if name not in declared]
                row["declared_names"] = sorted(declared)
                names = [name for name in names if name in declared]
                response = request(
                    GetParameters, fqn + "/get_parameters", GetParameters.Request(names=names)
                )
                if len(response.values) != len(names):
                    raise ValueError("Parameter response length mismatch")
                for name, value in zip(names, response.values):
                    if value.type == 0:
                        continue
                    actual = parameter_value_to_python(value)
                    try:
                        kind = parameter_type(actual)
                    except ValueError:
                        from .readiness_policy import json_safe

                        kind = "unsupported"
                        actual = json_safe(actual)
                    row["parameters"][name] = dict(type=kind, value=actual)
                if lifecycle:
                    row["lifecycle_after"] = request(
                        GetState, fqn + "/get_state", GetState.Request()
                    ).current_state.id
                row["interval"]["end_ns"] = time.monotonic_ns()
                row["interval"]["wall_end_ns"] = time.time_ns()
        graph_after = [
            ("/" + ns.strip("/") + "/" + name).replace("//", "/")
            for name, ns in node.get_node_names_and_namespaces()
        ]
        result["graph_before"] = graph
        result["graph_after"] = graph_after
        if any(graph_after.count(name) != 1 for name in wanted):
            raise ValueError("Graph changed/duplicated during capture")
        if result["clock_rewinds"]:
            raise ValueError("Clock rewind observed during capture")
        if receipt:
            after = verify_receipt(receipt, plan)
            if after != result["identity"]:
                raise ValueError("Receipt changed during capture")
            if time.monotonic() >= deadline:
                raise TimeoutError("Global capture deadline")
            result["identity"]["verified"] = True
    except (Exception, KeyboardInterrupt) as error:
        result["errors"].append(
            dict(kind="incomplete", error=type(error).__name__ + ": " + str(error))
        )
    finally:
        if executor:
            executor.shutdown()
        if node:
            node.destroy_node()
        if context.ok():
            context.shutdown()
    return result


def capture(plan, **options):
    """Do not add a new full capture on top of readiness or a recorder batch."""
    from sentry_config.query_lease import acquire, release

    budget = options.get("total_timeout", 60.0)
    if not 0 < budget <= 300:
        raise ValueError("Invalid capture budget")
    started = time.monotonic()
    lease = acquire(timeout=budget)
    if lease is None:
        return dict(
            schema_version=1,
            nodes=[],
            identity={},
            phase="unknown",
            errors=[dict(kind="incomplete", error="Another parameter query owns this ROS domain")],
        )
    options["total_timeout"] = budget - (time.monotonic() - started)
    try:
        if options["total_timeout"] <= 0:
            return dict(
                schema_version=1,
                nodes=[],
                identity={},
                phase="unknown",
                errors=[
                    dict(kind="incomplete", error="Query ownership consumed the capture budget")
                ],
            )
        return _capture(plan, **options)
    finally:
        release(lease)
