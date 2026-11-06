"""Registered launch actions consuming the same fixed plan inspected by the CLI."""
from pathlib import Path
from sentry_config.plan import load_bundle
from sentry_config.resources import bind_values
from .entry import validate_entry, role_set, ROLES
from .attempt import Attempt


def emit_entry(bundle, attempt_dir, stage=None):
    plan = validate_entry(load_bundle(bundle), installed=True, stage=stage)
    data = plan.document
    if stage is not None and stage not in set(data["stages"].values()):
        raise ValueError("Unknown stage")
    from launch.actions import RegisterEventHandler, EmitEvent, TimerAction
    from launch.event_handlers import OnProcessStart, OnProcessExit
    from launch.events import Shutdown
    from launch_ros.actions import Node

    delayed_simulation = data['request']['entry'] in ('simulation', 'production_sim') and (
        stage is None or stage == 'initial')
    delays = {}
    if delayed_simulation:
        from sentry_config.layout import simulation_runtime
        delays = simulation_runtime(Path(bundle) / 'resources/simulation_runtime')['launch_delays']

    attempt = Attempt(bundle, attempt_dir, stage)
    actions = []
    # Registry order, never JSON key order, defines the original launch order.
    for role in role_set(data["request"]):
        if stage is not None and data["stages"][role] != stage:
            continue
        p = data["processes"][role]
        fqn = ROLES[role][2]
        action = Node(
            package=p["package"],
            executable=p["executable"],
            name=fqn.lstrip("/"),
            output="screen",
            parameters=[str(Path(bundle).absolute() / "parameters" / (role + ".yaml"))],
            arguments=p["arguments"],
            remappings=[tuple(x) for x in p["remappings"]],
        )

        def started(event, context, role=role, nodes=list(p["nodes"])):
            attempt.started(role, event.pid, nodes)
            return []

        def exited(event, context, role=role):
            attempt.exited(role, event.returncode)
            return (
                [] if context.is_shutdown else [EmitEvent(event=Shutdown(reason=role + " exited"))]
            )

        group_actions = [
            RegisterEventHandler(OnProcessStart(target_action=action, on_start=started)),
            RegisterEventHandler(OnProcessExit(target_action=action, on_exit=exited)),
            action,
        ]
        if delayed_simulation:
            group = (
                'description' if role == 'description' else
                'sensor' if role == 'sensor' else
                'localization' if role in ('point_lio', 'pose_adapter', 'map_to_odom') else
                'execution' if role in ('adapter', 'gate', 'sim_executor') else 'navigation')
            actions.append(TimerAction(period=delays[group], actions=group_actions))
        else:
            actions.extend(group_actions)
    return actions
