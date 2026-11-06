"""Pure shared execution-node parameter bindings; numeric defaults remain in config/."""
from .legacy_schema import BINDINGS, validate_value


STRUCTURAL_DEFAULTS = {
    'adapter': dict(use_sim_time=False, source_frame='fake_yaw_base', target_frame='big_yaw_link'),
    'gate': dict(use_sim_time=False, enabled=True, startup_inhibit=False,
                 require_sensor_health=True, require_localization_status=True,
                 require_frame_status=True, require_bridge_status=False,
                 require_terrain=False, terrain_frame='odom'),
    'bridge': dict(use_serial=False, mock_serial=True, device_name='/dev/gimbal',
                   decision_default_permit=False, publish_gimbal_frame_feedback=True),
}


def execution_parameters(group, config, overrides=None):
    values = {**STRUCTURAL_DEFAULTS[group], **config.node_parameters(group)}
    for name, value in (overrides or {}).items():
        if name not in values or type(value) is not type(values[name]):
            raise ValueError('Unknown or incorrectly typed execution parameter: ' + name)
        if name in BINDINGS[group]:
            validate_value(BINDINGS[group][name], value)
        elif isinstance(value, str) and (not value or '$(' in value):
            raise ValueError('Invalid structural value: ' + name)
        values[name] = value
    return values
