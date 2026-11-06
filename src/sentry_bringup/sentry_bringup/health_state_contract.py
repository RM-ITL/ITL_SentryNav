"""Pure readiness rules for HealthState v1; diagnostic prose is never a reason code.

Constants mirror the generated ROS interface and are checked against it in tests,
allowing static readiness evaluation without importing ROS or creating a node.
"""

import math


SCHEMA_VERSION = 1
COMPONENT_SENSOR = 1
COMPONENT_LOCALIZATION = 2
COMPONENT_ADAPTER = 3
COMPONENT_GATE = 4
COMPONENT_BRIDGE = 5
INPUT_UNAVAILABLE = 1
INPUT_STALE = 2
INPUT_INVALID = 4
TF_MISSING = 8
TF_STALE = 16
COMMAND_STALE = 32
COMMAND_INVALID = 64
RECOVERY_HOLD = 128
STARTUP_INHIBIT = 256
BYPASS = 512
SPEED_LIMITED = 1024
SOURCE_MISSING = 2048
SOURCE_STALE = 4096
SOURCE_UNHEALTHY = 8192
LOCALIZATION_DIVERGED = 16384
MOCK_LINK = 32768
PORT_CLOSED = 65536
PROTOCOL_MISMATCH = 131072
LINK_TIMEOUT = 262144
LOWER_COMMAND_TIMEOUT = 524288
NO_REQUIRED_SOURCES = 1048576
UNKNOWN_FAULT = 2147483648
SOURCE_SENSOR = 1
SOURCE_LOCALIZATION = 2
SOURCE_ADAPTER = 4
SOURCE_BRIDGE = 8
SOURCE_TERRAIN = 16
SOURCE_TERRAIN_EXT = 32

COMPANIONS = {
    '/sensor/mid360/health': COMPONENT_SENSOR,
    '/localization/status': COMPONENT_LOCALIZATION,
    '/sentry_frame_adapter/status': COMPONENT_ADAPTER,
    '/safety_gate/status': COMPONENT_GATE,
    '/sentry_bridge/status': COMPONENT_BRIDGE,
}
FIELDS = ('schema_version', 'component', 'healthy', 'degraded', 'flags',
          'required_sources', 'missing_sources', 'stale_sources', 'unhealthy_sources',
          'source_frame', 'target_frame')
ALLOWED = {
    COMPONENT_SENSOR: INPUT_UNAVAILABLE | INPUT_STALE | INPUT_INVALID,
    COMPONENT_LOCALIZATION: INPUT_UNAVAILABLE | INPUT_STALE | INPUT_INVALID | TF_MISSING | LOCALIZATION_DIVERGED,
    COMPONENT_ADAPTER: TF_MISSING | TF_STALE | COMMAND_STALE,
    COMPONENT_GATE: COMMAND_STALE | COMMAND_INVALID | RECOVERY_HOLD | STARTUP_INHIBIT | BYPASS |
                    SPEED_LIMITED | SOURCE_MISSING | SOURCE_STALE | SOURCE_UNHEALTHY | NO_REQUIRED_SOURCES,
    COMPONENT_BRIDGE: INPUT_INVALID | MOCK_LINK | PORT_CLOSED | PROTOCOL_MISMATCH | LINK_TIMEOUT | LOWER_COMMAND_TIMEOUT,
}


def valid_transport(state, component, limits=None):
    if limits is None or len(limits) != 2:
        return False
    minimum_hz, maximum_age = limits
    if (type(minimum_hz) not in (float, int) or type(maximum_age) not in (float, int) or
            not math.isfinite(minimum_hz) or not math.isfinite(maximum_age) or
            minimum_hz < 0 or maximum_age < 0):
        return False
    if (type(state.get('发布者数')) is not int or state['发布者数'] != 1 or
            type(state.get('数量')) is not int or state['数量'] < 2 or
            type(state.get('回退次数')) is not int or state['回退次数'] != 0 or state.get('合法') is not True):
        return False
    for name in ('接收年龄', '测量年龄', '频率'):
        value = state.get(name)
        if type(value) not in (int, float) or not math.isfinite(value):
            return False
    return (0 <= state['接收年龄'] <= maximum_age and 0 <= state['测量年龄'] <= maximum_age and
            state['频率'] >= minimum_hz)


def valid_state(state, component):
    if not isinstance(state, dict) or component not in ALLOWED:
        return False
    if (type(state.get('schema_version')) is not int or state['schema_version'] != SCHEMA_VERSION or
            type(state.get('component')) is not int or state['component'] != component or
            type(state.get('flags')) is not int or state['flags'] < 0 or state['flags'] & ~ALLOWED[component] or
            type(state.get('healthy')) is not bool or type(state.get('degraded')) is not bool):
        return False
    flags = state['flags']
    for name in ('required_sources', 'missing_sources', 'stale_sources', 'unhealthy_sources'):
        if type(state.get(name)) is not int or not 0 <= state[name] <= 63:
            return False
    required, missing, stale, unhealthy = (state[name] for name in (
        'required_sources', 'missing_sources', 'stale_sources', 'unhealthy_sources'))
    if component == COMPONENT_GATE:
        if (missing & stale or missing & unhealthy or stale & unhealthy or
                (missing | stale | unhealthy) & ~required):
            return False
        if any(bool(flags & flag) != bool(mask) for flag, mask in (
                (SOURCE_MISSING, missing), (SOURCE_STALE, stale), (SOURCE_UNHEALTHY, unhealthy))):
            return False
        if bool(flags & NO_REQUIRED_SOURCES) != (required & 15 == 0):
            return False
        command_safe = not flags & (COMMAND_STALE | COMMAND_INVALID)
        allowed = bool(flags & BYPASS) or not flags & (
            RECOVERY_HOLD | SOURCE_MISSING | SOURCE_STALE | SOURCE_UNHEALTHY | NO_REQUIRED_SOURCES)
        expected_healthy = bool(command_safe and allowed and not flags & STARTUP_INHIBIT)
        if flags & SPEED_LIMITED and not expected_healthy:
            return False
    else:
        if required or missing or stale or unhealthy:
            return False
        if component == COMPONENT_ADAPTER and flags & TF_MISSING and flags & TF_STALE:
            return False
        if component == COMPONENT_BRIDGE and flags & MOCK_LINK and flags != MOCK_LINK:
            return False
        expected_healthy = flags == 0
    if state['healthy'] != expected_healthy or state['degraded'] == expected_healthy:
        return False
    if component == COMPONENT_ADAPTER:
        if state.get('source_frame') != 'fake_yaw_base' or state.get('target_frame') != 'big_yaw_link':
            return False
    elif state.get('source_frame') != '' or state.get('target_frame') != '':
        return False
    return True


def compatible_state(data, component, limits=None):
    """Presence of a companion commits this observation to strict new validation."""
    state = data.get('结构状态')
    if not valid_state(state, component) or not valid_transport(state, component, limits):
        return None
    if component == COMPONENT_BRIDGE:
        expected = data.get('串口模式') is True and data.get('在线') is True and data.get('降级') is False
        if data.get('桥接模式') != (2 if state['flags'] & MOCK_LINK else 1):
            return None
        if expected != state['healthy'] or data.get('降级') != state['degraded']:
            return None
    elif data.get('健康') is not state['healthy']:
        return None
    if component == COMPONENT_ADAPTER:
        flags = state['flags']
        if (data.get('缺失') is not bool(flags & TF_MISSING) or data.get('重复') is not False or
                data.get('过期') is not bool(flags & (TF_STALE | COMMAND_STALE)) or
                data.get('源坐标系') != state['source_frame'] or data.get('目标坐标系') != state['target_frame']):
            return None
    elif data.get('降级') is not state['degraded']:
        return None
    return state


def adapter_state(data, limits=None):
    state = compatible_state(data, COMPONENT_ADAPTER, limits)
    if state is None:
        return None
    if state['flags'] == 0:
        return '健康'
    if state['flags'] == COMMAND_STALE:
        return '等待导航命令'
    return None


def gate_state(data, adapter, startup_held, adapter_readiness, limits=None):
    state = compatible_state(data, COMPONENT_GATE, limits)
    if state is None:
        return None
    flags = state['flags']
    if bool(flags & STARTUP_INHIBIT) != bool(startup_held):
        return None
    flags &= ~STARTUP_INHIBIT
    adapter_status = adapter_readiness(adapter)
    if adapter_status == '健康' and flags in (0, SPEED_LIMITED):
        return '健康'
    if (adapter_status == '等待导航命令' and flags == SOURCE_UNHEALTHY and
            state['unhealthy_sources'] == SOURCE_ADAPTER):
        return '等待导航命令'
    return None
