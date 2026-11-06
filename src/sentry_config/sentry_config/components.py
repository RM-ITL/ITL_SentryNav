"""Shared component bindings; all runtime defaults live in root config/."""
import copy
from collections.abc import Mapping

from .layout import component_defaults


class _InstalledDefaults(Mapping):
    """Compatibility view for leaf launches; never falls back to a source tree."""
    def __getitem__(self, role):
        return component_defaults()[role]

    def __iter__(self):
        return iter(("sensor", "livox", "pose"))

    def __len__(self):
        return 3


DEFAULTS = _InstalledDefaults()


# 构造期只读参数白名单（P4）：C++ 节点以 read_only 描述符声明这些参数，冷启动
# 覆盖照常生效、运行 set 明确拒绝；这里集中声明供 entry 溯源标注，不改变数值。
READ_ONLY_EFFECT = "restart_node; runtime set rejected"
READ_ONLY_PARAMETERS = {
    "sensor": frozenset((
        "max_measurement_age_s", "max_future_s", "max_scan_span_s",
        "expected_cloud_hz", "expected_imu_hz", "min_cloud_hz", "min_imu_hz",
        "window_s", "health_publish_hz",
    )),
    "pose": frozenset(("lio_timeout_s",)),
}


def component_parameters(role, tuning=None, overrides=None, *, defaults=None):
    values = copy.deepcopy((defaults if defaults is not None else DEFAULTS)[role])
    if role == "pose":
        values.update(tuning.node_parameters("pose_adapter"))
    for key, value in (overrides or {}).items():
        if key not in values or type(value) is not type(values[key]):
            raise ValueError("Unknown/type-mismatched component parameter: " + key)
        values[key] = value
    return values
