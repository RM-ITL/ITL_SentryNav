"""Classify gate status from the measured drive window, not a cached pre-drive message."""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GateWindowStatus:
    healthy: bool
    diagnostic: str


def stable_gate_status(samples, end, duration=.5, max_gap=.25):
    selected = [s for s in samples if end-duration <= s[0] <= end]
    if len(selected) < 3:
        raise ValueError('运动末段缺少连续安全门状态')
    stamps = [s[0] for s in selected]
    if (not all(math.isfinite(t) for t in [end, *stamps]) or
            any(b <= a or b-a > max_gap for a, b in zip(stamps, stamps[1:])) or
            stamps[0]-(end-duration) > max_gap or end-stamps[-1] > max_gap):
        raise ValueError('运动末段安全门状态陈旧、回退或存在缺口')
    states = {(healthy, diagnostic) for _, healthy, diagnostic in selected}
    if len(states) != 1:
        raise ValueError(f'运动末段安全门状态仍在变化，不能归类为单一阶段：{sorted(states)}')
    healthy, diagnostic = states.pop()
    return GateWindowStatus(healthy, diagnostic)
