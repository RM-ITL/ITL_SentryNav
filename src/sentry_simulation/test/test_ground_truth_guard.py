"""`GroundTruthGuard` 的纯函数与状态机测试，不需要 ROS 运行时。"""

import math

import pytest

from sentry_simulation.ground_truth_guard import GroundTruthGuard, is_fresh_age


class _FakeDuration:
    def __init__(self, nanoseconds: int) -> None:
        self.nanoseconds = nanoseconds


class _FakeTime:
    def __init__(self, nanoseconds: int) -> None:
        self._ns = nanoseconds

    def __sub__(self, other: "_FakeTime") -> _FakeDuration:
        return _FakeDuration(self._ns - other._ns)


class _FakeClock:
    def __init__(self) -> None:
        self.ns = 0

    def now(self) -> _FakeTime:
        return _FakeTime(self.ns)


class _FakeNode:
    def __init__(self) -> None:
        self._clock = _FakeClock()

    def get_clock(self) -> _FakeClock:
        return self._clock

    def advance(self, seconds: float) -> None:
        self._clock.ns += int(seconds * 1e9)


class _FakeStamp:
    def __init__(self, sec: int, nanosec: int = 0) -> None:
        self.sec = sec
        self.nanosec = nanosec


class _FakeHeader:
    def __init__(self, stamp: _FakeStamp) -> None:
        self.stamp = stamp


class _FakeOdom:
    def __init__(self, sec: int, nanosec: int = 0) -> None:
        self.header = _FakeHeader(_FakeStamp(sec, nanosec))


def test_freshness_rejects_future_and_invalid_ages():
    assert is_fresh_age(0.0, 1.0)
    assert is_fresh_age(1.0, 1.0)
    assert not is_fresh_age(1.001, 1.0)
    assert not is_fresh_age(-0.001, 1.0)
    assert not is_fresh_age(float("nan"), 1.0)
    assert not is_fresh_age(float("inf"), 1.0)


def test_no_message_is_rejected_with_ign_topic_hint():
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    ok, why = guard.check()
    assert not ok
    # 提示必须给出绕过 bridge 的办法，否则读者只会以为 Gazebo 挂了。
    assert "ign topic" in why


def test_fresh_message_is_accepted():
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    guard.observe(_FakeOdom(1))
    node.advance(0.1)
    ok, why = guard.check()
    assert ok, why
    assert guard.count == 1


# 核心用例：bridge 断开后订阅端仍持有 transient_local 缓存，
# 只看"有没有数据"永远发现不了；必须看**到达时刻**。
def test_stale_cache_after_bridge_drop_is_rejected():
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    guard.observe(_FakeOdom(1))
    node.advance(19 * 60)  # 实测踩到的场景：两次采样相隔 19 分钟
    ok, why = guard.check()
    assert not ok
    assert "陈旧缓存" in why
    assert guard.count == 1  # 计数没变 —— 正是"有缓存但没新消息"


def test_stamp_rewind_invalidates_the_run():
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    guard.observe(_FakeOdom(100))
    node.advance(0.02)
    guard.observe(_FakeOdom(5))  # Gazebo reset
    node.advance(0.02)
    ok, why = guard.check()
    assert not ok
    assert "回退" in why


def test_rewind_is_sticky_even_after_fresh_messages():
    """回退一旦发生，本轮累积位移就不可比 —— 不能被后续新消息掩盖。"""
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    guard.observe(_FakeOdom(100))
    guard.observe(_FakeOdom(5))
    for sec in range(6, 12):
        node.advance(0.02)
        guard.observe(_FakeOdom(sec))
    ok, _ = guard.check()
    assert not ok


def test_age_is_measured_from_arrival_not_header_stamp():
    """header.stamp 来自 Gazebo 内部时钟；bridge 断了它也不会变旧，只有到达时刻会。"""
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    guard.observe(_FakeOdom(1000))  # 一个"很新"的戳
    node.advance(5.0)
    assert guard.age_s() == pytest.approx(5.0)
    ok, _ = guard.check()
    assert not ok


def test_custom_max_age_is_honoured():
    node = _FakeNode()
    guard = GroundTruthGuard(node, max_age_s=3.0)
    guard.observe(_FakeOdom(1))
    node.advance(2.5)
    assert guard.check()[0]
    node.advance(1.0)
    assert not guard.check()[0]


def test_describe_reports_count_and_age():
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    assert "无消息" in guard.describe()
    guard.observe(_FakeOdom(1))
    node.advance(0.25)
    text = guard.describe()
    assert "1 条" in text
    assert "0.25" in text


def test_nanosecond_component_participates_in_rewind_detection():
    node = _FakeNode()
    guard = GroundTruthGuard(node)
    guard.observe(_FakeOdom(5, 900_000_000))
    guard.observe(_FakeOdom(5, 100_000_000))
    assert not guard.check()[0]


def test_age_is_infinite_before_first_message():
    guard = GroundTruthGuard(_FakeNode())
    assert math.isinf(guard.age_s())
