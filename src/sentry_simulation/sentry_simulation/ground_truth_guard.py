# pyright: reportMissingImports=false, reportAttributeAccessIssue=false

"""Gazebo 真值的新鲜度守卫。所有依赖 `/sim/odometry_gt` 的判据都必须经过它。

## 为什么需要这个模块

`/sim/odometry_gt` 的 `ros_gz_bridge` **会中途断开**（2026-08-08 实测：LIO 发散那轮
ROS 侧已停发，而 Gazebo 内部 `ign topic -e -t /odometry_gt` 仍正常）。而该话题是
`transient_local`：bridge 断了之后 `ros2 topic echo` 和 rclpy 订阅**仍会拿到最后一条
缓存**，不报错、不抛异常。

后果：判据把陈旧位姿当成当前真值，算出的位移是假的。排查时实测两次采样相隔 19 分钟、
真值逐位完全相同才发现。这类失效**会让判据静默通过**——比失败危险得多：

- `verify_safety_gate` 阶段 2 断言"真值位移 = 0"，而陈旧缓存天然满足它
- `verify_gimbal_decoupling` / `verify_motion_chain` 的尺度判据分母会变成 0 或极小值
- `verify_obstacle_avoidance` 的绕行量、净空全部失真

## 判定规则

用**到达时刻**（`node.now()` 采样）而不是 `header.stamp`：这里判的是"bridge 还在转发吗"，
而 `header.stamp` 来自 Gazebo 内部时钟，即使 bridge 断了、缓存里那条消息的戳也不会变旧
到能被识别——它就是当时的正确戳。到达时刻才能反映"我最后一次真的收到是多久以前"。

同时保留 `header.stamp` 单调性检查：Gazebo reset 会让戳回退，此时旧缓存必须作废。

## 用法

    guard = GroundTruthGuard(node)
    node.create_subscription(Odometry, "/sim/odometry_gt", guard.observe, qos)
    ...
    ok, why = guard.check()
    if not ok:
        failures.append(why)     # 判据必须 FAIL，不能静默用旧值
"""

import math

# bridge 正常时该话题 50 Hz。1.0 s 相当于漏掉 50 帧，足以区分"偶发抖动"与"已断开"。
DEFAULT_MAX_AGE_S = 1.0


def is_fresh_age(age_s: float, max_age_s: float) -> bool:
    """与速度链 `isFreshAge` 同一套语义：有限、非负、不超上限。

    负 age 表示消息来自当前时钟的未来，`/clock` 回拨后的旧纪元缓存就是这样。
    """
    return (
        math.isfinite(age_s)
        and math.isfinite(max_age_s)
        and max_age_s >= 0.0
        and 0.0 <= age_s <= max_age_s
    )


class GroundTruthGuard:
    """跟踪真值话题的到达情况，供判据在读取位姿前后校验。"""

    def __init__(self, node, max_age_s: float = DEFAULT_MAX_AGE_S,
                 topic: str = "/sim/odometry_gt") -> None:
        self._node = node
        self._max_age_s = max_age_s
        self._topic = topic
        self._count = 0
        self._last_arrival = None
        self._last_stamp_ns = None
        self._rewind_seen = False

    def observe(self, msg) -> None:
        """订阅回调。只记账，不做判定 —— 判定发生在 check()。"""
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if self._last_stamp_ns is not None and stamp_ns < self._last_stamp_ns:
            # Gazebo reset：戳回退，之前累积的位移不再可比。
            self._rewind_seen = True
        self._last_stamp_ns = stamp_ns
        self._last_arrival = self._node.get_clock().now()
        self._count += 1

    @property
    def count(self) -> int:
        return self._count

    def age_s(self) -> float:
        """距上次真正收到消息的秒数；从未收到时为 inf。"""
        if self._last_arrival is None:
            return float("inf")
        delta = self._node.get_clock().now() - self._last_arrival
        return delta.nanoseconds * 1e-9

    def check(self) -> tuple[bool, str]:
        """返回 (是否可信, 失败原因)。判据必须在用位移下结论前调用。"""
        if self._count == 0:
            return False, (
                f"从未收到 {self._topic}；ros_gz_bridge 可能未启动。"
                f"绕过 bridge 直接确认 Gazebo 侧：ign topic -e -t /odometry_gt -n 1"
            )
        if self._rewind_seen:
            return False, (
                f"{self._topic} 的 header.stamp 出现回退（Gazebo reset？），"
                "本轮累积的位移不可比，需重启后重跑"
            )
        age = self.age_s()
        if not is_fresh_age(age, self._max_age_s):
            return False, (
                f"{self._topic} 已 {age:.1f} s 没有新消息（上限 {self._max_age_s:.1f} s）"
                f"——ros_gz_bridge 中途断开。该话题是 transient_local，订阅端仍能读到"
                "**陈旧缓存**且不报错，因此本轮位移不可信。"
                "绕过 bridge 确认：ign topic -e -t /odometry_gt -n 1"
            )
        return True, ""

    def describe(self) -> str:
        """一行诊断，供判据在成功路径上也打印出来。"""
        if self._count == 0:
            return f"{self._topic}: 无消息"
        return f"{self._topic}: {self._count} 条，最后一条 {self.age_s():.2f} s 前"
