#!/usr/bin/env python3
"""仿真侧的"电控"：把 big_yaw_link 系速度转成底盘系，再交给 Gazebo 的 VelocityControl。

为什么需要这一层
--------------------------------------------------------------------------------
实车的速度链是两级旋转：

    Nav2 (fake_yaw_base 系)
      -> cmd_vel_adapter：v_G = R(θ)ᵀ · v_F      [第一级，本仓代码，被测对象]
      -> /cmd_vel  (big_yaw_link 系)
      -> 电控固件：  v_C = R(φ) · v_G            [第二级，C 板里，φ=云台相对底盘的角]
      -> 逆运动学 -> 轮子

本节点实现的就是第二级。它是**已知正确的参考实现**，作用是让上游 cmd_vel_adapter
的第一级旋转可以被端到端检验：

    v_C = R(φ) · R(θ)ᵀ · v_F

底盘朝向恒定且启动时云台与底盘对齐（仿真 spawn 关节角为 0）时 θ = φ，于是
v_C = v_F —— **车在世界系的运动方向应当与云台角无关**。若 cmd_vel_adapter 把
R(θ)ᵀ 写成 R(θ)，则 v_C = R(2θ)·v_F，云台转 30° 车就偏 60°，一眼可见。
这是当前 `cmd_vel_adapter` 非零 yaw 路径唯一的端到端判据来源。

云台角从哪里读
--------------------------------------------------------------------------------
读 `/sim/joint_states` 里 `chassis_to_big_yaw` 的 position，即 **Gazebo 的关节真值**。

⚠ 不能改读 `/joint_states`（无 `/sim` 前缀）。URDF 里 `big_yaw_joint` 是 continuous，
一旦云台关节出现在 `/joint_states` 上，robot_state_publisher 就会发布
`fake_yaw_base -> big_yaw_link`，与 `pose_adapter` 形成**双 TF owner**，直接违反
红线 3/4。症状是 TF 抖动、时好时坏，极难定位。

⚠ 也不能改从 TF 读 `fake_yaw_base -> big_yaw_link` 的 yaw：那是 pose_adapter 从 LIO
位姿推算出来的 θ，正是被检验的对象。用它做第二级旋转会让判据自证（θ 无论对错都被
原样抵消掉）。第二级必须用独立于定位链的真值。

失效语义
--------------------------------------------------------------------------------
与 cmd_vel_adapter 对齐：拿不到云台角、或输入 cmd_vel 过期时，**输出零速**而不是
沿用旧值。原因是云台角未知时无法正确换系，继续下发会让车朝错误方向走。
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def rotate_big_yaw_to_chassis(vx: float, vy: float, yaw: float) -> tuple[float, float]:
    """执行 v_C = R(yaw) * v_G。"""
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return vx * cos_yaw - vy * sin_yaw, vx * sin_yaw + vy * cos_yaw


def is_fresh_age(age_s: float, timeout_s: float) -> bool:
    """只接受位于 [0, timeout] 内的有限时间差。"""
    return math.isfinite(age_s) and 0.0 <= age_s <= timeout_s


def clock_moved_backwards(now_ns: int, previous_now_ns: int | None) -> bool:
    """检测 ROS 时钟回跳；首次采样不算回跳。"""
    return previous_now_ns is not None and now_ns < previous_now_ns


def limit_planar_velocity(
    previous: tuple[float, float],
    target: tuple[float, float],
    max_accel: float,
    period_s: float,
    emergency_stop: bool = False,
) -> tuple[float, float]:
    """按轴限速；故障停车必须立即返回零速。"""
    if emergency_stop:
        return 0.0, 0.0
    if max_accel <= 0.0:
        return target

    max_delta = max_accel * period_s
    result = []
    for old, wanted in zip(previous, target):
        delta = wanted - old
        if abs(delta) > max_delta:
            wanted = old + math.copysign(max_delta, delta)
        result.append(wanted)
    return result[0], result[1]


class SimChassisExecutor(Node):
    """big_yaw_link 系速度 -> 底盘系速度（模拟电控的第二级旋转）。"""

    def __init__(self) -> None:
        super().__init__("sim_chassis_executor")

        self._input_topic = self.declare_parameter("input_topic", "/cmd_vel_sim").value
        self._output_topic = self.declare_parameter(
            "output_topic", "/cmd_vel_chassis_sim"
        ).value
        self._joint_states_topic = self.declare_parameter(
            "joint_states_topic", "/sim/joint_states"
        ).value
        self._gimbal_joint = self.declare_parameter(
            "gimbal_joint_name", "chassis_to_big_yaw"
        ).value
        self._input_timeout_s = float(
            self.declare_parameter("input_timeout_s", 0.5).value
        )
        self._joint_timeout_s = float(
            self.declare_parameter("joint_timeout_s", 0.5).value
        )
        # 模拟电控的加速度上限。0 = 不限幅（默认，保持换执行器前的行为）。
        # 实车真值需要 benchmark 后回填；在此之前不要假装知道它。
        # 参考量级：pb2025 velocity_smoother max_accel [4.5,4.5,5.0]，
        #           cod [2.5,2.5,3.0] —— 但两者底盘与电控都与本仓不同，不可直接照抄。
        self._max_accel = float(self.declare_parameter("max_accel", 0.0).value)
        publish_rate_hz = float(self.declare_parameter("publish_rate_hz", 50.0).value)
        if (
            not math.isfinite(self._input_timeout_s)
            or self._input_timeout_s < 0.0
            or not math.isfinite(self._joint_timeout_s)
            or self._joint_timeout_s < 0.0
        ):
            raise ValueError("input_timeout_s 与 joint_timeout_s 必须是有限且 >= 0 的数")
        if not math.isfinite(self._max_accel) or self._max_accel < 0.0:
            raise ValueError("max_accel 必须是有限且 >= 0 的数")
        if not math.isfinite(publish_rate_hz) or publish_rate_hz <= 0.0:
            raise ValueError("publish_rate_hz 必须是有限且 > 0 的数")
        self._publish_period_s = 1.0 / publish_rate_hz

        self._latest_cmd = Twist()
        self._last_cmd_time = None
        self._gimbal_yaw = None
        self._last_joint_time = None
        self._last_output = Twist()
        self._last_clock_time_ns = None

        self._pub = self.create_publisher(Twist, self._output_topic, 10)
        self.create_subscription(
            Twist, self._input_topic, self._on_cmd_vel, 10
        )
        self.create_subscription(
            JointState, self._joint_states_topic, self._on_joint_states,
            qos_profile_sensor_data,
        )
        self._timer = self.create_timer(self._publish_period_s, self._publish)

        self.get_logger().info(
            f"sim_chassis_executor: {self._input_topic} (big_yaw_link 系) -> "
            f"{self._output_topic} (chassis 系); gimbal_joint={self._gimbal_joint} "
            f"from {self._joint_states_topic}; max_accel="
            f"{'off' if self._max_accel <= 0.0 else self._max_accel}"
        )

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._latest_cmd = msg
        self._last_cmd_time = self.get_clock().now()

    def _on_joint_states(self, msg: JointState) -> None:
        # Gazebo 侧关节名可能带 model scope 前缀（如 "sentry::chassis_to_big_yaw"），
        # 按结尾匹配以兼容两种形式。
        for name, position in zip(msg.name, msg.position):
            if name == self._gimbal_joint or name.endswith("::" + self._gimbal_joint):
                self._gimbal_yaw = position
                self._last_joint_time = self.get_clock().now()
                return

    def _is_fresh(self, stamp, timeout_s: float, now) -> bool:
        if stamp is None:
            return False
        age_s = (now - stamp).nanoseconds * 1e-9
        return is_fresh_age(age_s, timeout_s)

    def _reset_after_clock_rewind(self) -> None:
        self._latest_cmd = Twist()
        self._last_cmd_time = None
        self._gimbal_yaw = None
        self._last_joint_time = None
        self._last_output = Twist()

    def _publish(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if clock_moved_backwards(now_ns, self._last_clock_time_ns):
            self.get_logger().warn("检测到 ROS 时钟回跳，清空速度与云台状态并立即归零")
            self._reset_after_clock_rewind()
        self._last_clock_time_ns = now_ns

        cmd_fresh = self._is_fresh(self._last_cmd_time, self._input_timeout_s, now)
        joint_fresh = self._is_fresh(self._last_joint_time, self._joint_timeout_s, now)

        if not joint_fresh or self._gimbal_yaw is None:
            # 云台角未知 -> 无法正确换系 -> 归零。与 cmd_vel_adapter 的 TF 失效语义一致。
            self.get_logger().warn(
                f"云台关节 {self._gimbal_joint} 状态不可用或已过期，输出零速",
                throttle_duration_sec=2.0,
            )
            self._emit(Twist(), emergency_stop=True)
            return

        if not cmd_fresh:
            self._emit(Twist(), emergency_stop=True)
            return

        # v_C = R(φ) · v_G ：把 big_yaw_link 系表达的速度，改用 chassis 系表达。
        # φ 是 big_yaw 相对 chassis 的转角（Gazebo 关节真值）。
        phi = self._gimbal_yaw
        vx, vy = rotate_big_yaw_to_chassis(
            self._latest_cmd.linear.x, self._latest_cmd.linear.y, phi
        )
        out = Twist()
        out.linear.x = vx
        out.linear.y = vy
        out.linear.z = self._latest_cmd.linear.z
        # angular.z 来自 /cmd_spin，描述的是**车体自旋**，与云台角无关，直接透传。
        out.angular.z = self._latest_cmd.angular.z
        self._emit(out)

    def _emit(self, cmd: Twist, emergency_stop: bool = False) -> None:
        cmd = self._rate_limit(cmd, emergency_stop=emergency_stop)
        self._last_output = cmd
        self._pub.publish(cmd)

    def _rate_limit(self, cmd: Twist, emergency_stop: bool = False) -> Twist:
        """按 max_accel 限制平移速度的变化率（模拟电控的加速度上限）。"""
        vx, vy = limit_planar_velocity(
            (self._last_output.linear.x, self._last_output.linear.y),
            (cmd.linear.x, cmd.linear.y),
            self._max_accel,
            self._publish_period_s,
            emergency_stop=emergency_stop,
        )
        limited = Twist()
        limited.linear.x = vx
        limited.linear.y = vy
        limited.linear.z = cmd.linear.z
        limited.angular.z = cmd.angular.z
        return limited


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimChassisExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
