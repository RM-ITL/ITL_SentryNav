#!/usr/bin/env python3
"""假下位机模拟器：说同一套串口协议（PROTOCOL.md，wire v3）。

用途有两个：
1. `socat` 伪 pty 回环单测的对端（见 `serial_loopback_test.py`）
2. 无实车期把仿真链从 mock 升级成"字节级与实车同构"

它做的事与真电控在协议上等价：
- 解析下行 0xA1/0xA2/0xA3（含 LEN + CRC8 + 滑窗重同步）
- 按 §7.1 实现三条独立超时
- 上行 0xB1/0xB2/0xB3/0xB4，其中 0xB4 用**底盘系**速度（§6.6.1 ①）
- 0xB3 回报三个 rx_count_*，让上位机能算对端丢帧（§6.6）

⚠ 它不模拟物理：底盘速度是"电控理想执行"下行指令的结果，不含打滑与功率限幅动力学。
它验的是**协议实现**，不是运动学。
"""

from __future__ import annotations

import argparse
import math
import os
import struct
import sys
import time

PROTO_VERSION = 3
CRC8_POLY = 0x31
CRC8_INIT = 0xFF

H_CHASSIS_CMD = 0xA1
H_GIMBAL_CMD = 0xA2
H_DECISION_CMD = 0xA3
H_GIMBAL_STATE = 0xB1
H_SHOOT_STATE = 0xB2
H_LINK_STATUS = 0xB3
H_CHASSIS_STATE = 0xB4

# 整帧总长（协议 §5，与 protocol.hpp 的 static_assert 一致）
FRAME_LEN = {
    H_CHASSIS_CMD: 15,
    H_GIMBAL_CMD: 13,
    H_DECISION_CMD: 5,
    H_GIMBAL_STATE: 27,
    H_SHOOT_STATE: 9,
    H_LINK_STATUS: 11,
    H_CHASSIS_STATE: 20,
}

# §7.1 电控侧超时阈值（秒）
TIMEOUT_S = {H_CHASSIS_CMD: 0.100, H_GIMBAL_CMD: 0.100, H_DECISION_CMD: 0.500}

MAX_WRITE_CHUNK = 63  # §1.1：len % 64 != 0 恒成立，绕开 ZLP


def crc8(data: bytes) -> int:
    crc = CRC8_INIT
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ CRC8_POLY) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def seal(header: int, payload: bytes) -> bytes:
    frame = bytes([header, len(payload) + 3]) + payload
    return frame + bytes([crc8(frame)])


class Parser:
    """与 frame_parser.hpp 同规则：滑窗只前进 1 字节，绝不按 LEN 跳过整帧。"""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.slides = 0
        self.crc_failures = 0
        self.length_mismatches = 0
        self.unknown_headers = 0

    def feed(self, data: bytes) -> None:
        self.buffer.extend(data)

    def parse(self):
        frames = []
        while self.buffer:
            expected = FRAME_LEN.get(self.buffer[0])
            if expected is None:
                self.unknown_headers += 1
                del self.buffer[0]
                self.slides += 1
                continue
            if len(self.buffer) < 2:
                break
            if self.buffer[1] != expected:
                self.length_mismatches += 1
                del self.buffer[0]
                self.slides += 1
                continue
            if len(self.buffer) < expected:
                break
            frame = bytes(self.buffer[:expected])
            if crc8(frame[:-1]) != frame[-1]:
                self.crc_failures += 1
                del self.buffer[0]
                self.slides += 1
                continue
            frames.append((frame[0], frame[2:-1]))
            del self.buffer[:expected]
        return frames


class FakeLowerComputer:
    def __init__(self, device: str, *, gimbal_hz: float = 200.0,
                 chassis_hz: float = 50.0, link_hz: float = 10.0,
                 shoot_hz: float = 20.0, spin_gain: float = 0.977,
                 proto_version: int = PROTO_VERSION) -> None:
        self.fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.parser = Parser()
        self.proto_version = proto_version
        # spin_gain 模拟真实底盘的稳态跌落（verify_spin_nav 实测 2.0 → 1.955，即 0.977）
        self.spin_gain = spin_gain

        self.periods: dict[int, float] = {
            H_GIMBAL_STATE: 1.0 / gimbal_hz,
            H_CHASSIS_STATE: 1.0 / chassis_hz,
            H_LINK_STATUS: 1.0 / link_hz,
            H_SHOOT_STATE: 1.0 / shoot_hz,
        }
        now = time.monotonic()
        self.next_tx: dict[int, float] = {header: now for header in self.periods}

        self.rx_counts: dict[int, int] = {
            H_CHASSIS_CMD: 0, H_GIMBAL_CMD: 0, H_DECISION_CMD: 0}
        self.last_rx_time: dict[int, float | None] = {header: None for header in TIMEOUT_S}
        self.timeout_flags = 0

        # 下行指令的当前值（超时后按 §7.1 处理）
        self.cmd_vx = 0.0
        self.cmd_vy = 0.0
        self.cmd_w = 0.0
        self.gimbal_yaw = 0.0
        self.gimbal_pitch = 0.0
        self.gimbal_enable = 0
        self.fire_request = 0
        self.gimbal_permit = 0
        self.fire_permit = 0

        # 云台相对底盘角：底盘自旋时云台不动 → yaw_odom 反向累积
        self.yaw_odom = 0.0
        self.gimbal_abs_yaw = 0.0

    # ---- 下行处理 ----

    def _handle(self, header: int, payload: bytes) -> None:
        if header == H_CHASSIS_CMD:
            values = struct.unpack("<fff", payload)
            if not all(math.isfinite(value) for value in values):
                return
            self.cmd_vx, self.cmd_vy, self.cmd_w = values
        elif header == H_GIMBAL_CMD:
            values = struct.unpack("<ff", payload[:8])
            if not all(math.isfinite(value) for value in values) or any(
                    value not in (0, 1) for value in payload[8:]):
                return
            self.gimbal_yaw, self.gimbal_pitch = values
            self.gimbal_enable = payload[8]
            self.fire_request = payload[9]
        elif header == H_DECISION_CMD:
            if any(value not in (0, 1) for value in payload):
                return
            self.gimbal_permit = payload[0]
            self.fire_permit = payload[1]
        else:
            return
        self.rx_counts[header] = (self.rx_counts[header] + 1) & 0xFFFF
        self.last_rx_time[header] = time.monotonic()
        self.timeout_flags &= ~{H_CHASSIS_CMD: 0x01, H_GIMBAL_CMD: 0x02,
                                H_DECISION_CMD: 0x04}[header]

    def _apply_timeouts(self) -> None:
        """§7.1：三条独立超时，互不影响。"""
        now = time.monotonic()
        self.timeout_flags = 0
        for header, limit in TIMEOUT_S.items():
            last = self.last_rx_time[header]
            expired = last is None or (now - last) >= limit
            if not expired:
                continue
            if last is not None:
                self.timeout_flags |= {H_CHASSIS_CMD: 0x01, H_GIMBAL_CMD: 0x02,
                                       H_DECISION_CMD: 0x04}[header]
            if header == H_CHASSIS_CMD:
                # 停车且停转（不是保持旧速度）
                self.cmd_vx = self.cmd_vy = self.cmd_w = 0.0
            elif header == H_GIMBAL_CMD:
                # 云台保持当前位置（不回中），停火
                self.gimbal_enable = 0
                self.fire_request = 0
            else:
                self.gimbal_permit = 0
                self.fire_permit = 0

    # ---- 上行 ----

    def _integrate(self, dt: float) -> None:
        # 底盘按指令自旋，云台在世界系里不动 → yaw_odom 以 -w 变化
        actual_w = self.cmd_w * self.spin_gain
        self.yaw_odom -= actual_w * dt
        self.yaw_odom = math.atan2(math.sin(self.yaw_odom), math.cos(self.yaw_odom))

    def _build(self, header: int) -> bytes:
        if header == H_GIMBAL_STATE:
            half = self.gimbal_abs_yaw / 2.0
            q = (math.cos(half), 0.0, 0.0, math.sin(half))
            return seal(header, struct.pack(
                "<ffffff", *q, self.gimbal_abs_yaw, self.gimbal_pitch))
        if header == H_CHASSIS_STATE:
            # ★ 底盘系速度（§6.6.1 ①）：把云台系指令按 yaw_odom 正向旋转到底盘系，
            # 这正是电控执行第二级旋转的方向。上位机反变换回来应当与指令吻合。
            c, s = math.cos(self.yaw_odom), math.sin(self.yaw_odom)
            vx_chassis = self.cmd_vx * c - self.cmd_vy * s
            vy_chassis = self.cmd_vx * s + self.cmd_vy * c
            return seal(header, struct.pack(
                "<ffffB", vx_chassis, vy_chassis, self.cmd_w * self.spin_gain,
                self.yaw_odom, 0))
        if header == H_LINK_STATUS:
            return seal(header, struct.pack(
                "<BBHHH", self.proto_version, self.timeout_flags,
                self.rx_counts[H_CHASSIS_CMD], self.rx_counts[H_GIMBAL_CMD],
                self.rx_counts[H_DECISION_CMD]))
        if header == H_SHOOT_STATE:
            return seal(header, struct.pack("<fH", 22.5, 0))
        raise ValueError(f"unknown header {header:#x}")

    def _write(self, chunk: bytes) -> None:
        offset = 0
        while offset < len(chunk):
            try:
                offset += os.write(self.fd, chunk[offset:])
            except BlockingIOError:
                time.sleep(0.0005)

    def _pump_tx(self) -> None:
        now = time.monotonic()
        due = [h for h, deadline in self.next_tx.items() if now >= deadline]
        # 机会式合并：只拼此刻已到期的帧，单块 ≤63 B（§1.1）
        chunk = b""
        for header in sorted(due):
            frame = self._build(header)
            self.next_tx[header] = now + self.periods[header]
            if len(chunk) + len(frame) > MAX_WRITE_CHUNK:
                self._write(chunk)
                chunk = b""
            chunk += frame
        if chunk:
            assert len(chunk) % 64 != 0, "单次传输长度不得为 64 的整数倍（ZLP）"
            self._write(chunk)

    def run(self, duration_s: float) -> None:
        deadline = time.monotonic() + duration_s
        last = time.monotonic()
        while time.monotonic() < deadline:
            try:
                data = os.read(self.fd, 4096)
                if data:
                    self.parser.feed(data)
                    for header, payload in self.parser.parse():
                        self._handle(header, payload)
            except BlockingIOError:
                pass
            except OSError:
                break
            now = time.monotonic()
            self._integrate(now - last)
            last = now
            self._apply_timeouts()
            self._pump_tx()
            time.sleep(0.001)
        os.close(self.fd)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("device", help="pty 或串口设备路径")
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--proto-version", type=int, default=PROTO_VERSION,
                        help="故意填错可测上位机的版本不匹配处理（§6.6）")
    args = parser.parse_args()
    FakeLowerComputer(args.device, proto_version=args.proto_version).run(args.duration)
    return 0


if __name__ == "__main__":
    sys.exit(main())
