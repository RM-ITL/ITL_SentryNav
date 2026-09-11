# C 板 wire-v3 直接通信测试工具

`bridge_interactive_test.py` 直接打开一个 USB CDC 设备，作为该串口的唯一 owner，收发 wire-v3 字节帧。它不启动 ROS、`sentry_bridge` 或 `safety_gate`，因此只能用于安全的台架测试。

## 重要边界

- 启动时不自动发送任何控制帧。
- 单次 `a1`、`a2`、`a3` 命令只发送一帧；它们不能持续刷新电控 watchdog。
- 周期发送使用 `stream`，由同一个进程同时维护选中的 A1/A2/A3 通道。
- 统计分为 `transport_frames`（LEN/CRC 正确）和 `semantic_valid`（payload 也合法）。例如 B1 全零四元数会显示为非法 payload，不会被当作合法姿态。
- 没有 B3 不能确认 wire-v3 链路健康；B1/B4 单独到达不等于 B3 健康。
- 直接工具绕过 `sentry_bridge` 和 ROS 安全门。发送非零 A1 前必须确认机械结构抬起、断电/急停可用，并让现场人员远离执行机构。

## 启动

先停止可能占用该设备的 bridge 或其他串口程序：

```bash
fuser -v /dev/ttyACM0
```

然后运行：

```bash
cd ITL_SentryNav
python3 tools/bridge_interactive_test.py /dev/ttyACM0 --log "$HOME/sentry_bridge_tests/direct.log"
```

也可以使用快速脚本：

```bash
./tools/quick_test.sh /dev/ttyACM0
```

USB CDC 的 `--baudrate` 只是 tty line-coding 兼容参数，不决定 USB 实际吞吐率。默认 115200 即可。

默认每种 RX 帧最多显示 10 Hz，但统计会记录所有帧。需要逐帧显示时：

```bash
python3 tools/bridge_interactive_test.py /dev/ttyACM0 --show all --max-display-hz 0 --raw
```

只看 B3 和非法 payload：

```bash
python3 tools/bridge_interactive_test.py /dev/ttyACM0 --show b3
```

## 命令

在 `> ` 后输入命令并按回车：

```text
help
stats
stop
disable
a1 <vx> <vy> <w>
a2 <yaw> <pitch> <enable> <fire>
a3 <gimbal_permit> <fire_permit>
stream all 50
stream a1 50
pause a1
resume a1
stopstream
quit
```

其中 `disable` 会发送一次禁用 A2 和 A3；`stop` 会发送一次全零 A1。

### 周期发送示例

先把当前值设为安全值，再启动三路周期发送：

```text
> stop
> disable
> stream all 50
```

此时 A1/A2/A3 都会以 50 Hz 发送，B3 中三个计数应持续增长，且在电控实现符合协议时 `timeout_flags` 应保持 `0x00`。

测试单路 watchdog：

```text
> stream all 50
> pause a1
```

这会继续发送 A2/A3，停止发送 A1。等待超过协议阈值后，预期只有 B3 bit0 置位。恢复：

```text
> resume a1
```

同理可以用 `pause a2` 或 `pause a3` 测试另外两路。恢复时间应以 B3 观测结果和 MCU 日志为准；B3 是约 10 Hz 快照，不能单独证明 watchdog 触发精度为 ±20 ms。

## 发送帧格式

当前 wire-v3 下行帧：

```text
A1: A1 0F | vx(float32 LE) | vy(float32 LE) | w(float32 LE) | CRC8
A2: A2 0D | yaw(float32 LE) | pitch(float32 LE) | enable | fire | CRC8
A3: A3 05 | gimbal_permit | fire_permit | CRC8
```

例如：

```text
> a1 0.5 0 0
```

工具会打印实际发送的完整字节。每个浮点值按 IEEE-754 binary32 小端编码；输入必须是有限且可表示为 float32 的数值。

## 上行帧检查

```text
B1: q[4] + yaw + pitch       整帧 27 B
B2: bullet_speed + count     整帧 9 B
B3: version + flags + counts 整帧 11 B
B4: vx + vy + w + yaw_odom + flags 整帧 20 B
```

- B1 四元数必须有限且非零；全零是协议非法 payload。当前协议没有“姿态缺测=全零”的合法约定。
- B4 的 `vx/vy/w` 是底盘系实测值，A1 的 `vx/vy` 是云台系命令。若 `phi=yaw_odom`，应按协议比较：

```text
C.vx = cos(phi) * G.vx - sin(phi) * G.vy
C.vy = sin(phi) * G.vx + cos(phi) * G.vy
C.w  = G.w
```

- B4 受加速、限速、功率限幅和反馈周期影响，不能用“B4 每个字段等于 A1 且误差 < 0.01”作为通用验收标准。
- `yaw_odom` 单位是 rad，推荐范围为 `[-pi, pi)`；实际零位和方向必须由电控/机械确认。

## `stats` 结果

重点看：

```text
transport_frames  LEN/CRC 正确的帧数
semantic_valid    payload 也通过语义检查的帧数
invalid_payloads  CRC 正确但浮点/布尔/四元数/flags 非法的帧数
CRC_errors        CRC 错误帧数
max_gap           相邻同类型 RX 帧最大间隔
TX A1/A2/A3      本工具实际完整写出的帧数
```

如果没有 B3，工具会明确提示不能据此确认链路健康。日志中应保存实际 TX/RX 字节及统计结果。

## 建议验收顺序

1. 先只接收：确认 B3、版本 3、LEN、CRC、B1/B2/B4 的语义。
2. 用零值启动 `stream all 50`：确认三路计数持续增长且当前 flags 为 0。
3. 每次只暂停一路：确认 watchdog 通道独立、恢复后对应位清零。
4. 再做低速运动实验：使用已知 `phi`，按 G→C 旋转关系和独立测量比较 B4。
5. 记录 MCU watchdog 事件时间或 GPIO 时间；不要用 10 Hz B3 快照单独验收毫秒级精度。
6. 最后才切换到真实 `sentry_bridge`，验证 ROS 健康门、断流归零、反馈过期和人工恢复。

完整协议：`src/sentry_bridge/PROTOCOL.md`
