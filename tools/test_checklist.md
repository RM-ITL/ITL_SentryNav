# C 板 wire-v3 通信测试检查清单

测试日期：_____________  测试人员：_____________  电控固件：_____________
串口设备：_____________  协议版本：_____________

## 安全和占用检查

- [ ] 车轮/执行机构已离地或机械隔离
- [ ] 急停和断电方式已确认
- [ ] 现场无人处于执行机构危险范围
- [ ] `fuser -v /dev/ttyACM0` 已确认没有 bridge/其他 owner
- [ ] 已阅读 `src/sentry_bridge/PROTOCOL.md`
- [ ] 已确认当前 B1=27 B，不含 `sample_ticks`

## 1. CRC、长度和字节序

电控用相同算法计算下列输入。CRC 输入不包含最后的 CRC 字节：

| 输入 | 期望 CRC | 电控结果 | 通过 |
|---|---:|---:|:---:|
| `A5 5A` | `AC` | ______ | [ ] |
| `A1 0F 00 00 00 00 00 00 00 00 00 00 00 00` | `26` | ______ | [ ] |

CRC 参数：MSB-first、poly `0x31`、init `0xFF`。若电控结果不同，先停止后续测试并完成算法对齐。

长度检查：

- [ ] A1=15 B、A2=13 B、A3=5 B
- [ ] B1=27 B、B2=9 B、B3=11 B、B4=20 B
- [ ] float32 为 IEEE-754 binary32 小端
- [ ] 电控能处理半帧、粘包和连续多帧

## 2. 启动和基础接收

启动：

```bash
cd ITL_SentryNav
./tools/quick_test.sh /dev/ttyACM0
```

工具启动后不自动发送控制帧；不会因为按键才处理 RX。输入命令后按回车才发送。

- [ ] B3 能收到
- [ ] `proto_version=v3`
- [ ] 初次尚未收到任何 A1/A2/A3 时，`timeout_flags=0x00`
- [ ] B1/B2/B3/B4 的整帧长度正确
- [ ] `CRC_errors=0`
- [ ] `length_errors=0`
- [ ] `unknown_headers=0` 或已解释来源
- [ ] 日志已保存

注意：B1/B4 能收到而 B3 没有，只能证明部分上行帧可解析，不能确认 wire-v3 链路健康。

## 3. 上行 payload 语义

工具的 `stats` 分开统计：

- `transport_frames`：LEN/CRC 正确；
- `semantic_valid`：payload 也通过浮点、布尔、四元数和 flags 检查；
- `invalid_payloads`：CRC 正确但 payload 非法。

B1：

- [ ] q 四元数每个分量有限
- [ ] q 范数非零，正常姿态时接近 1
- [ ] yaw/pitch 有限，单位 rad
- [ ] 若出现 `q=[0,0,0,0]`，记为非法 payload，通知电控检查初始化/缺测语义

B2：

- [ ] bullet_speed 有限，单位 m/s
- [ ] bullet_count 可解释且复位行为已记录

B4：

- [ ] vx/vy/w/yaw_odom 有限
- [ ] flags 只出现协议定义的位
- [ ] `yaw_odom` 单位 rad，零位/正方向已由电控和机械确认

## 4. 三路周期发送

先确保当前值为安全值：

```text
> stop
> disable
> stream all 50
```

- [ ] A1/A2/A3 均由同一个工具进程发送
- [ ] 三个 B3 `rx_count` 持续增长
- [ ] 三个 watchdog 当前位保持 0
- [ ] 零 A1、禁用 A2/A3 都被计为合法帧
- [ ] A2/A3 禁用不影响 A1

工具发送统计：

```text
TX bytes: ______
A1: ______  A2: ______  A3: ______
```

## 5. 独立 watchdog 行为

B3 约 10 Hz，只能观察 timeout 位，不能用它单独验收 watchdog 的 ±20 ms 精度。精确时间需 MCU 日志、GPIO 或示波器证据。

### A1

```text
> stream all 50
> pause a1
```

- [ ] A2/A3 仍持续计数
- [ ] A1 停止计数
- [ ] A1 已 armed 且超过约 100 ms 后，B3 bit0 置位
- [ ] 无其他通道被连带置位

恢复：

```text
> resume a1
```

- [ ] A1 计数恢复
- [ ] 下一次合法 A1 后 bit0 清零

MCU 记录的 A1 watchdog 时间：________ ms

### A2

执行 `pause a2`，检查只出现 bit1；恢复后检查 bit1 清零。

MCU 记录的 A2 watchdog 时间：________ ms

### A3

执行 `pause a3`，检查只出现 bit2；恢复后检查 bit2 清零。

MCU 记录的 A3 watchdog 时间：________ ms

结束周期发送：

```text
> stopstream
> stop
> disable
```

## 6. B4 坐标系和运动反馈

A1 的 vx/vy 是云台系 G 命令，B4 的 vx/vy 是底盘系 C 实测反馈，不能直接逐字段比较。令 `phi=yaw_odom`：

```text
C.vx = cos(phi) * G.vx - sin(phi) * G.vy
C.vy = sin(phi) * G.vx + cos(phi) * G.vy
C.w  = G.w
```

- [ ] 先在静止/车轮离地条件下确认 raw A1 字节和电控解析值
- [ ] 再在低速条件下记录 phi 和 B4
- [ ] 已按上式换算 G→C
- [ ] 已使用独立编码器/轮速计/外部测量确认方向和速度
- [ ] 未把命令回显当作实测 B4
- [ ] 未以“误差 <0.01”作为所有动态情况下的验收标准

运动测试必须在机械安全条件下进行。非零测试示例：

```text
> a1 0.2 0 0
> stream all 50
```

测试结束立即：

```text
> stop
> stopstream
> disable
```

## 7. 频率和稳定性记录

运行周期发送后输入 `stats`：

```text
B1 count/rate/max_gap: ____________________
B2 count/rate/max_gap: ____________________
B3 count/rate/max_gap: ____________________
B4 count/rate/max_gap: ____________________
transport_frames: _________________________
semantic_valid: ___________________________
invalid_payloads: _________________________
CRC_errors: _______________________________
length_errors: ____________________________
```

- [ ] 记录了实际频率和最大间隔
- [ ] 记录了测试持续时间：________ 分钟
- [ ] CRC 错误为 0
- [ ] 非法 payload 已单独统计并解释
- [ ] 未把 RX 计数差分当作逐帧 ACK
- [ ] 未把本地工具通过当作 ROS/安全门/导航/自瞄通过

## 8. 测试结论

协议初测： [ ] 通过  [ ] 不通过

电控行为测试： [ ] 通过  [ ] 不通过

B4 运动反馈测试： [ ] 通过  [ ] 不通过  [ ] 未测试

问题记录：

```text
现象：

原始帧/日志：

电控结论：

后续动作：
```

电控确认：_____________  日期：_____________
上位机确认：___________  日期：_____________

## 9. 证据边界

本工具直连 CDC，不能证明：

- `sentry_bridge` 串口 owner、写队列和 ROS 诊断；
- safety gate 的 fail-closed 行为；
- Nav2 断流归零；
- AutoAim bridge 模式、姿态时序和弹速新鲜度；
- 真实电机执行、制动距离或导航运动学。

完成直连测试后，停止本工具，再单独进行真实 `sentry_bridge` 软件链测试。
