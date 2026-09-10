#!/bin/bash
# 快速启动 C 板通信测试

set -e

DEVICE="${1:-/dev/ttyACM0}"
BAUDRATE="${2:-115200}"
LOG_DIR="$HOME/sentry_bridge_tests"

mkdir -p "$LOG_DIR"

TIMESTAMP=$(date +%Y%m%d_%H%M%S)
LOG_FILE="$LOG_DIR/test_${TIMESTAMP}.log"

echo "sentry wire-v3 C 板直接通信测试"
echo "====================================="
echo "设备: $DEVICE"
echo "USB CDC line-coding 参数: $BAUDRATE（不决定 USB 吞吐率）"
echo "日志: $LOG_FILE"
echo ""
echo "协议: wire v3, B1=27B (无 sample_ticks)"
echo ""
echo "快速检查："
echo "  1. 工具会持续接收，不需要按键刷新 RX"
echo "  2. B3 如存在，应为 proto_version=v3"
echo "  3. 初次未收到 A1/A2/A3 时 timeout_flags 应为 0x00"
echo "  4. 输入 'help' 查看命令"
echo "  5. 输入 'stats' 查看统计"
echo ""
echo "详细测试步骤见: docs/guide/hardware_test_guide.md"
echo "====================================="
echo ""

# 检查设备
if [ ! -e "$DEVICE" ]; then
    echo "错误: 设备 $DEVICE 不存在"
    echo ""
    echo "可用设备:"
    ls -l /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "  (无)"
    exit 1
fi

# 检查权限。不要为了测试把设备全局改成 0666；应将用户加入 dialout 等设备组。
if [ ! -r "$DEVICE" ] || [ ! -w "$DEVICE" ]; then
    echo "错误: 当前用户没有读写 $DEVICE 的权限"
    echo "当前用户/组: $(id)"
    echo "设备权限:"
    ls -l "$DEVICE"
    echo "请由系统管理员配置设备组后重新运行。"
    exit 1
fi

# 启动测试工具
cd "$(dirname "$0")/.."
python3 tools/bridge_interactive_test.py "$DEVICE" --baudrate "$BAUDRATE" --log "$LOG_FILE"
