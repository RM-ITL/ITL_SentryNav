#!/usr/bin/env bash
# 实车取证入口。先启动录制，再等待四路真实输入；Ctrl-C 正常刷盘并校验后返回 0。
# 只管理录制和只读证据，不启动或停止建图、导航或其他业务节点。
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 -B "$SCRIPT_DIR/record_real_evidence.py" "$@"
