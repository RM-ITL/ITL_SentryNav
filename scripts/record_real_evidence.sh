#!/usr/bin/env bash
# 实车取证录制：在移动 / 下发 Goal 之前开录，保证故障窗口的原始输入可离线回放。
#
# 背景（2026-09-09 建图发散教训）：故障发生时没有提前录制，事后只有轨迹与日志，
# 无法回放故障前几秒的 IMU/点云。本脚本就是为补上这个缺口。
#
# 职责边界：
# - 只管理“录制 + 环境快照 + 事件标记 + 收尾校验”，不启动/停止任何业务栈
#   （建图/导航栈按 guide 02/03 启动，遥控接管由人工保持）
# - 仿真清场请用 clean_sim_runtime.sh / run_with_recording.sh，不要混用本脚本
# - 话题清单镜像 guide 07 §4；/path 故意排除（无界增长，且可由 /aft_mapped_to_init
#   完整重建）
#
# 用法：
#   ./scripts/record_real_evidence.sh --label <名称> --mode <mapping|navigation> \
#       [--root <目录>] [--min-free-mib <MiB>] [--max-bag-gib <GiB>] [--dry-run] [--force]
#
# 录制中：终端里输入一行文本 + 回车 = 写入一条带时间戳的事件（如“开始前进”“看到发散”）。
# 停止：Ctrl-C 一次，等待录制器 flush 并自动做 bag info / sqlite quick_check / manifest。
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

LABEL=""
MODE=""
ROOT="$REPO/outputs/real_runs"
MIN_FREE_MIB=10240
MAX_BAG_GIB=2
DRY_RUN=false
FORCE=false

usage() {
  sed -n '2,22p' "$0" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --label) LABEL="${2:?}"; shift 2 ;;
    --mode) MODE="${2:?}"; shift 2 ;;
    --root) ROOT="${2:?}"; shift 2 ;;
    --min-free-mib) MIN_FREE_MIB="${2:?}"; shift 2 ;;
    --max-bag-gib) MAX_BAG_GIB="${2:?}"; shift 2 ;;
    --dry-run) DRY_RUN=true; shift ;;
    --force) FORCE=true; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知参数: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n "$LABEL" ]] || { echo "必须提供 --label" >&2; usage >&2; exit 2; }
[[ "$LABEL" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]] || {
  echo "--label 只允许 [A-Za-z0-9][A-Za-z0-9_-]*：$LABEL" >&2; exit 2;
}
case "$MODE" in
  mapping|navigation) ;;
  *) echo "--mode 必须是 mapping 或 navigation：${MODE:-<空>}" >&2; exit 2 ;;
esac
[[ "$MIN_FREE_MIB" =~ ^[1-9][0-9]*$ ]] || { echo "--min-free-mib 必须是正整数：$MIN_FREE_MIB" >&2; exit 2; }
[[ "$MAX_BAG_GIB" =~ ^[1-9][0-9]*$ ]] || { echo "--max-bag-gib 必须是正整数：$MAX_BAG_GIB" >&2; exit 2; }

# ---- QoS 文件解析（dry-run 不依赖 ROS 环境）----
resolve_qos_file() {
  local via_ros=""
  if command -v ros2 >/dev/null 2>&1; then
    via_ros="$(ros2 pkg prefix --share sentry_sensor_pipeline 2>/dev/null || true)"
  fi
  local candidate="${via_ros}/config/real_navigation_bag_qos.yaml"
  if [[ -n "$via_ros" && -f "$candidate" ]]; then
    printf '%s\n' "$candidate"
    return 0
  fi
  candidate="$REPO/src/sentry_sensor_pipeline/config/real_navigation_bag_qos.yaml"
  [[ -f "$candidate" ]] && { printf '%s\n' "$candidate"; return 0; }
  return 1
}

QOS_FILE="$(resolve_qos_file)" || {
  echo "找不到 real_navigation_bag_qos.yaml（先 source 工作区，或检查仓库完整性）" >&2
  exit 1
}

# ---- 话题清单（guide 07 §4；mapping 去掉 Nav2 专属话题）----
COMMON_TOPICS=(
  /livox/lidar /livox/lidar/pointcloud /livox/imu /sensor/mid360/imu
  /aft_mapped_to_init /odom /cloud_registered /registered_scan
  /terrain_map /terrain_map_ext /mapping/scan /map /tf /tf_static
  /sensor/mid360/health /localization/status
  /sentry_frame_adapter/status /safety_gate/status
  /cmd_vel_nav2_result /cmd_vel_gated /cmd_vel /cmd_spin
  /sentry_bridge/status /serial/gimbal_joint_state /chassis/state
  /rosout
)
NAV_ONLY_TOPICS=(
  /local_costmap/costmap_raw /global_costmap/costmap_raw /plan
  /navigate_to_pose/_action/status
)
if [[ "$MODE" == "navigation" ]]; then
  TOPICS=("${COMMON_TOPICS[@]}" "${NAV_ONLY_TOPICS[@]}")
else
  TOPICS=("${COMMON_TOPICS[@]}")
fi

RUN_DIR="$ROOT/$(date +%Y%m%d_%H%M%S)_${LABEL}"

# ---- 磁盘门禁（在任何创建动作之前；df 可被 PATH 覆盖以便测试）----
mkdir -p "$ROOT"
ROOT_DEV_AVAILABLE_MIB="$(df --output=avail -m -- "$ROOT" 2>/dev/null | tail -1 | tr -dc '0-9')"
if [[ -z "$ROOT_DEV_AVAILABLE_MIB" ]]; then
  echo "无法查询 $ROOT 所在分区剩余空间" >&2
  exit 1
fi
if (( ROOT_DEV_AVAILABLE_MIB < MIN_FREE_MIB )); then
  echo "剩余空间不足：${ROOT_DEV_AVAILABLE_MIB} MiB < ${MIN_FREE_MIB} MiB（多路原始点云体积大）" >&2
  exit 1
fi

if [[ "$DRY_RUN" == true ]]; then
  echo "mode: $MODE"
  echo "run_dir: $RUN_DIR"
  echo "qos_file: $QOS_FILE"
  echo "min_free_mib: $MIN_FREE_MIB  (available: ${ROOT_DEV_AVAILABLE_MIB})"
  echo "max_bag_gib: $MAX_BAG_GIB"
  echo "topics(${#TOPICS[@]}):"
  printf '  %s\n' "${TOPICS[@]}"
  exit 0
fi

# ---- 录制前预检：原始输入必须已经在发布（否则录不到故障窗口）----
command -v ros2 >/dev/null 2>&1 || {
  echo "未找到 ros2：先 source /opt/ros/humble 和工作区 install" >&2; exit 1;
}
TOPIC_LIST="$(ros2 topic list 2>/dev/null || true)"
MISSING=()
for required in /livox/lidar /sensor/mid360/imu; do
  grep -qx "$required" <<<"$TOPIC_LIST" || MISSING+=("$required")
done
if (( ${#MISSING[@]} > 0 )) && [[ "$FORCE" != true ]]; then
  echo "预检失败：原始输入话题未在发布：${MISSING[*]}" >&2
  echo "先按 guide 启动传感器链；确要强制录制用 --force" >&2
  exit 1
fi

mkdir -p "$RUN_DIR"
START_ISO="$(date -Is)"

# ---- 环境与代码快照（进目录即写，失败不阻断）----
{
  echo "start: $START_ISO"
  echo "label: $LABEL"
  echo "mode: $MODE"
  echo "uname: $(uname -a)"
  echo "uptime: $(uptime)"
  echo "git_head: $(git -C "$REPO" rev-parse HEAD 2>/dev/null || echo unknown)"
  echo "git_branch: $(git -C "$REPO" rev-parse --abbrev-ref HEAD 2>/dev/null || echo unknown)"
} > "$RUN_DIR/context.txt"
git -C "$REPO" status --short > "$RUN_DIR/git_status.txt" 2>/dev/null || true
git -C "$REPO" diff --stat > "$RUN_DIR/git_diff_stat.txt" 2>/dev/null || true
ros2 node list > "$RUN_DIR/node_list.txt" 2>/dev/null || true
env | grep -E '^(ROS_|RMW_|FASTRTPS_|CYCLONEDDS_|LCM_)' | sort > "$RUN_DIR/ros_env.txt" || true
for node in point_lio pose_adapter safety_gate cmd_vel_adapter sentry_bridge slam_toolbox; do
  ros2 param dump "/$node" > "$RUN_DIR/params_${node}.yaml" 2>/dev/null \
    || echo "# node /$node 不可达" > "$RUN_DIR/params_${node}.yaml"
done

# ---- 录制 ----
MAX_BAG_BYTES=$(( MAX_BAG_GIB * 1024 * 1024 * 1024 ))
: > "$RUN_DIR/events.log"
echo "[$(date -Is)] recording started (mode=$MODE)" >> "$RUN_DIR/events.log"

REC_PID=""
finalize() {
  local rc=0
  if [[ -n "$REC_PID" ]] && kill -0 "$REC_PID" 2>/dev/null; then
    kill -INT "$REC_PID" 2>/dev/null || true
    for _ in $(seq 1 120); do
      kill -0 "$REC_PID" 2>/dev/null || break
      sleep 0.5
    done
    if kill -0 "$REC_PID" 2>/dev/null; then
      echo "WARN: 录制器 60 s 未退出，升级 SIGKILL（bag 可能需要 reindex）" >&2
      kill -KILL "$REC_PID" 2>/dev/null || true
      rc=1
    fi
    wait "$REC_PID" 2>/dev/null || true
  fi
  echo "[$(date -Is)] recording stopped" >> "$RUN_DIR/events.log"

  # bag info
  if [[ -d "$RUN_DIR/bag" ]]; then
    timeout 120 ros2 bag info "$RUN_DIR/bag" > "$RUN_DIR/bag_info.txt" 2>&1 || {
      echo "WARN: ros2 bag info 失败，尝试 reindex" >&2
      timeout 300 ros2 bag reindex "$RUN_DIR/bag" >> "$RUN_DIR/bag_info.txt" 2>&1 || true
      timeout 120 ros2 bag info "$RUN_DIR/bag" >> "$RUN_DIR/bag_info.txt" 2>&1 || true
    }
  else
    echo "ERROR: $RUN_DIR/bag 不存在" >&2
    rc=1
  fi

  # sqlite quick_check（无 sqlite3 CLI 时记录不可用）
  : > "$RUN_DIR/sqlite_quick_check.txt"
  if command -v sqlite3 >/dev/null 2>&1; then
    shopt -s nullglob
    for db in "$RUN_DIR"/bag/*.db3; do
      printf '%s: %s\n' "$(basename "$db")" "$(sqlite3 "$db" 'PRAGMA quick_check;' 2>&1)" \
        >> "$RUN_DIR/sqlite_quick_check.txt"
    done
    shopt -u nullglob
  else
    echo "sqlite3 不可用，跳过 quick_check" > "$RUN_DIR/sqlite_quick_check.txt"
  fi

  # manifest
  python3 - "$RUN_DIR" "$LABEL" "$MODE" "$START_ISO" <<'PYEOF' || rc=1
import datetime
import json
import sys
from pathlib import Path

run_dir, label, mode, start_iso = sys.argv[1:5]
run_dir = Path(run_dir)
shards = sorted((run_dir / "bag").glob("*.db3")) if (run_dir / "bag").is_dir() else []
events_path = run_dir / "events.log"
events = events_path.read_text().splitlines() if events_path.exists() else []
topics_path = run_dir / "topics.txt"
topics = topics_path.read_text().split() if topics_path.exists() else []
manifest = {
    "label": label,
    "mode": mode,
    "start_iso": start_iso,
    "end_iso": datetime.datetime.now().astimezone().isoformat(),
    "bag_shards": [
        {"name": s.name, "size_bytes": s.stat().st_size} for s in shards
    ],
    "total_bag_bytes": sum(s.stat().st_size for s in shards),
    "event_count": len(events),
    "topics_requested": topics,
}
(run_dir / "manifest.json").write_text(json.dumps(manifest, indent=2))
print(f"bag shards: {len(shards)}, total {manifest['total_bag_bytes']} bytes")
PYEOF

  echo "证据目录: $RUN_DIR"
  echo "复盘要点: bag + events.log + git_status/params/node_list + bag_info/sqlite_quick_check"
  return "$rc"
}
printf '%s\n' "${TOPICS[@]}" > "$RUN_DIR/topics.txt"
trap 'trap - INT TERM; finalize; exit 130' INT
trap 'trap - INT TERM; finalize; exit 143' TERM
ros2 bag record \
  --qos-profile-overrides-path "$QOS_FILE" \
  --max-bag-size "$MAX_BAG_BYTES" \
  -o "$RUN_DIR/bag" \
  "${TOPICS[@]}" > "$RUN_DIR/bag.log" 2>&1 &
REC_PID=$!

sleep 2
if ! kill -0 "$REC_PID" 2>/dev/null; then
  echo "录制器启动即退出，查看 $RUN_DIR/bag.log：" >&2
  tail -20 "$RUN_DIR/bag.log" >&2 || true
  finalize
  exit 1
fi

echo "录制中 (PID $REC_PID) -> $RUN_DIR/bag"
echo "输入一行文本+回车记录事件；Ctrl-C 停止并收尾。"
while kill -0 "$REC_PID" 2>/dev/null; do
  if IFS= read -r -t 1 line; then
    [[ -z "$line" ]] && continue
    echo "[$(date -Is)] $line" >> "$RUN_DIR/events.log"
    echo "事件已记录: $line"
  else
    # read 超时或 stdin EOF；补 1 s 防忙轮询
    sleep 1
  fi
done

# 录制器自行退出（例如磁盘满）也要走收尾
finalize
