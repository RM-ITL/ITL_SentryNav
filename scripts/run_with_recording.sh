#!/usr/bin/env bash
# =============================================================================
# run_with_recording.sh —— 带可复盘取证的仿真测试会话管理器
#
# 目的：让“跑一次仿真，出问题后仍能复盘”成为一条可回收、可审计的命令。
# 每个会话保存 rosbag、launch/bag 日志、QoS overrides 和 git 溯源。
#
# 用法：
#   ./scripts/run_with_recording.sh start [--rviz] [--gui] [--note TEXT]
#       [--world WORLD] [--profile PROFILE] [--full] [--lidar-mount MOUNT]
#       [--mid360-self-filter configured|off|chassis_520|chassis_520_near]
#   ./scripts/run_with_recording.sh status
#   ./scripts/run_with_recording.sh stop
#
# start: 零残留门禁 -> launch -> 等 Nav2 active -> 生成 QoS 表 -> 开录
# stop:  SIGINT recorder flush -> 停 launch -> 仿真零残留 -> bag finalize/reindex
#       -> 必要话题检查 -> 会话摘要
#
# 默认录制是瘦身模式；--full 才恢复全量。Humble rosbag2 会自动适配已发现
# publisher 的 QoS，脚本生成 overrides 是为了显式化和覆盖发现顺序边界，而不是
# 声称“没有 overrides 就一定录不到 Best Effort”。
# =============================================================================
set -Eeuo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
# 测试/受控复盘可以在 source 后覆写 SESSIONS_ROOT；生产默认固定在本仓。
SESSIONS_ROOT="${SESSIONS_ROOT:-${WS_ROOT}/outputs/recording_sessions}"
STATE_FILE="${STATE_FILE:-${SESSIONS_ROOT}/current_session.env}"

# start guard 上下文。所有 PID 在取得后立即写 pid/start_time 文件和状态文件。
START_GUARD_ACTIVE=false
START_SESSION_DIR=""
START_LAUNCH_PID=""
START_BAG_PID=""
START_LAUNCH_START_TIME=""
START_BAG_START_TIME=""
START_BAG_STARTED=false
LAUNCH_START_TIME=""
BAG_START_TIME=""
STATE_READ_ERROR=false
LEGACY_STATE_NO_START=false
STATE_HAS_LAUNCH_START_KEY=false
STATE_HAS_BAG_START_KEY=false

# runtime lock 只由外层控制命令持有；后台 launch/rosbag 启动前会显式关闭它。
RUNTIME_LOCK_FD=""
RUNTIME_EXIT_TRAP_ACTIVE=false
START_GUARD_OWN_EXIT_TRAP=false

# 默认等待值；测试可缩短，但生产默认必须给 rosbag flush 足够时间。
ORPHAN_INT_WAIT_S="${ORPHAN_INT_WAIT_S:-30}"
ORPHAN_TERM_WAIT_S="${ORPHAN_TERM_WAIT_S:-5}"
MANAGED_TERM_WAIT_S="${MANAGED_TERM_WAIT_S:-5}"

NAV2_NODES=(controller_server planner_server bt_navigator)
NAV2_WAIT_S=180
ESSENTIAL_TOPICS=("/odom" "/sensor/mid360/imu" "/livox/lidar/pointcloud" "/clock")
KNOWN_BEST_EFFORT=("/odom" "/livox/lidar/pointcloud" "/sensor/mid360/imu" "/clock")
DEFAULT_EXCLUDE_REGEX="/livox/lidar/pointcloud_raw|/sensor/mid360/cloud|/path|/sim/imu_link_gt"

c_info() { printf '\033[1;32m[rec]\033[0m %s\n' "$*"; }
c_warn() { printf '\033[1;33m[rec]\033[0m %s\n' "$*" >&2; }
c_err() { printf '\033[1;31m[rec]\033[0m %s\n' "$*" >&2; }

is_nav2_active_state() {
  # inactive 也包含 active，不能用子串判断生命周期是否已经激活。
  [[ "$1" =~ ^[[:space:]]*active[[:space:]]+\[3\][[:space:]]*$ ]]
}

ros_query() {
  # rclpy/DDS 退出也可能卡住；只发 TERM 的 timeout 并不保证返回。
  # 仅用于只读查询，录制器仍由 stop_managed_pid 先 INT/flush。
  local duration="$1"
  shift
  timeout --kill-after=2s "${duration}" ros2 "$@"
}

setup_ros() {
  unset COLCON_CURRENT_PREFIX AMENT_CURRENT_PREFIX
  local source_status=0
  set +u
  # shellcheck source=/dev/null
  if source /opt/ros/humble/setup.bash; then
    :
  else
    source_status=$?
  fi
  if (( source_status == 0 )); then
    # shellcheck source=/dev/null
    if source "${WS_ROOT}/install/setup.bash"; then
      :
    else
      source_status=$?
    fi
  fi
  set -u
  (( source_status == 0 )) || return "${source_status}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
}

source "${SCRIPT_DIR}/recording/lock_paths.sh"
source "${SCRIPT_DIR}/recording/processes.sh"
source "${SCRIPT_DIR}/recording/start_guard.sh"
source "${SCRIPT_DIR}/recording/stop_status.sh"
source "${SCRIPT_DIR}/recording/start.sh"
source "${SCRIPT_DIR}/recording/state.sh"

# ---------------------------------------------------------------- main -------
main() {
  if [[ $# -lt 1 ]]; then
    sed -n '2,22p' "${BASH_SOURCE[0]}"
    return 2
  fi
  local lock_status command_status=0
  if acquire_runtime_lock; then
    :
  else
    lock_status=$?
    # 不要写成 `if ! acquire_runtime_lock`：`!` 会把 flock 的 75 翻成 0，
    # 调用方随后会误以为控制命令成功。锁冲突必须原样向上返回 75。
    return "${lock_status}"
  fi
  install_runtime_exit_handler

  case "$1" in
    start)
      shift
      do_start "$@"
      command_status=$?
      ;;
    stop)
      if [[ $# -eq 1 ]]; then
        do_stop
        command_status=$?
      else
        command_status=2
      fi
      ;;
    status)
      if [[ $# -eq 1 ]]; then
        do_status
        command_status=$?
      else
        command_status=2
      fi
      ;;
    *)
      sed -n '2,22p' "${BASH_SOURCE[0]}"
      command_status=2
      ;;
  esac
  # 无论控制函数是成功还是在“main 被测试以 if 调用”的上下文中失败，都显式
  # 释放锁并返回原始状态；正常顶层 set -e 异常则由 EXIT handler 负责同一收尾。
  release_runtime_lock
  uninstall_runtime_exit_handler
  return "${command_status}"
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  main "$@"
fi
