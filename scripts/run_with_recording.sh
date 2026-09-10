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

# ---------------------------------------------------------------- lock -------
sessions_root_is_safe() {
  local root="${SESSIONS_ROOT:-}"
  [[ -n "${root}" && "${root}" == /* &&
     "${root}" != *$'\n'* && "${root}" != *$'\r'* &&
     ! -L "${root}" ]] || return 1
  readlink -m -- "${root}" >/dev/null 2>&1
}

runtime_signal_exit() {
  local status="$1"
  trap - INT TERM HUP QUIT
  exit "${status}"
}

acquire_runtime_lock() {
  # 锁路径必须在调用时计算：行为测试会覆写 SESSIONS_ROOT。75 专门表示锁冲突。
  if [[ -n "${RUNTIME_LOCK_FD:-}" ]]; then
    return 0
  fi
  sessions_root_is_safe || return 1
  mkdir -p -- "${SESSIONS_ROOT}" || return 1
  [[ ! -L "${SESSIONS_ROOT}/.runtime.lock" ]] || return 1
  exec {RUNTIME_LOCK_FD}>"${SESSIONS_ROOT}/.runtime.lock" || {
    RUNTIME_LOCK_FD=""
    return 1
  }
  local flock_status=0
  flock -n "${RUNTIME_LOCK_FD}" || flock_status=$?
  if (( flock_status != 0 )); then
    c_warn "本仓库已有另一个录制控制命令在运行，拒绝并发操作（lock=${SESSIONS_ROOT}/.runtime.lock）。"
    eval "exec ${RUNTIME_LOCK_FD}>&-" 2>/dev/null || true
    RUNTIME_LOCK_FD=""
    if (( flock_status == 1 )); then
      return 75
    fi
    return 1
  fi
}

release_runtime_lock() {
  if [[ "${RUNTIME_LOCK_FD:-}" =~ ^[0-9]+$ ]]; then
    flock -u "${RUNTIME_LOCK_FD}" 2>/dev/null || true
    eval "exec ${RUNTIME_LOCK_FD}>&-" 2>/dev/null || true
  fi
  RUNTIME_LOCK_FD=""
}

close_runtime_lock_for_child() {
  # Bash 动态 fd 默认可继承；不能只依赖 nohup。这个函数必须在启动长期后台
  # 进程的 subshell 内、执行 nohup 之前调用。父 shell 的锁仍保持。
  trap - EXIT ERR INT TERM HUP
  if [[ "${RUNTIME_LOCK_FD:-}" =~ ^[0-9]+$ ]]; then
    eval "exec ${RUNTIME_LOCK_FD}>&-" 2>/dev/null || true
  fi
  RUNTIME_LOCK_FD=""
}

install_runtime_exit_handler() {
  # start guard 不再覆盖 EXIT trap；一个统一 handler 同时负责异常收尾和释放锁。
  if [[ "${RUNTIME_EXIT_TRAP_ACTIVE:-false}" != true ]]; then
    trap 'runtime_exit_handler "$?"' EXIT
    trap 'runtime_signal_exit 130' INT
    trap 'runtime_signal_exit 143' TERM
    trap 'runtime_signal_exit 129' HUP
    trap 'runtime_signal_exit 131' QUIT
    RUNTIME_EXIT_TRAP_ACTIVE=true
  fi
}

uninstall_runtime_exit_handler() {
  if [[ "${RUNTIME_EXIT_TRAP_ACTIVE:-false}" == true ]]; then
    trap - EXIT INT TERM HUP QUIT
    RUNTIME_EXIT_TRAP_ACTIVE=false
  fi
}

runtime_exit_handler() {
  local status="${1:-0}"
  # 先摘 trap，清理期间任何失败都不能递归或把另一个 PID 当成同一进程。
  trap - EXIT ERR INT TERM HUP QUIT
  if [[ "${START_GUARD_ACTIVE:-false}" == true ]]; then
    [[ "${status}" -ne 0 ]] || status=1
    start_guard_cleanup "${status}" || true
  fi
  release_runtime_lock
  RUNTIME_EXIT_TRAP_ACTIVE=false
  exit "${status}"
}

# --------------------------------------------------------------- paths ------
state_file_is_safe() {
  # current_session.env 是唯一会驱动停止动作的外部指针。只接受会话根下固定名称
  # 的普通文件路径，拒绝 symlink 和路径重定向。
  local root_real state_real
  sessions_root_is_safe || return 1
  [[ -n "${STATE_FILE:-}" && "${STATE_FILE}" == /* &&
     "${STATE_FILE}" != *$'\n'* && "${STATE_FILE}" != *$'\r'* &&
     ! -L "${STATE_FILE}" ]] || return 1
  root_real=$(readlink -m -- "${SESSIONS_ROOT}" 2>/dev/null) || return 1
  state_real=$(readlink -m -- "${STATE_FILE}" 2>/dev/null) || return 1
  [[ "$(dirname -- "${state_real}")" == "${root_real}" &&
     "$(basename -- "${state_real}")" == "current_session.env" ]]
}

session_dir_is_safe() {
  # 只允许 recording root 的直接 sim_* 子目录；不接受目录 symlink。
  local session_dir="$1" root_real session_real
  [[ -n "${session_dir}" && "${session_dir}" == /* &&
     "${session_dir}" != *$'\n'* && "${session_dir}" != *$'\r'* &&
     ! -L "${session_dir}" ]] || return 1
  root_real=$(readlink -m -- "${SESSIONS_ROOT}" 2>/dev/null) || return 1
  session_real=$(readlink -m -- "${session_dir}" 2>/dev/null) || return 1
  [[ "${session_real}" != "${root_real}" ]] || return 1
  [[ "$(dirname -- "${session_real}")" == "${root_real}" ]] || return 1
  [[ "$(basename -- "${session_real}")" =~ ^sim_[A-Za-z0-9_-]+$ ]] || return 1
  [[ -d "${session_real}" && ! -L "${session_real}" ]]
}

bag_dir_is_safe() {
  local session_dir="$1" root_session bag_dir bag_real
  session_dir_is_safe "${session_dir}" || return 1
  root_session=$(readlink -m -- "${session_dir}") || return 1
  bag_dir="${session_dir}/bag"
  [[ ! -L "${bag_dir}" ]] || return 1
  [[ ! -e "${bag_dir}" || -d "${bag_dir}" ]] || return 1
  bag_real=$(readlink -m -- "${bag_dir}") || return 1
  [[ "$(basename -- "${bag_real}")" == bag &&
     "$(dirname -- "${bag_real}")" == "${root_session}" ]]
}

remove_state_file() {
  state_file_is_safe || return 1
  rm -f -- "${STATE_FILE}"
}

create_session_dir() {
  # mkdir 是原子 reservation；后缀只在同一秒碰撞时出现，不覆盖已有证据目录。
  local stamp="${1:-$(date +%Y%m%d_%H%M%S)}" suffix candidate
  [[ "${stamp}" =~ ^[0-9]{8}_[0-9]{6}$ ]] || return 1
  [[ "${SESSIONS_ROOT}" == /* ]] || return 1
  mkdir -p -- "${SESSIONS_ROOT}" || return 1
  for suffix in "" {1..999}; do
    if [[ -n "${suffix}" ]]; then
      candidate="${SESSIONS_ROOT}/sim_${stamp}_${suffix}"
    else
      candidate="${SESSIONS_ROOT}/sim_${stamp}"
    fi
    [[ -e "${candidate}" || -L "${candidate}" ]] && continue
    if mkdir -- "${candidate}" 2>/dev/null; then
      NEW_SESSION_DIR="${candidate}"
      NEW_SESSION_STAMP="${stamp}${suffix:+_${suffix}}"
      return 0
    fi
  done
  c_err "无法为时间戳 ${stamp} 分配唯一会话目录（已尝试 1000 个后缀）。"
  return 1
}

# --------------------------------------------------------------- files ------
write_atomic_line() {
  local target="$1" value="$2" parent tmp
  [[ "${target}" == /* && "${value}" != *$'\n'* && "${value}" != *$'\r'* ]] || return 1
  [[ ! -L "${target}" ]] || return 1
  parent=$(dirname -- "${target}")
  mkdir -p -- "${parent}" || return 1
  tmp=$(mktemp "${target}.tmp.XXXXXX") || return 1
  if ! printf '%s\n' "${value}" >"${tmp}"; then
    rm -f -- "${tmp}"
    return 1
  fi
  chmod 600 -- "${tmp}" 2>/dev/null || true
  if ! mv -f -- "${tmp}" "${target}"; then
    rm -f -- "${tmp}"
    return 1
  fi
}

read_single_line_file() {
  local file="$1" value line_count
  [[ -f "${file}" && ! -L "${file}" ]] || return 1
  line_count=$(wc -l <"${file}") || return 1
  (( line_count <= 1 )) || return 1
  value=$(<"${file}") || return 1
  [[ -n "${value}" && "${value}" != *$'\n'* && "${value}" != *$'\r'* ]] || return 1
  printf '%s\n' "${value}"
}

# ---------------------------------------------------------------- proc -------
proc_start_time() {
  # /proc/<pid>/stat 的第 22 字段。comm 可能含空格/右括号，先从最后一个 ") " 切开。
  local pid="$1" stat_line
  local -a stat_fields=()
  [[ "${pid}" =~ ^[1-9][0-9]*$ && -r "/proc/${pid}/stat" ]] || return 1
  stat_line=$(<"/proc/${pid}/stat") || return 1
  stat_line="${stat_line##*) }"
  read -r -a stat_fields <<<"${stat_line}" || true
  (( ${#stat_fields[@]} > 19 )) || return 1
  [[ "${stat_fields[19]}" =~ ^[0-9]+$ ]] || return 1
  printf '%s\n' "${stat_fields[19]}"
}

proc_start_time_until_ready() {
  local pid="$1" attempt value
  for (( attempt = 0; attempt < 20; attempt++ )); do
    if value=$(proc_start_time "${pid}"); then
      printf '%s\n' "${value}"
      return 0
    fi
    sleep 0.01
  done
  return 1
}

capture_pid_start_time() {
  local pid="$1" start_file="$2" start_time
  start_time=$(proc_start_time_until_ready "${pid}") || {
    c_err "无法读取 PID ${pid} 的 /proc 启动 tick，拒绝登记 managed 进程。"
    return 1
  }
  write_atomic_line "${start_file}" "${start_time}" || return 1
  printf '%s\n' "${start_time}"
}

session_pid_alive() {
  local pid="$1" stat_line proc_state
  [[ "${pid}" =~ ^[1-9][0-9]*$ ]] || return 1
  kill -0 "${pid}" 2>/dev/null || return 1
  stat_line=$(<"/proc/${pid}/stat") || return 1
  stat_line="${stat_line##*) }"
  proc_state="${stat_line%% *}"
  [[ "${proc_state}" != "Z" ]]
}

proc_cmdline_joined() {
  local pid="$1"
  tr '\0' ' ' <"/proc/${pid}/cmdline" 2>/dev/null
}

cmdline_has_bag_output() {
  local pid="$1" expected_bag="$2" arg next index
  local -a args=()
  mapfile -t args < <(tr '\0' '\n' <"/proc/${pid}/cmdline" 2>/dev/null) || true
  for (( index = 0; index < ${#args[@]}; index++ )); do
    arg="${args[index]}"
    case "${arg}" in
      -o|--output)
        (( index + 1 < ${#args[@]} )) || return 1
        [[ "${args[index + 1]}" == "${expected_bag}" ]] && return 0
        ;;
      --output=*)
        [[ "${arg#--output=}" == "${expected_bag}" ]] && return 0
        ;;
    esac
    # 行为测试的 helper 把“ros2 bag record -a -o”放在一个 argv 项里；仍要求
    # 紧随其后的 argv 精确等于本会话 bag，不靠宽泛的路径子串匹配。
    if [[ "${arg}" == *"ros2 bag record"* &&
          ( "${arg}" == *" -o" || "${arg}" == *" --output" ) &&
          $((index + 1)) -lt ${#args[@]} ]]; then
      next="${args[index + 1]}"
      [[ "${next}" == "${expected_bag}" ]] && return 0
    fi
  done
  return 1
}

# ---------------------------------------------------------- identity --------
session_role_start_time() {
  # 运行时身份只能来自已解析的 current_session.env；sidecar 是 start guard 的
  # 崩溃恢复材料，不是独立 cleaner/status 可以信任的信任根。
  local role="$1" _session_dir="$2" value=""
  case "${role}" in
    launch) value="${LAUNCH_START_TIME:-}" ;;
    bag) value="${BAG_START_TIME:-}" ;;
    *) return 1 ;;
  esac
  [[ "${LEGACY_STATE_NO_START:-false}" != true ]] || return 1
  [[ "${value}" =~ ^[1-9][0-9]*$ ]] || return 1
  printf '%s\n' "${value}"
}

pid_matches_session_role() {
  # expected_start 可由 stop 固定传入；等待期间不重新从可变文件读取，防 PID 重用。
  local pid="$1" role="$2" session_dir="$3" supplied_start="${4:-}"
  local cmdline process_cwd stdout_target expected_start actual_start session_real
  session_dir_is_safe "${session_dir}" || return 1
  if [[ -n "${supplied_start}" ]]; then
    expected_start="${supplied_start}"
  else
    expected_start=$(session_role_start_time "${role}" "${session_dir}") || return 1
  fi
  [[ "${expected_start}" =~ ^[1-9][0-9]*$ ]] || return 1
  session_pid_alive "${pid}" || return 1
  cmdline=$(proc_cmdline_joined "${pid}") || return 1
  process_cwd=$(readlink -f "/proc/${pid}/cwd" 2>/dev/null) || return 1
  stdout_target=$(readlink -f "/proc/${pid}/fd/1" 2>/dev/null) || return 1
  [[ "${process_cwd}" == "${WS_ROOT}" || "${process_cwd}" == "${WS_ROOT}/"* ]] || return 1
  actual_start=$(proc_start_time "${pid}") || return 1
  [[ "${actual_start}" == "${expected_start}" ]] || return 1
  session_real=$(readlink -m -- "${session_dir}") || return 1

  case "${role}" in
    launch)
      [[ "${cmdline}" == *"ros2 launch sentry_simulation simulation_bringup.launch.py"* &&
         "${stdout_target}" == "${session_real}/sim.log" ]]
      ;;
    bag)
      bag_dir_is_safe "${session_real}" || return 1
      [[ "${cmdline}" == *"ros2 bag record"* &&
         "${stdout_target}" == "${session_real}/bag.log" ]] || return 1
      cmdline_has_bag_output "${pid}" "${session_real}/bag"
      ;;
    *) return 2 ;;
  esac
}

wait_for_managed_exit() {
  local pid="$1" role="$2" session_dir="$3" expected_start="$4" wait_s="$5"
  local attempts attempt
  [[ "${wait_s}" =~ ^[0-9]+$ ]] || return 1
  attempts=$((wait_s * 10))
  for (( attempt = 0; attempt <= attempts; attempt++ )); do
    if pid_matches_session_role "${pid}" "${role}" "${session_dir}" "${expected_start}"; then
      if (( attempt == attempts )); then
        return 3  # 同一身份仍存活且超时
      fi
      sleep 0.1
    else
      if session_pid_alive "${pid}"; then
        return 2  # PID 仍活但身份变化；调用方不得再发信号
      fi
      return 0
    fi
  done
  return 3
}

stop_managed_pid() {
  local pid="$1" role="$2" session_dir="$3" graceful_signal="$4" wait_s="$5"
  local expected_start wait_result
  [[ "${graceful_signal}" =~ ^(INT|TERM|QUIT|HUP)$ ]] || return 1
  [[ "${wait_s}" =~ ^[0-9]+$ ]] || return 1
  session_dir_is_safe "${session_dir}" || return 1
  expected_start=$(session_role_start_time "${role}" "${session_dir}") || {
    c_warn "拒绝停止 PID ${pid}：${role} 缺少可信的 /proc 启动 tick。"
    return 1
  }
  if ! session_pid_alive "${pid}"; then
    return 0
  fi
  if ! pid_matches_session_role "${pid}" "${role}" "${session_dir}" "${expected_start}"; then
    c_warn "拒绝停止 PID ${pid}：它不匹配本会话 ${role} 的 cmdline/cwd/stdout fd/start tick（可能是 stale PID 重用）。"
    return 1
  fi
  if ! kill -"${graceful_signal}" "${pid}" 2>/dev/null; then
    session_pid_alive "${pid}" || return 0
    c_warn "向本会话 ${role} PID ${pid} 发送 ${graceful_signal} 失败，保留现场。"
    return 1
  fi

  wait_result=0
  wait_for_managed_exit "${pid}" "${role}" "${session_dir}" "${expected_start}" "${wait_s}" || wait_result=$?
  if (( wait_result == 0 )); then return 0; fi
  if (( wait_result == 2 )); then
    c_warn "PID ${pid} 在优雅退出等待期间身份改变，拒绝继续发信号。"
    return 1
  fi

  if ! pid_matches_session_role "${pid}" "${role}" "${session_dir}" "${expected_start}"; then
    session_pid_alive "${pid}" || return 0
    c_warn "PID ${pid} 在升级 TERM 前身份已改变，拒绝误杀。"
    return 1
  fi
  kill -TERM "${pid}" 2>/dev/null || true
  wait_result=0
  wait_for_managed_exit "${pid}" "${role}" "${session_dir}" "${expected_start}" "${MANAGED_TERM_WAIT_S}" || wait_result=$?
  if (( wait_result == 0 )); then return 0; fi
  if (( wait_result == 2 )); then
    c_warn "PID ${pid} 在 TERM 等待期间身份改变，拒绝继续升级。"
    return 1
  fi

  if ! pid_matches_session_role "${pid}" "${role}" "${session_dir}" "${expected_start}"; then
    session_pid_alive "${pid}" || return 0
    c_warn "PID ${pid} 在升级 KILL 前身份已改变，拒绝误杀。"
    return 1
  fi
  c_warn "PID ${pid} 在优雅退出与 TERM 后仍存活，升级 KILL。"
  kill -KILL "${pid}" 2>/dev/null || true
  wait_result=0
  wait_for_managed_exit "${pid}" "${role}" "${session_dir}" "${expected_start}" 2 || wait_result=$?
  if (( wait_result == 0 )); then return 0; fi
  c_err "PID ${pid} 在 KILL 后仍未确认退出或身份发生变化，保留状态文件。"
  return 1
}

# ------------------------------------------------------ orphan recorder -----
extract_bag_output() {
  local pid="$1" arg index
  local -a args=()
  mapfile -t args < <(tr '\0' '\n' <"/proc/${pid}/cmdline" 2>/dev/null) || true
  for (( index = 0; index < ${#args[@]}; index++ )); do
    arg="${args[index]}"
    if [[ "${arg}" == "-o" || "${arg}" == "--output" ]]; then
      (( index + 1 < ${#args[@]} )) || return 1
      printf '%s\n' "${args[index + 1]}"
      return 0
    elif [[ "${arg}" == --output=* ]]; then
      printf '%s\n' "${arg#--output=}"
      return 0
    elif [[ "${arg}" == *"ros2 bag record"* &&
            ( "${arg}" == *" -o" || "${arg}" == *" --output" ) &&
            $((index + 1)) -lt ${#args[@]} ]]; then
      printf '%s\n' "${args[index + 1]}"
      return 0
    fi
  done
  return 1
}

managed_bag_session_for_path() {
  local bag_path="$1" session_scope="${2:-}" root_real bag_real session_real
  root_real=$(readlink -m -- "${SESSIONS_ROOT}") || return 1
  bag_real=$(readlink -m -- "${bag_path}") || return 1
  [[ "$(basename -- "${bag_real}")" == bag ]] || return 1
  session_real=$(dirname -- "${bag_real}")
  [[ "$(dirname -- "${session_real}")" == "${root_real}" &&
     "$(basename -- "${session_real}")" =~ ^sim_[A-Za-z0-9_-]+$ ]] || return 1
  [[ -d "${session_real}" && ! -L "${session_real}" ]] || return 1
  if [[ -n "${session_scope}" ]]; then
    local wanted
    wanted=$(readlink -m -- "${session_scope}") || return 1
    [[ "${session_real}" == "${wanted}" ]] || return 1
  fi
  printf '%s\n' "${session_real}"
}

orphan_recorder_pid_matches() {
  local pid="$1" session_scope="${2:-}" expected_start="${3:-}"
  local cmdline process_cwd stdout_target bag_path session_real actual_start
  session_pid_alive "${pid}" || return 1
  cmdline=$(proc_cmdline_joined "${pid}") || return 1
  [[ "${cmdline}" == *"ros2 bag record"* ]] || return 1
  process_cwd=$(readlink -f "/proc/${pid}/cwd" 2>/dev/null) || return 1
  [[ "${process_cwd}" == "${WS_ROOT}" || "${process_cwd}" == "${WS_ROOT}/"* ]] || return 1
  bag_path=$(extract_bag_output "${pid}") || return 1
  session_real=$(managed_bag_session_for_path "${bag_path}" "${session_scope}") || return 1
  stdout_target=$(readlink -f "/proc/${pid}/fd/1" 2>/dev/null) || return 1
  # orphan 也要求 stdout 指向对应 bag.log；仅 argv 路径不足以区分同命令会话。
  [[ "${stdout_target}" == "${session_real}/bag.log" ]] || return 1
  if [[ -n "${expected_start}" ]]; then
    actual_start=$(proc_start_time "${pid}") || return 1
    [[ "${actual_start}" == "${expected_start}" ]] || return 1
  fi
}

stop_orphan_recorders() {
  # 有 session_scope 时只处理该会话；无状态恢复才扫描整个 recording root。
  # 后续参数是本次调用已经按 managed 身份处理过、或因缺少可信启动 tick
  # 明确禁止发信号的 PID。这样旧状态不会被“orphan 兜底扫描”绕过 fail-closed。
  local session_scope="${1:-}" pid start excluded_pid
  shift || true
  local -A excluded_pids=()
  for excluded_pid in "$@"; do
    [[ "${excluded_pid}" =~ ^[1-9][0-9]*$ ]] || continue
    excluded_pids["${excluded_pid}"]=1
  done
  local -a pids=() starts=()
  if [[ -n "${session_scope}" ]]; then
    session_dir_is_safe "${session_scope}" || return 1
  fi

  while read -r pid; do
    [[ "${pid}" == "$$" ]] && continue
    [[ -z "${excluded_pids[${pid}]:-}" ]] || continue
    if orphan_recorder_pid_matches "${pid}" "${session_scope}"; then
      start=$(proc_start_time "${pid}") || {
        c_warn "发现 orphan recorder PID ${pid} 但无法读取启动 tick，拒绝发信号。"
        continue
      }
      pids+=("${pid}")
      starts+=("${start}")
    fi
  done < <(ps -eo pid=)

  (( ${#pids[@]} > 0 )) || return 0
  c_warn "发现 ${#pids[@]} 个无状态但输出到本仓会话目录的 rosbag，先 SIGINT flush：${pids[*]}"

  local identity_lost=false attempt alive i
  for i in "${!pids[@]}"; do
    if orphan_recorder_pid_matches "${pids[i]}" "${session_scope}" "${starts[i]}"; then
      kill -INT "${pids[i]}" 2>/dev/null || true
    elif session_pid_alive "${pids[i]}"; then
      identity_lost=true
      c_warn "orphan PID ${pids[i]} 在首次发信号前身份已改变，跳过。"
    fi
  done
  local int_attempts=$((ORPHAN_INT_WAIT_S * 10))
  for (( attempt = 0; attempt <= int_attempts; attempt++ )); do
    alive=false
    for i in "${!pids[@]}"; do
      if orphan_recorder_pid_matches "${pids[i]}" "${session_scope}" "${starts[i]}"; then
        alive=true
      elif session_pid_alive "${pids[i]}" &&
           [[ "$(proc_start_time "${pids[i]}" 2>/dev/null || true)" == "${starts[i]}" ]]; then
        identity_lost=true
      fi
    done
    [[ "${alive}" == false ]] && break
    (( attempt == int_attempts )) || sleep 0.1
  done

  for i in "${!pids[@]}"; do
    if orphan_recorder_pid_matches "${pids[i]}" "${session_scope}" "${starts[i]}"; then
      kill -TERM "${pids[i]}" 2>/dev/null || true
    fi
  done
  local term_attempts=$((ORPHAN_TERM_WAIT_S * 10))
  for (( attempt = 0; attempt <= term_attempts; attempt++ )); do
    alive=false
    for i in "${!pids[@]}"; do
      if orphan_recorder_pid_matches "${pids[i]}" "${session_scope}" "${starts[i]}"; then
        alive=true
      elif session_pid_alive "${pids[i]}" &&
           [[ "$(proc_start_time "${pids[i]}" 2>/dev/null || true)" == "${starts[i]}" ]]; then
        identity_lost=true
      fi
    done
    [[ "${alive}" == false ]] && break
    (( attempt == term_attempts )) || sleep 0.1
  done

  for i in "${!pids[@]}"; do
    if orphan_recorder_pid_matches "${pids[i]}" "${session_scope}" "${starts[i]}"; then
      c_warn "orphan rosbag PID ${pids[i]} 在 SIGINT/TERM 后仍存活，升级 KILL。"
      kill -KILL "${pids[i]}" 2>/dev/null || true
    fi
  done
  sleep 0.1

  local remaining=false
  for i in "${!pids[@]}"; do
    if session_pid_alive "${pids[i]}" &&
       [[ "$(proc_start_time "${pids[i]}" 2>/dev/null || true)" == "${starts[i]}" ]]; then
      remaining=true
    fi
  done
  if [[ "${remaining}" == true || "${identity_lost}" == true ]]; then
    c_err "至少一个 orphan recorder 未能在保持身份校验的前提下确认退出。"
    return 1
  fi
  return 0
}

# --------------------------------------------------------- start guard ------
start_guard_error() {
  local status="$1"
  trap - ERR
  exit "${status}"
}

start_guard_cleanup() {
  # 只清理，不 exit；调用方保留原始返回码。任何无法证明身份/收尾的现场都保留。
  local status="${1:-1}" cleanup_failed=false recovered
  [[ "${START_GUARD_ACTIVE}" == true ]] || return 0
  START_GUARD_ACTIVE=false
  local restore_errexit=false
  case "$-" in *e*) restore_errexit=true ;; esac
  set +e
  [[ "${status}" -ne 0 ]] || status=1
  c_err "start 在 ready 前异常退出（status=${status}），回收本会话子进程 ..."

  if [[ -n "${START_SESSION_DIR}" && -d "${START_SESSION_DIR}" ]] &&
     session_dir_is_safe "${START_SESSION_DIR}"; then
    if [[ -z "${START_BAG_PID}" && -e "${START_SESSION_DIR}/bag.pid" ]]; then
      recovered=$(read_single_line_file "${START_SESSION_DIR}/bag.pid") || cleanup_failed=true
      [[ "${cleanup_failed}" == true ]] || START_BAG_PID="${recovered}"
    fi
    if [[ -z "${START_LAUNCH_PID}" && -e "${START_SESSION_DIR}/launch.pid" ]]; then
      recovered=$(read_single_line_file "${START_SESSION_DIR}/launch.pid") || cleanup_failed=true
      [[ "${cleanup_failed}" == true ]] || START_LAUNCH_PID="${recovered}"
    fi
    if [[ -z "${START_BAG_START_TIME}" && -e "${START_SESSION_DIR}/bag.start_time" ]]; then
      recovered=$(read_single_line_file "${START_SESSION_DIR}/bag.start_time") || cleanup_failed=true
      [[ "${cleanup_failed}" == true ]] || START_BAG_START_TIME="${recovered}"
    fi
    if [[ -z "${START_LAUNCH_START_TIME}" && -e "${START_SESSION_DIR}/launch.start_time" ]]; then
      recovered=$(read_single_line_file "${START_SESSION_DIR}/launch.start_time") || cleanup_failed=true
      [[ "${cleanup_failed}" == true ]] || START_LAUNCH_START_TIME="${recovered}"
    fi
  fi
  LAUNCH_START_TIME="${START_LAUNCH_START_TIME}"
  BAG_START_TIME="${START_BAG_START_TIME}"

  if [[ -n "${START_BAG_PID}" ]]; then
    if [[ -n "${START_BAG_START_TIME}" ]]; then
      stop_managed_pid "${START_BAG_PID}" bag "${START_SESSION_DIR}" INT 30 || cleanup_failed=true
    elif session_pid_alive "${START_BAG_PID}"; then
      c_warn "bag PID ${START_BAG_PID} 缺少启动 tick，拒绝直接发信号；保留现场。"
      cleanup_failed=true
    fi
  fi
  if [[ -n "${START_SESSION_DIR}" ]] && session_dir_is_safe "${START_SESSION_DIR}"; then
    stop_orphan_recorders "${START_SESSION_DIR}" "${START_BAG_PID}" || cleanup_failed=true
  fi
  if [[ -n "${START_LAUNCH_PID}" ]]; then
    if [[ -n "${START_LAUNCH_START_TIME}" ]]; then
      stop_managed_pid "${START_LAUNCH_PID}" launch "${START_SESSION_DIR}" INT 60 || cleanup_failed=true
    elif session_pid_alive "${START_LAUNCH_PID}"; then
      c_warn "launch PID ${START_LAUNCH_PID} 缺少启动 tick，拒绝直接发信号；保留现场。"
      cleanup_failed=true
    fi
  fi
  # recorder 已按 session_dir 精确处理；这里只清仿真，避免越界回收另一会话。
  clean_sim_runtime --clean-sim-only "${START_SESSION_DIR}" || cleanup_failed=true

  local finalize_ok=true
  if [[ "${START_BAG_STARTED}" == true ]]; then
    if bag_sqlite_exists "${START_SESSION_DIR}/bag"; then
      ensure_bag_readable "${START_SESSION_DIR}" || finalize_ok=false
    else
      c_warn "recorder 已启动但没有可确认的 sqlite bag；保留现场供 stop 重试。"
      finalize_ok=false
    fi
  fi
  if [[ "${cleanup_failed}" == false && "${finalize_ok}" == true ]]; then
    remove_state_file || cleanup_failed=true
  fi
  if [[ "${cleanup_failed}" == true || "${finalize_ok}" == false ]]; then
    c_err "异常会话尚未完整收尾；保留 ${STATE_FILE} 供 stop 重试。"
  fi
  c_err "现场保留在 ${START_SESSION_DIR:-（会话目录尚未创建）}。"
  if [[ "${restore_errexit}" == true ]]; then set -e; fi
  return 0
}

start_guard_exit() {
  local status="${1:-1}"
  trap - EXIT ERR INT TERM HUP
  [[ "${status}" -ne 0 ]] || status=1
  start_guard_cleanup "${status}" || true
  exit "${status}"
}

arm_start_guard() {
  START_GUARD_ACTIVE=true
  trap 'start_guard_error "$?"' ERR
  trap 'exit 130' INT
  trap 'exit 143' TERM
  trap 'exit 129' HUP
  # source 后直接测试函数时没有 runtime handler，仍需自己的 EXIT cleanup。
  if [[ "${RUNTIME_EXIT_TRAP_ACTIVE}" != true ]]; then
    trap 'start_guard_exit "$?"' EXIT
    START_GUARD_OWN_EXIT_TRAP=true
  fi
}

disarm_start_guard() {
  START_GUARD_ACTIVE=false
  trap - ERR INT TERM HUP
  if [[ "${START_GUARD_OWN_EXIT_TRAP}" == true ]]; then
    trap - EXIT
    START_GUARD_OWN_EXIT_TRAP=false
  fi
}

# -------------------------------------------------------------- bag ---------
bag_sqlite_exists() {
  local session_or_bag="$1" bag_dir
  if [[ "${session_or_bag}" == */bag ]]; then
    bag_dir="${session_or_bag}"
    [[ -d "${bag_dir}" && ! -L "${bag_dir}" ]] || return 1
  else
    bag_dir="${session_or_bag}/bag"
    bag_dir_is_safe "${session_or_bag}" || return 1
  fi
  find -P "${bag_dir}" -maxdepth 1 -type f -name '*.db3' -print -quit 2>/dev/null | grep -q .
}

ensure_bag_readable() {
  local session_dir="$1" bag_dir bag_log
  session_dir_is_safe "${session_dir}" || return 1
  bag_dir="${session_dir}/bag"
  bag_log="${session_dir}/bag.log"
  bag_dir_is_safe "${session_dir}" || return 1
  [[ ! -L "${bag_log}" ]] || return 1
  if ! bag_sqlite_exists "${bag_dir}"; then
    c_err "bag 目录或 sqlite 数据文件不存在：${bag_dir}"
    return 1
  fi
  if [[ -f "${bag_dir}/metadata.yaml" && ! -L "${bag_dir}/metadata.yaml" ]] &&
     timeout 60 ros2 bag info "${bag_dir}" >/dev/null 2>&1; then
    return 0
  fi

  c_warn "bag metadata 缺失或不可读；运行 ros2 bag reindex 恢复索引（原始 db3 不改写）。"
  if ! timeout 180 ros2 bag reindex "${bag_dir}" >>"${bag_log}" 2>&1; then
    c_err "ros2 bag reindex 失败，现场保留在 ${session_dir}；查看 ${bag_log}。"
    return 1
  fi
  if ! timeout 60 ros2 bag info "${bag_dir}" >/dev/null 2>&1; then
    c_err "reindex 后 bag 仍不可读，现场保留在 ${session_dir}。"
    return 1
  fi
  c_info "bag metadata 已由 reindex 恢复并通过 bag info。"
}

clean_sim_runtime() {
  # 父 shell 持有 runtime lock。cleaner 是受控的短命子进程，因此把同一个已加锁
  # 的 fd 传给它作 handoff；cleaner 只校验并关闭该 fd，绝不能 flock -u，否则会
  # 解开父 shell 的锁。launch/rosbag 等长期子进程仍走 close_runtime_lock_for_child。
  (
    cd "${WS_ROOT}" || exit 1
    if [[ "${RUNTIME_LOCK_FD:-}" =~ ^[0-9]+$ ]]; then
      SESSIONS_ROOT="${SESSIONS_ROOT}" \
      ITL_SENTRYNAV_RUNTIME_LOCK_HELD=1 \
      ITL_SENTRYNAV_RUNTIME_LOCK_FD="${RUNTIME_LOCK_FD}" \
        ./scripts/clean_sim_runtime.sh "$@"
    else
      SESSIONS_ROOT="${SESSIONS_ROOT}" \
        ./scripts/clean_sim_runtime.sh "$@"
    fi
  )
}

# ---------------------------------------------------------------- stop ------
do_stop() {
  local control_ok=true bag_readable=true bag_expected=false bag_info=""
  local runtime_clean=true
  if ! read_state; then
    c_err "当前会话状态不可安全读取，拒绝执行 stop；保留状态文件和现场。"
    return 1
  fi
  setup_ros
  if [[ -z "${SESSION_DIR}" ]]; then
    c_warn "没有进行中的会话记录（${STATE_FILE} 不存在）。检查本仓 orphan bag 后再清仿真。"
    stop_orphan_recorders || control_ok=false
    clean_sim_runtime --clean || control_ok=false
    [[ "${control_ok}" == true ]]
    return
  fi

  # 1. recorder：先按状态身份精确停止；身份不明时宁可保留，不交给宽泛 cleaner。
  if [[ -n "${BAG_PID:-}" ]]; then
    if session_pid_alive "${BAG_PID}"; then
      if pid_matches_session_role "${BAG_PID}" bag "${SESSION_DIR}"; then
        c_info "停止录制器 (PID ${BAG_PID})，等待 bag flush ..."
        stop_managed_pid "${BAG_PID}" bag "${SESSION_DIR}" INT 30 || control_ok=false
      else
        c_warn "状态中的 bag PID ${BAG_PID} 已被其它进程复用或缺少可信身份，拒绝误杀。"
        control_ok=false
      fi
    else
      c_info "录制器已不在运行。"
    fi
  fi
  stop_orphan_recorders "${SESSION_DIR}" "${BAG_PID:-}" || control_ok=false

  # 2. launch：同样固定 start tick，并在每一级升级前再次核验。
  if [[ -n "${LAUNCH_PID:-}" ]]; then
    if session_pid_alive "${LAUNCH_PID}"; then
      if pid_matches_session_role "${LAUNCH_PID}" launch "${SESSION_DIR}"; then
        c_info "停止仿真 launch (PID ${LAUNCH_PID}) ..."
        stop_managed_pid "${LAUNCH_PID}" launch "${SESSION_DIR}" INT 60 || control_ok=false
      else
        c_warn "状态中的 launch PID ${LAUNCH_PID} 已被其它进程复用或缺少可信身份，拒绝误杀。"
        control_ok=false
      fi
    else
      c_info "仿真 launch 已不在运行。"
    fi
  fi

  # 3. 只清仿真。即使这里失败，也必须继续做 bag finalize，不能丢证据。
  c_info "执行仿真零残留门禁（recorder 已按本会话精确处理）..."
  clean_sim_runtime --clean-sim-only "${SESSION_DIR}" || control_ok=false

  # 4. bag finalize。bag_started/ready 或留下 bag 目录/PID 都意味着应有数据。
  case "${SESSION_STAGE:-}" in bag_started|ready) bag_expected=true ;; esac
  [[ -n "${BAG_PID:-}" || -d "${SESSION_DIR}/bag" ]] && bag_expected=true
  if [[ "${bag_expected}" == true ]]; then
    if ensure_bag_readable "${SESSION_DIR}" &&
       bag_info=$(timeout 60 ros2 bag info "${SESSION_DIR}/bag" 2>/dev/null); then
      bag_readable=true
    else
      bag_readable=false
    fi
  else
    c_info "会话停在 ${SESSION_STAGE:-unknown} 阶段，recorder 尚未启动；跳过 bag finalize。"
  fi

  # 当前状态只代表当前会话：即使最终全局 --check 发现另一会话 recorder，
  # 当前 bag 已闭合且自身 PID 已确认退出时也应删除 current_session.env；返回值仍非零。
  if [[ "${bag_readable}" == true && "${control_ok}" == true ]]; then
    remove_state_file || control_ok=false
  else
    c_warn "bag 或当前会话清理尚未闭合；保留 ${STATE_FILE} 供 stop 重试。"
  fi

  c_info "==================== 会话数据摘要 ===================="
  c_info "会话目录: ${SESSION_DIR}"
  c_info "  bag 数据:   ${SESSION_DIR}/bag"
  c_info "  launch 日志: ${SESSION_DIR}/sim.log"
  c_info "  QoS 覆盖:   ${SESSION_DIR}/qos_overrides.yaml"
  if [[ "${bag_expected}" == true && -d "${SESSION_DIR}/bag" ]]; then
    local size
    size=$(du -sh "${SESSION_DIR}/bag" 2>/dev/null | cut -f1 || true)
    c_info "  bag 体积:   ${size:-unknown}"
    if [[ "${bag_readable}" == true ]]; then
      printf '%s\n' "${bag_info}" \
        | grep -E "^(Duration|Messages|Topic information|[[:space:]]+Topic:)" | head -40 || true
    else
      c_warn "  bag 当前不可由 ros2 bag info 读取；摘要与话题计数不可用。"
    fi
  fi

  if [[ "${bag_expected}" == true && "${bag_readable}" == true ]]; then
    c_info "必要话题后置检查："
    local missing_topics=() t count
    for t in "${ESSENTIAL_TOPICS[@]}"; do
      count=$(printf '%s\n' "${bag_info}" \
        | grep -F "Topic: ${t} " | grep -oE 'Count: [0-9]+' | grep -oE '[0-9]+' || true)
      count="${count:-0}"
      if (( count > 0 )); then
        c_info "  ${t}: ${count} 条"
      else
        c_warn "  ${t}: 0 条 ←复盘缺数据，查 bag.log 与会话期间的发布者"
        missing_topics+=("${t}")
      fi
    done
    if (( ${#missing_topics[@]} > 0 )); then
      c_warn "⚠ ${#missing_topics[@]} 个必要话题零消息：${missing_topics[*]}"
    fi
  elif [[ "${bag_expected}" == true ]]; then
    c_warn "必要话题后置检查跳过：bag finalize/reindex 失败。"
  fi

  c_info "per-node 日志: ~/.ros/log/<launch 时间戳>/（launch 自动落盘）"
  c_info "复盘时把会话目录路径给 AI 即可（bag + sim.log 全在里面）。"

  # 全局检查只检查，不向另一会话发信号；它影响返回码，不回滚当前状态删除。
  clean_sim_runtime --check || runtime_clean=false
  [[ "${bag_readable}" == true && "${control_ok}" == true && "${runtime_clean}" == true ]]
}

# ------------------------------------------------------------- status ------
do_status() {
  if ! read_state; then
    c_err "当前会话状态不可安全读取，拒绝执行 status。"
    return 1
  fi
  if [[ -z "${SESSION_DIR}" || ! -d "${SESSION_DIR}" ]]; then
    c_info "当前没有进行中的录制会话。"
    return 0
  fi
  c_info "会话目录: ${SESSION_DIR}"
  if pid_matches_session_role "${LAUNCH_PID:-}" launch "${SESSION_DIR}"; then
    c_info "  仿真 launch: 运行中 (PID ${LAUNCH_PID})"
  elif session_pid_alive "${LAUNCH_PID:-}"; then
    c_warn "  仿真 launch: 状态 PID 已被其它进程复用或缺少可信 start tick"
  else
    c_info "  仿真 launch: 已退出"
  fi
  if pid_matches_session_role "${BAG_PID:-}" bag "${SESSION_DIR}"; then
    c_info "  bag 录制:   运行中 (PID ${BAG_PID})"
  elif session_pid_alive "${BAG_PID:-}"; then
    c_warn "  bag 录制:   状态 PID 已被其它进程复用或缺少可信 start tick"
  else
    c_info "  bag 录制:   已停止"
  fi
  if [[ -d "${SESSION_DIR}/bag" ]]; then
    c_info "  bag 体积:   $(du -sh "${SESSION_DIR}/bag" 2>/dev/null | cut -f1)"
  fi
  setup_ros
  local n_nodes="" state n
  n_nodes=$(timeout 10 ros2 node list 2>/dev/null | wc -l) || true
  c_info "  当前 ROS 节点数: ${n_nodes}"
  for n in "${NAV2_NODES[@]}"; do
    state=$(timeout 5 ros2 lifecycle get "/${n}" 2>/dev/null | tail -1) || state="(查询失败)"
    c_info "  /${n}: ${state:-未起}"
  done
}

ensure_recording_root_and_check_disk() {
  mkdir -p -- "${SESSIONS_ROOT}"
  local free_mb
  free_mb=$(df -Pm -- "${SESSIONS_ROOT}" | awk 'NR==2{print $4}')
  [[ "${free_mb}" =~ ^[0-9]+$ ]] || {
    c_err "无法读取会话分区剩余空间：${SESSIONS_ROOT}"
    return 1
  }
  if (( free_mb < 3072 )); then
    c_err "会话分区剩余 ${free_mb} MB (< 3 GB)，录制有写满风险。先清理再跑。"
    return 1
  fi
  c_info "会话分区剩余 $((free_mb / 1024)) GB（${SESSIONS_ROOT}）。"
}

# -------------------------------------------------------------- start ------
do_start() {
  local use_rviz=false headless=true world="height_gate_test" profile="force" note=""
  local full=false lidar_mount="legacy"
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --rviz) use_rviz=true ;;
      --gui) headless=false ;;
      --world) [[ $# -ge 2 ]] || { c_err "--world 缺少参数"; return 2; }; world="$2"; shift ;;
      --profile) [[ $# -ge 2 ]] || { c_err "--profile 缺少参数"; return 2; }; profile="$2"; shift ;;
      --note) [[ $# -ge 2 ]] || { c_err "--note 缺少参数"; return 2; }; note="$2"; shift ;;
      --full) full=true ;;
      --lidar-mount) [[ $# -ge 2 ]] || { c_err "--lidar-mount 缺少参数"; return 2; }; lidar_mount="$2"; shift ;;
      *) c_err "未知参数: $1"; return 2 ;;
    esac
    shift
  done

  setup_ros
  if ! read_state; then
    c_err "当前会话状态不可安全读取，拒绝覆盖或启动新会话。"
    return 1
  fi
  if [[ -n "${SESSION_DIR}" ]]; then
    c_warn "检测到旧会话状态 ${SESSION_DIR}（stage=${SESSION_STAGE:-unknown}），先执行 stop ..."
    do_stop || {
      c_err "旧会话未能完整收尾，拒绝覆盖 current_session.env。"
      return 1
    }
  fi
  # 无状态时允许一次受限全局 orphan 恢复；有状态路径从不走这里。
  stop_orphan_recorders || return 1
  ensure_recording_root_and_check_disk || return 1

  local stamp session_dir actual_stamp
  stamp="$(date +%Y%m%d_%H%M%S)"
  create_session_dir "${stamp}" || return 1
  session_dir="${NEW_SESSION_DIR}"
  actual_stamp="${NEW_SESSION_STAMP}"
  START_SESSION_DIR="${session_dir}"
  START_BAG_STARTED=false
  write_state prepared "${session_dir}" || return 1
  arm_start_guard

  local git_head="unknown" git_branch="unknown" git_dirty=""
  git_head=$(git -C "${WS_ROOT}" rev-parse --short HEAD 2>/dev/null) || true
  git_branch=$(git -C "${WS_ROOT}" rev-parse --abbrev-ref HEAD 2>/dev/null) || true
  [[ -n "$(git -C "${WS_ROOT}" status --porcelain 2>/dev/null)" ]] && git_dirty="(dirty)"

  c_info "启动前零残留门禁 ..."
  clean_sim_runtime --clean

  local launch_pid launch_start
  c_info "后台启动 simulation_bringup（world=${world}, profile=${profile}, lidar_mount=${lidar_mount}, rviz=${use_rviz}, gui=$([[ ${headless} == false ]] && echo true || echo false)）..."
  (
    close_runtime_lock_for_child
    cd "${WS_ROOT}"
    [[ ! -L "${session_dir}/sim.log" ]] || exit 1
    : >"${session_dir}/sim.log"
    nohup env --default-signal=INT --default-signal=QUIT --default-signal=TERM \
      "ITL_SENTRYNAV_SESSION_DIR=${session_dir}" \
      ros2 launch sentry_simulation simulation_bringup.launch.py \
      "world:=${world}" "drive_profile:=${profile}" "lidar_mount:=${lidar_mount}" \
      "headless:=${headless}" "use_rviz:=${use_rviz}" \
      >"${session_dir}/sim.log" 2>&1 &
    write_atomic_line "${session_dir}/launch.pid" "$!"
  )
  launch_pid=$(read_single_line_file "${session_dir}/launch.pid")
  START_LAUNCH_PID="${launch_pid}"
  launch_start=$(capture_pid_start_time "${launch_pid}" "${session_dir}/launch.start_time")
  START_LAUNCH_START_TIME="${launch_start}"
  LAUNCH_START_TIME="${launch_start}"
  write_state launch_started "${session_dir}" "${launch_pid}" "" "${launch_start}" ""
  c_info "仿真 PID ${launch_pid}，日志: ${session_dir}/sim.log"

  c_info "等待 Nav2 lifecycle active（最长 ${NAV2_WAIT_S}s）..."
  local deadline=$((SECONDS + NAV2_WAIT_S)) all_active=false n state ok
  while (( SECONDS < deadline )); do
    ok=1
    for n in "${NAV2_NODES[@]}"; do
      state=$(timeout 5 ros2 lifecycle get "/${n}" 2>/dev/null | tail -1) || state=""
      is_nav2_active_state "${state}" || ok=0
    done
    if (( ok )); then all_active=true; break; fi
    if ! pid_matches_session_role "${launch_pid}" launch "${session_dir}" "${launch_start}"; then
      if ! session_pid_alive "${launch_pid}"; then
        c_err "launch 进程提前退出！最近日志："
      else
        c_err "launch PID 身份在等待期间改变！最近日志："
      fi
      tail -30 "${session_dir}/sim.log" >&2 || true
      return 1
    fi
    sleep 5
  done
  if [[ "${all_active}" != true ]]; then
    c_err "超时：Nav2 未全部 active。日志保留，但 start guard 会自动清场："
    tail -30 "${session_dir}/sim.log" >&2 || true
    return 1
  fi
  c_info "Nav2 已 active。"

  c_info "检测各话题发布者 QoS（约 10-20s）..."
  local overrides="${session_dir}/qos_overrides.yaml"
  local topics=() detected_best_effort=() override_topics=() t info
  local -A override_seen=()
  mapfile -t topics < <(timeout 15 ros2 topic list 2>/dev/null) || true
  for t in "${topics[@]}"; do
    info=$(timeout 5 ros2 topic info -v "${t}" 2>/dev/null) || continue
    if grep -q "Reliability: BEST_EFFORT" <<<"${info}"; then
      detected_best_effort+=("${t}")
      override_seen["${t}"]=1
      override_topics+=("${t}")
    fi
  done
  for t in "${KNOWN_BEST_EFFORT[@]}"; do
    if [[ -z "${override_seen[${t}]:-}" ]]; then
      override_seen["${t}"]=1
      override_topics+=("${t}")
      c_warn "${t} 未由 topic info 检出；仍按已知契约写入 Best Effort override。"
    fi
  done
  [[ ! -L "${overrides}" ]] || return 1
  {
    echo "# 自动生成：探测到的 BEST_EFFORT 话题 + 本仓关键话题强制契约。"
    echo "# Humble rosbag2 本身会适配已发现 publisher；本表用于显式化和发现顺序边界防御。"
    echo "# 生成时间: $(date -Is)"
    for t in "${override_topics[@]}"; do
      printf '%s:\n  reliability: best_effort\n  durability: volatile\n  history: keep_last\n  depth: 10\n' "${t}"
    done
  } >"${overrides}"
  c_info "QoS overrides 共 ${#override_topics[@]} 个（动态检出 ${#detected_best_effort[@]} 个）。"

  local -a exclude_args=()
  if [[ "${full}" == true ]]; then
    c_info "--full：全量录制（约 1.1 GB/min，注意磁盘）。"
  else
    exclude_args=(-x "${DEFAULT_EXCLUDE_REGEX}")
    c_info "瘦身录制（排除冗余点云副本与 /path，实测约 330 MB/min）；--full 可全量。"
  fi

  local bag_pid bag_start
  c_info "开始录制（$([[ ${full} == true ]] && echo 全量 || echo 瘦身)）-> ${session_dir}/bag"
  (
    close_runtime_lock_for_child
    cd "${WS_ROOT}"
    [[ ! -L "${session_dir}/bag.log" ]] || exit 1
    : >"${session_dir}/bag.log"
    nohup env --default-signal=INT --default-signal=QUIT --default-signal=TERM \
      ros2 bag record -a "${exclude_args[@]}" \
      --qos-profile-overrides-path "${overrides}" -o "${session_dir}/bag" \
      >"${session_dir}/bag.log" 2>&1 &
    write_atomic_line "${session_dir}/bag.pid" "$!"
  )
  bag_pid=$(read_single_line_file "${session_dir}/bag.pid")
  START_BAG_PID="${bag_pid}"
  bag_start=$(capture_pid_start_time "${bag_pid}" "${session_dir}/bag.start_time")
  START_BAG_START_TIME="${bag_start}"
  BAG_START_TIME="${bag_start}"
  START_BAG_STARTED=true
  write_state bag_started "${session_dir}" "${launch_pid}" "${bag_pid}" "${launch_start}" "${bag_start}"

  sleep 8
  if ! pid_matches_session_role "${bag_pid}" bag "${session_dir}" "${bag_start}"; then
    c_err "录制器启动即退出或身份不匹配！日志："
    tail -20 "${session_dir}/bag.log" >&2 || true
    return 1
  fi
  local bag_size
  bag_size=$(du -sm "${session_dir}/bag" 2>/dev/null | cut -f1 || true)
  c_info "录制器运行中 (PID ${bag_pid})，bag 当前 ${bag_size:-0} MB。"

  cat >"${session_dir}/SESSION.md" <<EOF
# 仿真录制会话 ${actual_stamp}

- 时间: $(date -Is)
- 代码版本: ${git_branch} @ ${git_head} ${git_dirty}
- launch: simulation_bringup.launch.py world:=${world} drive_profile:=${profile} lidar_mount:=${lidar_mount} use_rviz:=${use_rviz} headless:=${headless}
- 录制模式: $([[ ${full} == true ]] && echo 全量 || echo "瘦身（排除 ${DEFAULT_EXCLUDE_REGEX}）")
- 环境: ROS_DOMAIN_ID=${ROS_DOMAIN_ID} RMW=${RMW_IMPLEMENTATION}
- 备注: ${note:-（无）}

## 数据位置

| 数据 | 路径 |
|---|---|
| bag（$([[ ${full} == true ]] && echo "全量（ros2 bag -a）" || echo "瘦身：-a 后排除四类冗余/诊断话题")，含 /rosout） | \`bag/\` |
| launch 全量输出 | \`sim.log\` |
| 录制器输出 | \`bag.log\` |
| QoS 覆盖表 | \`qos_overrides.yaml\` |
| per-node 日志 | \`~/.ros/log/<launch 时间戳>/\` |

## 复盘提示

判据输出建议 tee 进本目录，例如：

    ros2 run sentry_simulation verify_obstacle_avoidance 2>&1 | tee ${session_dir}/verify_obstacle.log
EOF
  write_state ready "${session_dir}" "${launch_pid}" "${bag_pid}" "${launch_start}" "${bag_start}"
  disarm_start_guard

  c_info "==================== 会话已就绪 ===================="
  c_info "现在可以在 RViz 里发 Goal / 跑判据了。判据输出建议 tee："
  c_info "  ros2 run sentry_simulation verify_obstacle_avoidance 2>&1 | tee ${session_dir}/verify_obstacle.log"
  c_info "查看进度:  ./scripts/run_with_recording.sh status"
  c_info "测完停止:  ./scripts/run_with_recording.sh stop   （会先 flush bag 再清场）"
  c_info "⚠ 测试期间请用本脚本 stop；通用 clean 不做 bag 后置检查、摘要和状态收尾。"
}

# -------------------------------------------------------------- state -------
resolve_optional_start() {
  local pid="$1" _sidecar_file="$2"
  local supplied="${3:-}" value
  # 不要在同一个 local 声明中用 value="${supplied}"：Bash 会按声明前的
  # 环境展开右值，显式传入的 tick 会因此被意外丢掉。
  value="${supplied}"
  [[ -n "${pid}" ]] || { printf '%s\n' ""; return 0; }
  # PID 一旦进入状态文件，启动 tick 必须来自“取得 PID 后”的同一调用方。
  # 这里不能再读取可变的 /proc，也不能从 sidecar 或当前复用的 PID 推导身份。
  [[ "${value}" =~ ^[1-9][0-9]*$ ]] || return 1
  printf '%s\n' "${value}"
}

write_state() {
  # 状态文件是受限纯文本，不 source 外部内容；临时文件原子替换。
  local stage="$1" session_dir="$2" launch_pid="${3:-}" bag_pid="${4:-}"
  local launch_start="${5:-}" bag_start="${6:-}" tmp resolved_launch resolved_bag
  state_file_is_safe || return 1
  session_dir_is_safe "${session_dir}" || return 1
  [[ "${stage}" =~ ^(prepared|launch_started|bag_started|ready)$ ]] || return 1
  [[ -z "${launch_pid}" || "${launch_pid}" =~ ^[1-9][0-9]*$ ]] || return 1
  [[ -z "${bag_pid}" || "${bag_pid}" =~ ^[1-9][0-9]*$ ]] || return 1

  resolved_launch=$(resolve_optional_start "${launch_pid}" "${session_dir}/launch.start_time" "${launch_start}") || return 1
  resolved_bag=$(resolve_optional_start "${bag_pid}" "${session_dir}/bag.start_time" "${bag_start}") || return 1
  launch_start="${resolved_launch}"
  bag_start="${resolved_bag}"
  case "${stage}" in
    prepared)
      [[ -z "${launch_pid}" && -z "${bag_pid}" && -z "${launch_start}" && -z "${bag_start}" ]] || return 1
      ;;
    launch_started)
      [[ -n "${launch_pid}" && -n "${launch_start}" && -z "${bag_pid}" && -z "${bag_start}" ]] || return 1
      ;;
    bag_started|ready)
      # 部分异常状态允许 launch 已退出/尚未登记，但 bag PID 必须绑定 start tick。
      [[ -n "${bag_pid}" && -n "${bag_start}" ]] || return 1
      [[ -z "${launch_pid}" && -z "${launch_start}" ||
         -n "${launch_pid}" && -n "${launch_start}" ]] || return 1
      ;;
  esac

  mkdir -p -- "${SESSIONS_ROOT}" || return 1
  if [[ -n "${launch_pid}" ]]; then
    write_atomic_line "${session_dir}/launch.pid" "${launch_pid}" || return 1
    write_atomic_line "${session_dir}/launch.start_time" "${launch_start}" || return 1
  fi
  if [[ -n "${bag_pid}" ]]; then
    write_atomic_line "${session_dir}/bag.pid" "${bag_pid}" || return 1
    write_atomic_line "${session_dir}/bag.start_time" "${bag_start}" || return 1
  fi
  tmp=$(mktemp "${STATE_FILE}.tmp.XXXXXX") || return 1
  if ! {
    printf 'SESSION_DIR=%s\n' "${session_dir}"
    printf 'LAUNCH_PID=%s\n' "${launch_pid}"
    printf 'BAG_PID=%s\n' "${bag_pid}"
    printf 'SESSION_STAGE=%s\n' "${stage}"
    printf 'LAUNCH_START_TIME=%s\n' "${launch_start}"
    printf 'BAG_START_TIME=%s\n' "${bag_start}"
  } >"${tmp}"; then
    rm -f -- "${tmp}"
    return 1
  fi
  chmod 600 -- "${tmp}" 2>/dev/null || true
  if ! mv -f -- "${tmp}" "${STATE_FILE}"; then
    rm -f -- "${tmp}"
    return 1
  fi
}

read_state() {
  LAUNCH_PID="" BAG_PID="" SESSION_DIR="" SESSION_STAGE=""
  LAUNCH_START_TIME="" BAG_START_TIME="" STATE_READ_ERROR=false LEGACY_STATE_NO_START=false
  STATE_HAS_LAUNCH_START_KEY=false STATE_HAS_BAG_START_KEY=false
  state_file_is_safe || {
    STATE_READ_ERROR=true
    c_err "状态文件路径不安全，拒绝读取：${STATE_FILE}"
    return 1
  }
  [[ -e "${STATE_FILE}" ]] || return 0
  [[ -f "${STATE_FILE}" ]] || {
    STATE_READ_ERROR=true
    c_err "状态路径不是普通文件，拒绝读取：${STATE_FILE}"
    return 1
  }

  local line key value saw_line=false recovered
  declare -A seen_keys=()
  while IFS= read -r line || [[ -n "${line}" ]]; do
    [[ -z "${line}" ]] && continue
    saw_line=true
    [[ "${line}" == *=* ]] || {
      STATE_READ_ERROR=true
      c_err "状态文件包含无法解析的行，拒绝使用：${STATE_FILE}"
      continue
    }
    key="${line%%=*}"
    value="${line#*=}"
    [[ "${value}" != *$'\r'* ]] || {
      STATE_READ_ERROR=true
      c_err "状态文件包含 CR 字符，拒绝使用：${STATE_FILE}"
      continue
    }
    [[ "${value}" == "''" || "${value}" == '""' ]] && value=""
    case "${key}" in
      SESSION_DIR|LAUNCH_PID|BAG_PID|SESSION_STAGE|LAUNCH_START_TIME|BAG_START_TIME)
        if [[ -n "${seen_keys[${key}]:-}" ]]; then
          STATE_READ_ERROR=true
          c_err "状态文件重复字段 ${key}，拒绝使用：${STATE_FILE}"
        else
          seen_keys["${key}"]=1
          case "${key}" in
            SESSION_DIR) SESSION_DIR="${value}" ;;
            LAUNCH_PID) LAUNCH_PID="${value}" ;;
            BAG_PID) BAG_PID="${value}" ;;
            SESSION_STAGE) SESSION_STAGE="${value}" ;;
            LAUNCH_START_TIME)
              STATE_HAS_LAUNCH_START_KEY=true
              LAUNCH_START_TIME="${value}"
              ;;
            BAG_START_TIME)
              STATE_HAS_BAG_START_KEY=true
              BAG_START_TIME="${value}"
              ;;
          esac
        fi
        ;;
      *)
        STATE_READ_ERROR=true
        c_err "状态文件包含未知字段 ${key}，拒绝使用：${STATE_FILE}"
        ;;
    esac
  done <"${STATE_FILE}"

  [[ "${saw_line}" == true ]] || {
    STATE_READ_ERROR=true
    c_err "状态文件为空，拒绝把它当作无活动会话：${STATE_FILE}"
  }
  [[ -n "${SESSION_DIR}" && -n "${SESSION_STAGE}" ]] || STATE_READ_ERROR=true
  if [[ -n "${SESSION_DIR}" ]] && ! session_dir_is_safe "${SESSION_DIR}"; then
    STATE_READ_ERROR=true
    c_err "状态文件的 SESSION_DIR 不在本仓库会话根的直接 sim_* 子目录：${STATE_FILE}"
  fi

  # 不从 sidecar 启动 tick 回填状态文件。sidecar 只供 start guard 在状态文件
  # 尚未完成时恢复现场；如果旧四字段状态旁边恰好残留 sidecar，也必须继续按
  # legacy 处理，不能把不可验证的旧 PID 升级成可发信号身份。
  local required_key legacy_shape=false new_shape=false
  for required_key in SESSION_DIR LAUNCH_PID BAG_PID SESSION_STAGE; do
    if [[ -z "${seen_keys[${required_key}]:-}" ]]; then
      STATE_READ_ERROR=true
      c_err "状态文件缺少字段 ${required_key}，拒绝使用：${STATE_FILE}"
    fi
  done
  if [[ "${STATE_HAS_LAUNCH_START_KEY}" != "${STATE_HAS_BAG_START_KEY}" ]]; then
    STATE_READ_ERROR=true
    c_err "状态文件只包含一个 PID 启动 tick 字段，拒绝使用：${STATE_FILE}"
  elif [[ "${STATE_HAS_LAUNCH_START_KEY}" == true ]]; then
    if [[ -z "${seen_keys[LAUNCH_START_TIME]:-}" ||
          -z "${seen_keys[BAG_START_TIME]:-}" ]]; then
      STATE_READ_ERROR=true
      c_err "新状态缺少完整的 PID 启动 tick 字段，拒绝使用：${STATE_FILE}"
    else
      new_shape=true
    fi
  else
    legacy_shape=true
  fi

  [[ -z "${LAUNCH_PID}" || "${LAUNCH_PID}" =~ ^[1-9][0-9]*$ ]] || STATE_READ_ERROR=true
  [[ -z "${BAG_PID}" || "${BAG_PID}" =~ ^[1-9][0-9]*$ ]] || STATE_READ_ERROR=true
  if [[ "${new_shape}" == true ]]; then
    [[ -z "${LAUNCH_START_TIME}" || "${LAUNCH_START_TIME}" =~ ^[1-9][0-9]*$ ]] || STATE_READ_ERROR=true
    [[ -z "${BAG_START_TIME}" || "${BAG_START_TIME}" =~ ^[1-9][0-9]*$ ]] || STATE_READ_ERROR=true
  else
    [[ -z "${LAUNCH_START_TIME}" && -z "${BAG_START_TIME}" ]] || STATE_READ_ERROR=true
  fi
  [[ "${SESSION_STAGE}" =~ ^(prepared|launch_started|bag_started|ready)$ ]] || STATE_READ_ERROR=true

  if [[ "${legacy_shape}" == true ]]; then
    # 旧版状态仍可读，用于展示和 bag 后置处理；但无论 sidecar 是否存在，
    # session_role_start_time() 都会拒绝它，停止路径不得向旧 PID 发信号。
    LEGACY_STATE_NO_START=true
    c_warn "旧状态缺少 PID 启动 tick；读取允许继续，但任何信号前仍会拒绝无 tick 的 PID。"
    case "${SESSION_STAGE}" in
      prepared)
        [[ -z "${LAUNCH_PID}" && -z "${BAG_PID}" ]] || STATE_READ_ERROR=true
        ;;
      launch_started)
        [[ -n "${LAUNCH_PID}" && -z "${BAG_PID}" ]] || STATE_READ_ERROR=true
        ;;
      bag_started|ready)
        [[ -n "${BAG_PID}" ]] || STATE_READ_ERROR=true
        ;;
    esac
  elif [[ "${new_shape}" == true ]]; then
    case "${SESSION_STAGE}" in
      prepared)
        [[ -z "${LAUNCH_PID}" && -z "${BAG_PID}" &&
           -z "${LAUNCH_START_TIME}" && -z "${BAG_START_TIME}" ]] || STATE_READ_ERROR=true
        ;;
      launch_started)
        [[ -n "${LAUNCH_PID}" && -z "${BAG_PID}" &&
           -n "${LAUNCH_START_TIME}" && -z "${BAG_START_TIME}" ]] || STATE_READ_ERROR=true
        ;;
      bag_started|ready)
        [[ -n "${BAG_PID}" && -n "${BAG_START_TIME}" ]] || STATE_READ_ERROR=true
        [[ -z "${LAUNCH_PID}" && -z "${LAUNCH_START_TIME}" ||
           -n "${LAUNCH_PID}" && -n "${LAUNCH_START_TIME}" ]] || STATE_READ_ERROR=true
        ;;
    esac
  fi
  if [[ "${STATE_READ_ERROR}" == true ]]; then
    c_err "状态文件校验失败，拒绝按其中的 PID/路径操作：${STATE_FILE}"
    return 1
  fi
  return 0
}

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
