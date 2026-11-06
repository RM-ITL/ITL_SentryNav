#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
# wrapper/行为测试可通过环境覆写；不要在加载脚本时无条件覆盖它。
SESSIONS_ROOT="${SESSIONS_ROOT:-${WS_ROOT}/outputs/recording_sessions}"
CLEANER_LOCK_FD=""
CLEANER_LOCK_HELD=false
CLEANER_LOCK_INHERITED=false
SIM_SESSION_SCOPE=""
SIM_SESSION_SCOPED=false

# 进程名还会再经过当前仓库 cwd/命令路径过滤；两层条件同时满足才允许清理。
# 不要改成宽泛的 ros2/python3 匹配，否则可能误杀同机上的其它 ROS 2 工程。
# ⚠ 新增任何常驻节点后必须同步这里，否则它会成为残留并污染后续判据。
# 教训：safety_gate_node 落地时漏加，--clean 之后 ros2 node list 仍有 /safety_gate。
# 命名规律：写**可执行名**，不是节点名（cmd_vel_adapter 的可执行名是 cmd_vel_adapter_node，
# lio_only_map_to_odom 的本体是 static_transform_publisher）。
PROCESS_REGEX='ros2 launch sentry_simulation|ros2 run sentry_simulation|ign gazebo|ignition-gazebo|parameter_bridge|sim_cloud_adapter|sim_chassis_executor|sim_production_fixture|sentry_bridge_node|mid360_pipeline_node|pointlio_mapping|pose_adapter_node|cmd_vel_adapter_node|safety_gate_node|lio_only_map_to_odom|static_transform_publisher|loam_interface_node|terrainAnalysisExt|terrainAnalysis|controller_server|planner_server|behavior_server|bt_navigator|smoother_server|waypoint_follower|lifecycle_manager|robot_state_publisher|rviz2'

usage() {
  cat <<'USAGE'
用法：clean_sim_runtime.sh --check|--clean

  --check  只检查；存在目标进程、本仓会话 rosbag 或 ROS 节点时退出 1。
  --clean  先 SIGINT flush 本仓会话 rosbag，再按 PID 清理仿真目标，最后执行同一门禁。
  --clean-sim-only SESSION_DIR  内部接口：只清理指定会话的仿真进程，不向 recorder 发信号。

脚本不会使用 pkill -f。本仓 recorder 必须同时满足 cwd 在本仓且 argv 输出路径位于
outputs/recording_sessions；按 SIGINT -> TERM -> KILL 回收。其它仿真进程按
TERM -> KILL，最后 ros2 daemon stop。正常用户只应使用 --check/--clean；带 SESSION_DIR
的 sim-only 供 run_with_recording 在已按会话精确处理 recorder 后调用。sim-only 要求
目标进程继承同一会话标记，不会无作用域地清理另一会话。
USAGE
}

setup_ros() {
  unset COLCON_CURRENT_PREFIX
  unset AMENT_CURRENT_PREFIX
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
  if [[ -f "${WS_ROOT}/install/setup.bash" ]]; then
    # shellcheck source=/dev/null
    source "${WS_ROOT}/install/setup.bash"
  fi
  set -u
}

sessions_root_is_safe() {
  [[ -n "${SESSIONS_ROOT:-}" && "${SESSIONS_ROOT}" == /* &&
     "${SESSIONS_ROOT}" != *$'\n'* && "${SESSIONS_ROOT}" != *$'\r'* &&
     ! -L "${SESSIONS_ROOT}" ]] || return 1
  readlink -m -- "${SESSIONS_ROOT}" >/dev/null 2>&1
}

session_scope_is_safe() {
  local scope="$1" root_real scope_real
  sessions_root_is_safe || return 1
  [[ -n "${scope}" && "${scope}" == /* &&
     "${scope}" != *$'\n'* && "${scope}" != *$'\r'* &&
     ! -L "${scope}" ]] || return 1
  root_real=$(readlink -m -- "${SESSIONS_ROOT}" 2>/dev/null) || return 1
  scope_real=$(readlink -m -- "${scope}" 2>/dev/null) || return 1
  [[ "${scope_real}" != "${root_real}" &&
     "$(dirname -- "${scope_real}")" == "${root_real}" &&
     "$(basename -- "${scope_real}")" =~ ^sim_[A-Za-z0-9_-]+$ &&
     -d "${scope_real}" && ! -L "${scope_real}" ]]
}

inherited_lock_fd_is_valid() {
  local fd="$1" target expected
  [[ "${fd}" =~ ^[0-9]+$ ]] || return 1
  target=$(readlink -f "/proc/$$/fd/${fd}" 2>/dev/null) || return 1
  expected=$(readlink -m -- "${SESSIONS_ROOT}/.runtime.lock" 2>/dev/null) || return 1
  [[ "${target}" == "${expected}" ]]
}

process_has_session_scope() {
  local pid="$1"
  [[ "${SIM_SESSION_SCOPED}" == true && -r "/proc/${pid}/environ" ]] || return 1
  grep -zFqx -- "ITL_SENTRYNAV_SESSION_DIR=${SIM_SESSION_SCOPE}" \
    "/proc/${pid}/environ" 2>/dev/null
}

acquire_cleaner_runtime_lock() {
  # recording wrapper 把仍然打开的 lock fd 传给 cleaner。只靠可伪造的环境 marker
  # 会把独立 cleaner 变成无锁清场；这里同时核对 fd 确实指向本根的锁文件。
  # 继承的 fd 不能执行 flock -u：它与父 shell 共享 open file description，解锁会
  # 提前释放父进程的锁；退出时只关闭本子进程的副本。
  local inherited_fd="${ITL_SENTRYNAV_RUNTIME_LOCK_FD:-}"
  if [[ "${ITL_SENTRYNAV_RUNTIME_LOCK_HELD:-0}" == "1" ]]; then
    inherited_lock_fd_is_valid "${inherited_fd}" || {
      printf 'ERROR: runtime lock marker 缺少有效的继承锁 fd，拒绝绕过加锁。\n' >&2
      return 1
    }
    CLEANER_LOCK_FD="${inherited_fd}"
    CLEANER_LOCK_HELD=true
    CLEANER_LOCK_INHERITED=true
    return 0
  fi
  if [[ -n "${CLEANER_LOCK_FD:-}" ]]; then
    inherited_lock_fd_is_valid "${CLEANER_LOCK_FD}" || return 1
    CLEANER_LOCK_HELD=true
    CLEANER_LOCK_INHERITED=true
    return 0
  fi
  sessions_root_is_safe || return 1
  mkdir -p -- "${SESSIONS_ROOT}" || return 1
  [[ ! -L "${SESSIONS_ROOT}/.runtime.lock" ]] || return 1
  exec {CLEANER_LOCK_FD}>>"${SESSIONS_ROOT}/.runtime.lock" || {
    CLEANER_LOCK_FD=""
    return 1
  }
  local flock_status=0
  flock -n "${CLEANER_LOCK_FD}" || flock_status=$?
  if (( flock_status != 0 )); then
    eval "exec ${CLEANER_LOCK_FD}>&-" 2>/dev/null || true
    CLEANER_LOCK_FD=""
    if (( flock_status == 1 )); then
      printf 'WARN: 本仓库已有另一个录制/清场控制命令在运行，拒绝并发操作（lock=%s/.runtime.lock）。\n' \
        "${SESSIONS_ROOT}" >&2
      return 75
    fi
    printf 'ERROR: 无法取得 runtime lock（flock rc=%s）。\n' "${flock_status}" >&2
    return 1
  fi
  CLEANER_LOCK_HELD=true
}

release_cleaner_runtime_lock() {
  if [[ "${CLEANER_LOCK_FD:-}" =~ ^[0-9]+$ ]]; then
    # wrapper 的 fd 与父 shell 共享同一个 open file description；对继承 fd 执行
    # flock -u 会提前解开父 shell 的锁。只关闭本进程副本，锁仍由父进程持有。
    if [[ "${CLEANER_LOCK_INHERITED:-false}" != true ]]; then
      flock -u "${CLEANER_LOCK_FD}" 2>/dev/null || true
    fi
    eval "exec ${CLEANER_LOCK_FD}>&-" 2>/dev/null || true
  fi
  CLEANER_LOCK_FD=""
  CLEANER_LOCK_HELD=false
  CLEANER_LOCK_INHERITED=false
}

cleaner_exit_handler() {
  local status="${1:-0}"
  trap - EXIT INT TERM HUP
  release_cleaner_runtime_lock
  exit "${status}"
}

proc_stat_tail() {
  local pid="$1" stat_line
  [[ -r "/proc/${pid}/stat" ]] || return 1
  stat_line=$(<"/proc/${pid}/stat") || return 1
  # comm 可含空格/右括号，必须从最后一个 ") " 后再解析。
  printf '%s\n' "${stat_line##*) }"
}

proc_start_time() {
  local pid="$1" stat_tail
  local -a fields=()
  stat_tail=$(proc_stat_tail "${pid}") || return 1
  read -r -a fields <<<"${stat_tail}" || true
  (( ${#fields[@]} > 19 )) || return 1
  [[ "${fields[19]}" =~ ^[0-9]+$ ]] || return 1
  printf '%s\n' "${fields[19]}"
}

process_alive() {
  local pid="$1" stat_tail state
  [[ "${pid}" =~ ^[1-9][0-9]*$ ]] && kill -0 "${pid}" 2>/dev/null || return 1
  stat_tail=$(proc_stat_tail "${pid}") || return 1
  state="${stat_tail%% *}"
  [[ "${state}" != "Z" ]]
}

managed_recorder_pid_matches() {
  # 只认 run_with_recording.sh 的会话输出路径；其它工作区/本仓手工 bag 均不碰。
  # 每次发信号前重新读取 /proc，防等待期间 PID 退出并被复用。
  local pid="$1" cmdline process_cwd
  process_alive "${pid}" || return 1
  cmdline=$(tr '\0' ' ' <"/proc/${pid}/cmdline" 2>/dev/null) || return 1
  process_cwd=$(readlink -f "/proc/${pid}/cwd" 2>/dev/null) || return 1
  [[ "${process_cwd}" == "${WS_ROOT}" || "${process_cwd}" == "${WS_ROOT}/"* ]] || return 1
  [[ "${cmdline}" == *"ros2 bag record"* && "${cmdline}" == *"${SESSIONS_ROOT}/"* ]]
}

managed_recorder_pids() {
  local pid args
  while read -r pid args; do
    [[ "${pid}" == "$$" ]] && continue
    [[ "${args}" == *"ros2 bag record"* && "${args}" == *"${SESSIONS_ROOT}/"* ]] || continue
    managed_recorder_pid_matches "${pid}" && printf '%s\n' "${pid}"
  done < <(ps -eo pid=,args=)
}

sim_pid_matches() {
  # 统一的身份谓词：收集 PID 后、每一次 TERM/KILL 前都重新读取 /proc，避免
  # 目标退出后 PID 被复用给无关进程时误杀。cwd/命令路径至少一项必须落在本仓。
  # scoped sim-only 还要求目标继承同一会话标记。
  local pid="$1" cmdline process_cwd
  local -a bridge_scope=()
  [[ "${pid}" != "$$" ]] || return 1
  process_alive "${pid}" || return 1
  cmdline=$(tr '\0' ' ' <"/proc/${pid}/cmdline" 2>/dev/null) || return 1
  process_cwd="$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)"
  [[ "${cmdline}" != *"clean_sim_runtime.sh"* ]] || return 1
  if [[ "${process_cwd}" != "${WS_ROOT}" && "${process_cwd}" != "${WS_ROOT}/"* && \
        "${cmdline}" != *"${WS_ROOT}"* ]]; then
    return 1
  fi
  if [[ "${SIM_SESSION_SCOPED}" == true ]]; then
    process_has_session_scope "${pid}" || return 1
    bridge_scope=(--scope "${SIM_SESSION_SCOPE}")
  else
    [[ "${cmdline}" =~ ${PROCESS_REGEX} ]] || return 1
  fi
  if [[ "${cmdline}" == *"sentry_bridge_node"* ]]; then
    # Planned entries pass YAML instead of an inline device_name. Verify their
    # immutable bundle and PID/start-time receipt, never match any serial owner
    # merely by its executable name. 2 means owned-looking but unsafe to signal.
    local bridge_status=0
    timeout --kill-after=1s 5s python3 "${SCRIPT_DIR}/sim_bridge_identity.py" \
      "${pid}" "${WS_ROOT}" "${SESSIONS_ROOT}" "${bridge_scope[@]}" || bridge_status=$?
    case "${bridge_status}" in
      0|1|2) return "${bridge_status}" ;;
      *) printf 'WARN: bridge PID %s 身份检查失败/超时，拒绝发送信号。\n' "${pid}" >&2; return 2 ;;
    esac
  fi
  return 0
}

matching_pids() {
  local wanted="${1:-0}" pid args status
  while read -r pid args; do
    [[ "${args}" == *"clean_sim_runtime.sh"* ]] && continue
    status=0
    sim_pid_matches "${pid}" || status=$?
    [[ "${status}" == "${wanted}" ]] && printf '%s\n' "${pid}"
  done < <(ps -eo pid=,args=)
  return 0
}

print_matching_processes() {
  local pids=("$@")
  if [[ ${#pids[@]} -eq 0 ]]; then
    return
  fi
  ps -o pid=,ppid=,stat=,args= -p "$(IFS=,; printf '%s' "${pids[*]}")"
}

stop_ros_daemon() {
  # scoped stop 不能重置共享 ROS daemon，避免扰动另一会话的发现缓存。
  [[ "${SIM_SESSION_SCOPED}" == true ]] && return 0
  timeout --kill-after=2s 10s ros2 daemon stop >/dev/null 2>&1 || true
}

node_list() {
  local output=""
  stop_ros_daemon
  # DDS 参与者退出是异步的。进程已经结束后，发现线程仍可能在数百毫秒内
  # 把旧节点返回给 ros2 node list；等待有限时间避免把正常清理误报为残留。
  local attempt
  for attempt in {1..10}; do
    if ! output="$(timeout --kill-after=2s 10s ros2 node list --no-daemon 2>/dev/null)"; then
      printf 'FAIL: ROS 节点查询失败或超时，无法确认零残留。\n' >&2
      return 1
    fi
    output="$(printf '%s\n' "${output}" | sed '/^[[:space:]]*$/d')"
    if [[ -z "${output}" ]]; then
      return 0
    fi
    sleep 0.2
  done
  printf '%s\n' "${output}"
}

check_sim_clean() {
  local pids=() unverified=()
  mapfile -t unverified < <(matching_pids 2)
  if [[ ${#unverified[@]} -ne 0 ]]; then
    printf 'FAIL: %d 个本会话 bridge 身份不完整，未发送信号，不能确认零残留：\n' "${#unverified[@]}" >&2
    print_matching_processes "${unverified[@]}" >&2
    return 1
  fi
  mapfile -t pids < <(matching_pids)
  if [[ ${#pids[@]} -ne 0 ]]; then
    printf 'FAIL: 仍有 %d 个 ITL_SentryNav 仿真进程：\n' "${#pids[@]}" >&2
    print_matching_processes "${pids[@]}" >&2
    return 1
  fi

  if [[ "${SIM_SESSION_SCOPED}" == true ]]; then
    # ros2 node list 只给出全局图，不携带 PID/环境归属；scoped 模式只能对
    # 带会话标记的进程做门禁，不能因另一会话的节点而误报当前 stop 失败。
    printf 'PASS: 指定会话仿真目标进程=0（跳过全局 ROS 节点门禁）\n'
    return 0
  fi

  local nodes
  nodes="$(node_list)" || return 1
  if [[ -n "${nodes}" ]]; then
    printf 'FAIL: 当前 ROS_DOMAIN_ID 下仍有节点：\n%s\n' "${nodes}" >&2
    return 1
  fi

  printf 'PASS: 仿真目标进程=0，ROS 节点=0\n'
}

check_clean() {
  local recorder_pids=()
  mapfile -t recorder_pids < <(managed_recorder_pids)
  if [[ ${#recorder_pids[@]} -ne 0 ]]; then
    printf 'FAIL: 仍有 %d 个输出到本仓会话目录的 rosbag recorder：\n' \
      "${#recorder_pids[@]}" >&2
    print_matching_processes "${recorder_pids[@]}" >&2
    return 1
  fi
  check_sim_clean >/dev/null || return 1
  printf 'PASS: 本仓会话 recorder=0，仿真目标进程=0，ROS 节点=0\n'
}

flush_managed_recorders() {
  local pids=()
  mapfile -t pids < <(managed_recorder_pids)
  if [[ ${#pids[@]} -eq 0 ]]; then
    return 0
  fi

  printf 'INFO: 向以下 %d 个本仓会话 rosbag 发送 INT 以 flush：\n' "${#pids[@]}"
  print_matching_processes "${pids[@]}"
  local pid attempt alive
  for pid in "${pids[@]}"; do
    managed_recorder_pid_matches "${pid}" && kill -INT "${pid}" 2>/dev/null || true
  done
  for attempt in {1..300}; do
    alive=false
    for pid in "${pids[@]}"; do
      managed_recorder_pid_matches "${pid}" && alive=true
    done
    [[ "${alive}" == false ]] && return 0
    sleep 0.1
  done
  for pid in "${pids[@]}"; do
    managed_recorder_pid_matches "${pid}" && kill -TERM "${pid}" 2>/dev/null || true
  done
  for attempt in {1..50}; do
    alive=false
    for pid in "${pids[@]}"; do
      managed_recorder_pid_matches "${pid}" && alive=true
    done
    [[ "${alive}" == false ]] && return 0
    sleep 0.1
  done
  for pid in "${pids[@]}"; do
    if managed_recorder_pid_matches "${pid}"; then
      printf 'WARN: rosbag PID %s 在 INT/TERM 后仍存活，升级 KILL\n' "${pid}" >&2
      kill -KILL "${pid}" 2>/dev/null || true
    fi
  done
}

signal_sim_processes() {
  # 绝不把收集到的 PID 直接批量交给 kill：目标可能在等待期间退出并被复用。
  # 每一个 TERM/KILL 前都重新通过 sim_pid_matches 核对 cmdline、cwd 与存活状态。
  local signal="$1"
  shift
  local pid
  for pid in "$@"; do
    if sim_pid_matches "${pid}"; then
      kill -"${signal}" "${pid}" 2>/dev/null || true
    fi
  done
}

clean_sim_processes() {
  local pids=()
  mapfile -t pids < <(matching_pids)
  if [[ ${#pids[@]} -eq 0 ]]; then
    printf 'INFO: 没有匹配的仿真进程\n'
  else
    printf 'INFO: 向以下 %d 个进程发送 TERM：\n' "${#pids[@]}"
    print_matching_processes "${pids[@]}"
    signal_sim_processes TERM "${pids[@]}"

    local attempt
    for attempt in {1..30}; do
      local alive=()
      local pid
      for pid in "${pids[@]}"; do
        if sim_pid_matches "${pid}"; then
          alive+=("${pid}")
        fi
      done
      if [[ ${#alive[@]} -eq 0 ]]; then
        break
      fi
      sleep 0.1
    done

    local stubborn=()
    local pid
    for pid in "${pids[@]}"; do
      if sim_pid_matches "${pid}"; then
        stubborn+=("${pid}")
      fi
    done
    if [[ ${#stubborn[@]} -ne 0 ]]; then
      printf 'INFO: 向未退出的 %d 个进程发送 KILL：\n' "${#stubborn[@]}"
      print_matching_processes "${stubborn[@]}"
      signal_sim_processes KILL "${stubborn[@]}"
    fi
  fi

  stop_ros_daemon
  sleep 0.2
  return 0
}

clean_processes() {
  # 通用清场先处理全部本仓会话 recorder；有状态 recording stop 使用 sim-only，
  # 因为它已按精确 session_dir 单独 flush，不能在这里越界信号另一会话。
  flush_managed_recorders
  clean_sim_processes
}

main() {
  if [[ $# -lt 1 ]]; then
    usage >&2
    return 2
  fi

  SIM_SESSION_SCOPE=""
  SIM_SESSION_SCOPED=false
  case "$1" in
    --clean-sim-only)
      if [[ $# -ne 2 ]] || ! session_scope_is_safe "$2"; then
        printf 'ERROR: --clean-sim-only 必须接收 recording root 下现存的 sim_* 会话目录。\n' >&2
        return 2
      fi
      SIM_SESSION_SCOPE="$(readlink -m -- "$2")"
      SIM_SESSION_SCOPED=true
      ;;
    --check|--clean|--help|-h)
      [[ $# -eq 1 ]] || { usage >&2; return 2; }
      ;;
    *)
      usage >&2
      return 2
      ;;
  esac

  acquire_cleaner_runtime_lock || return $?
  trap 'cleaner_exit_handler "$?"' EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM
  trap 'exit 129' HUP
  setup_ros
  case "$1" in
    --check)
      check_clean
      ;;
    --clean)
      clean_processes
      check_clean
      ;;
    --clean-sim-only)
      clean_sim_processes
      check_sim_clean
      ;;
    --help|-h)
      usage
      ;;
  esac
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  main "$@"
fi
