#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 进程名还会再经过当前仓库 cwd/命令路径过滤；两层条件同时满足才允许清理。
# 不要改成宽泛的 ros2/python3 匹配，否则可能误杀同机上的其它 ROS 2 工程。
# ⚠ 新增任何常驻节点后必须同步这里，否则它会成为残留并污染后续判据。
# 教训：safety_gate_node 落地时漏加，--clean 之后 ros2 node list 仍有 /safety_gate。
# 命名规律：写**可执行名**，不是节点名（cmd_vel_adapter 的可执行名是 cmd_vel_adapter_node，
# lio_only_map_to_odom 的本体是 static_transform_publisher）。
PROCESS_REGEX='ros2 launch sentry_simulation|ros2 run sentry_simulation|ign gazebo|ignition-gazebo|parameter_bridge|sim_cloud_adapter|sim_chassis_executor|mid360_pipeline_node|pointlio_mapping|pose_adapter_node|cmd_vel_adapter_node|safety_gate_node|lio_only_map_to_odom|static_transform_publisher|loam_interface_node|terrainAnalysisExt|terrainAnalysis|controller_server|planner_server|behavior_server|bt_navigator|smoother_server|waypoint_follower|lifecycle_manager|robot_state_publisher|rviz2'

usage() {
  cat <<'USAGE'
用法：clean_sim_runtime.sh --check|--clean

  --check  只检查；存在目标进程或 ROS 节点时退出 1。
  --clean  显式按 PID 清理目标进程，再执行同一套零残留门禁。

脚本不会使用 pkill -f。清理顺序为 TERM -> 等待 -> KILL -> ros2 daemon stop，
成功条件是目标进程数和当前 ROS_DOMAIN_ID 下的节点数都为 0。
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

matching_pids() {
  local pid args process_cwd
  while read -r pid args; do
    [[ "${pid}" == "$$" ]] && continue
    [[ "${args}" == *"clean_sim_runtime.sh"* ]] && continue
    process_cwd="$(readlink -f "/proc/${pid}/cwd" 2>/dev/null || true)"
    if [[ "${process_cwd}" != "${WS_ROOT}" && "${process_cwd}" != "${WS_ROOT}/"* && \
          "${args}" != *"${WS_ROOT}"* ]]; then
      continue
    fi
    if [[ "${args}" =~ ${PROCESS_REGEX} ]]; then
      printf '%s\n' "${pid}"
    fi
  done < <(ps -eo pid=,args=)
}

print_matching_processes() {
  local pids=("$@")
  if [[ ${#pids[@]} -eq 0 ]]; then
    return
  fi
  ps -o pid=,ppid=,stat=,args= -p "$(IFS=,; printf '%s' "${pids[*]}")"
}

stop_ros_daemon() {
  timeout 10s ros2 daemon stop >/dev/null 2>&1 || true
}

node_list() {
  local output=""
  stop_ros_daemon
  # DDS 参与者退出是异步的。进程已经结束后，发现线程仍可能在数百毫秒内
  # 把旧节点返回给 ros2 node list；等待有限时间避免把正常清理误报为残留。
  local attempt
  for attempt in {1..10}; do
    output="$(timeout 10s ros2 node list 2>/dev/null || true)"
    output="$(printf '%s\n' "${output}" | sed '/^[[:space:]]*$/d')"
    if [[ -z "${output}" ]]; then
      return 0
    fi
    sleep 0.2
  done
  printf '%s\n' "${output}"
}

check_clean() {
  local pids=()
  mapfile -t pids < <(matching_pids)
  if [[ ${#pids[@]} -ne 0 ]]; then
    printf 'FAIL: 仍有 %d 个 ITL_SentryNav 仿真进程：\n' "${#pids[@]}" >&2
    print_matching_processes "${pids[@]}" >&2
    return 1
  fi

  local nodes
  nodes="$(node_list)"
  if [[ -n "${nodes}" ]]; then
    printf 'FAIL: 当前 ROS_DOMAIN_ID 下仍有节点：\n%s\n' "${nodes}" >&2
    return 1
  fi

  printf 'PASS: 仿真目标进程=0，ROS 节点=0\n'
}

clean_processes() {
  local pids=()
  mapfile -t pids < <(matching_pids)
  if [[ ${#pids[@]} -eq 0 ]]; then
    printf 'INFO: 没有匹配的仿真进程\n'
  else
    printf 'INFO: 向以下 %d 个进程发送 TERM：\n' "${#pids[@]}"
    print_matching_processes "${pids[@]}"
    kill -TERM "${pids[@]}" 2>/dev/null || true

    local attempt
    for attempt in {1..30}; do
      local alive=()
      local pid
      for pid in "${pids[@]}"; do
        if kill -0 "${pid}" 2>/dev/null; then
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
      if kill -0 "${pid}" 2>/dev/null; then
        stubborn+=("${pid}")
      fi
    done
    if [[ ${#stubborn[@]} -ne 0 ]]; then
      printf 'INFO: 向未退出的 %d 个进程发送 KILL：\n' "${#stubborn[@]}"
      print_matching_processes "${stubborn[@]}"
      kill -KILL "${stubborn[@]}" 2>/dev/null || true
    fi
  fi

  stop_ros_daemon
  sleep 0.2
}

main() {
  if [[ $# -ne 1 ]]; then
    usage >&2
    return 2
  fi

  setup_ros
  case "$1" in
    --check)
      check_clean
      ;;
    --clean)
      clean_processes
      check_clean
      ;;
    --help|-h)
      usage
      ;;
    *)
      usage >&2
      return 2
      ;;
  esac
}

main "$@"
