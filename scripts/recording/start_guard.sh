# Loaded by run_with_recording.sh; definitions only.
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
