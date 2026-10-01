# Loaded by run_with_recording.sh; definitions only.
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
