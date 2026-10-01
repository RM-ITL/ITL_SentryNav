# Loaded by run_with_recording.sh; definitions only.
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
