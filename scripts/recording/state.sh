# Loaded by run_with_recording.sh; definitions only.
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
