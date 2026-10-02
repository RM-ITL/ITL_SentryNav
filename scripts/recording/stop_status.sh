# Loaded by run_with_recording.sh; definitions only.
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
  n_nodes=$(ros_query 10 node list --no-daemon 2>/dev/null | wc -l) || n_nodes="查询失败"
  c_info "  当前 ROS 节点数: ${n_nodes}"
  for n in "${NAV2_NODES[@]}"; do
    state=$(ros_query 5 lifecycle get --no-daemon "/${n}" 2>/dev/null | tail -1) || state="(查询失败)"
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
