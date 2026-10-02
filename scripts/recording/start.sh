# Loaded by run_with_recording.sh; definitions only.
# -------------------------------------------------------------- start ------
do_start() {
  local use_rviz=false headless=true world="height_gate_test" profile="force" note=""
  local full=false lidar_mount="legacy" self_filter="configured"
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --rviz) use_rviz=true ;;
      --gui) headless=false ;;
      --world) [[ $# -ge 2 ]] || { c_err "--world 缺少参数"; return 2; }; world="$2"; shift ;;
      --profile) [[ $# -ge 2 ]] || { c_err "--profile 缺少参数"; return 2; }; profile="$2"; shift ;;
      --note) [[ $# -ge 2 ]] || { c_err "--note 缺少参数"; return 2; }; note="$2"; shift ;;
      --full) full=true ;;
      --lidar-mount) [[ $# -ge 2 ]] || { c_err "--lidar-mount 缺少参数"; return 2; }; lidar_mount="$2"; shift ;;
      --mid360-self-filter) [[ $# -ge 2 ]] || { c_err "--mid360-self-filter 缺少参数"; return 2; }; self_filter="$2"; shift ;;
      *) c_err "未知参数: $1"; return 2 ;;
    esac
    shift
  done

  # 与 localization.launch.py 的校验同义；提前失败，不必等 Nav2 等待窗口超时才发现。
  case "${self_filter}" in
    configured|off) ;;
    chassis_520|chassis_520_near)
      [[ "${lidar_mount}" == inverted_520 ]] || {
        c_err "--mid360-self-filter ${self_filter} 只适用于 --lidar-mount inverted_520"; return 2; } ;;
    *) c_err "--mid360-self-filter 只能是 configured、off、chassis_520 或 chassis_520_near"; return 2 ;;
  esac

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
  c_info "后台启动 simulation_bringup（world=${world}, profile=${profile}, lidar_mount=${lidar_mount}, mid360_self_filter=${self_filter}, rviz=${use_rviz}, gui=$([[ ${headless} == false ]] && echo true || echo false)）..."
  (
    close_runtime_lock_for_child
    cd "${WS_ROOT}"
    [[ ! -L "${session_dir}/sim.log" ]] || exit 1
    : >"${session_dir}/sim.log"
    nohup env --default-signal=INT --default-signal=QUIT --default-signal=TERM \
      "ITL_SENTRYNAV_SESSION_DIR=${session_dir}" \
      ros2 launch sentry_simulation simulation_bringup.launch.py \
      "world:=${world}" "drive_profile:=${profile}" "lidar_mount:=${lidar_mount}" \
      "mid360_self_filter:=${self_filter}" \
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
  local deadline=$((SECONDS + NAV2_WAIT_S)) all_active=false n state ok remaining query_s
  while (( SECONDS < deadline )); do
    ok=1
    for n in "${NAV2_NODES[@]}"; do
      # 每次查询也受剩余预算约束，给 ros_query 的 KILL 宽限预留 2 秒。
      remaining=$((deadline - SECONDS - 2))
      if (( remaining <= 0 )); then ok=0; break; fi
      query_s=5
      (( remaining >= query_s )) || query_s="${remaining}"
      state=$(ros_query "${query_s}" lifecycle get --no-daemon "/${n}" 2>/dev/null | tail -1) || state=""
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
    remaining=$((deadline - SECONDS))
    (( remaining > 0 )) || break
    if (( remaining < 5 )); then sleep "${remaining}"; else sleep 5; fi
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
  # 启动前 cleaner 已重置本域 daemon；QoS 批量查询复用发现缓存，避免为每个
  # topic 都重新等待 DDS 发现。仍由 ros_query 保证卡住时有界返回。
  mapfile -t topics < <(ros_query 15 topic list 2>/dev/null) || true
  for t in "${topics[@]}"; do
    info=$(ros_query 5 topic info -v "${t}" 2>/dev/null) || continue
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
- launch: simulation_bringup.launch.py world:=${world} drive_profile:=${profile} lidar_mount:=${lidar_mount} mid360_self_filter:=${self_filter} use_rviz:=${use_rviz} headless:=${headless}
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
