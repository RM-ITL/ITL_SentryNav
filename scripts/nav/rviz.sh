# Sourced by nav.sh after common settings; definitions only.

normalize_bool() {
    local value="${1:-true}"
    case "${value,,}" in
        true|1|yes|on) echo "true" ;;
        false|0|no|off) echo "false" ;;
        *) error "布尔参数只能是 true/false（也接受 1/0、yes/no、on/off）" ;;
    esac
}

cmd_local_rviz() {
    local enabled profile rviz_name rviz_config use_sim_time dds_peer dds_profile dds_selection=""
    enabled="$(normalize_bool "${1:-true}")"
    profile="${2:-navigation}"
    # 仿真下必须为 true：仿真节点的时间戳是 sim time（从 0 开始），wall time 是 1.7e9
    # 量级，两者相差十几亿秒，RViz 会把所有 TF 判成过期，机器人和 TF 一律显示不出来。
    use_sim_time="$(normalize_bool "${3:-false}")"
    dds_peer="${SENTRY_DDS_PEER:-}"
    dds_profile="${SENTRY_DDS_PROFILE:-${FASTDDS_DEFAULT_PROFILES_FILE:-${FASTRTPS_DEFAULT_PROFILES_FILE:-}}}"
    if (( $# >= 3 )); then shift 3; else set --; fi
    while (( $# )); do
        case "$1" in
            --dds-peer)
                [[ "$dds_selection" != profile ]] || error "DDS peer 与 profile 参数不能同时指定"
                dds_peer="${2:?缺少 peer IPv4}"; dds_profile=""; dds_selection=peer; shift 2 ;;
            --dds-profile)
                [[ "$dds_selection" != peer ]] || error "DDS peer 与 profile 参数不能同时指定"
                dds_profile="${2:?缺少 profile 路径}"; dds_peer=""; dds_selection=profile; shift 2 ;;
            *) error "未知 RViz 参数: $1" ;;
        esac
    done
    [[ -z "$dds_peer" || -z "$dds_profile" ]] || error "DDS peer 与已有 profile 只能选择一种"
    case "$profile" in
        navigation)
            rviz_name="远程导航"
            rviz_config="${LAPTOP_WS}/install/sisyphus_nav/share/sisyphus_nav/rviz/remote_navigation.rviz"
            ;;
        raw)
            rviz_name="Mid360 驱动原始点云"
            rviz_config="${LAPTOP_WS}/install/sisyphus_nav/share/sisyphus_nav/rviz/mid360_raw.rviz"
            ;;
        *) error "未知 RViz profile: ${profile}（可选: navigation / raw）" ;;
    esac
    if [[ "$enabled" == "false" ]]; then
        info "use_local_rviz=false，本地 ${rviz_name} RViz 不启动。NUC 导航不受影响。"
        return 0
    fi

    # 输入文件错误应先报告，不能被尚未安装 RViz 的次要错误遮住。
    if [[ -n "$dds_profile" ]]; then
        python3 "${LAPTOP_WS}/scripts/fastdds_profile.py" --describe "$dds_profile" \
            || error "DDS profile 不存在或无法解析"
    fi
    [[ -n "${DISPLAY:-}" ]] || error "当前终端没有 DISPLAY，无法启动本地 RViz。"
    [[ -f "$rviz_config" ]] \
        || error "本地 sisyphus_nav 尚未构建。先执行: colcon build --symlink-install --packages-select sisyphus_nav"

    export ROS_DOMAIN_ID="${SENTRY_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
    export ROS_LOCALHOST_ONLY=0
    export RMW_IMPLEMENTATION="${SENTRY_RMW_IMPLEMENTATION:-${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}}"
    if [[ -n "$dds_peer" || -n "$dds_profile" ]]; then
        [[ "$RMW_IMPLEMENTATION" == rmw_fastrtps_cpp ]] || error "Fast DDS profile 要求 rmw_fastrtps_cpp"
        if [[ -n "$dds_peer" ]]; then
            dds_profile="$(python3 "${LAPTOP_WS}/scripts/fastdds_profile.py" \
                --peer "$dds_peer" --domain "$ROS_DOMAIN_ID")" || error "无法生成 DDS peer 配置"
        fi
        python3 "${LAPTOP_WS}/scripts/fastdds_profile.py" --describe "$dds_profile" \
            || error "DDS profile 不存在或无法解析"
        dds_profile="$(python3 -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).expanduser().resolve(strict=True))' "$dds_profile")"
        export FASTRTPS_DEFAULT_PROFILES_FILE="$dds_profile"
        export FASTDDS_DEFAULT_PROFILES_FILE="$dds_profile"
    else
        info "DDS 使用默认组播发现；未指定 profile 或单播 peer。"
    fi

    set +u
    # 避免从其他 colcon overlay 遗留的内部变量把 /opt/ros 的 setup 错指向当前目录。
    unset COLCON_CURRENT_PREFIX
    source /opt/ros/humble/setup.bash
    source "${LAPTOP_WS}/install/local_setup.bash"
    set -u

    info "启动本地 ${rviz_name} RViz（关闭窗口不会停止 NUC 导航）"
    info "DDS: ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}, ROS_LOCALHOST_ONLY=0"
    info "use_sim_time=${use_sim_time}"
    info "NUC 导航应使用相同 ROS_DOMAIN_ID；competition.launch.py 请保持 use_rviz:=false"
    ros2 launch sisyphus_nav local_rviz.launch.py \
        use_local_rviz:="${enabled}" \
        rviz_config:="${rviz_config}" \
        use_sim_time:="${use_sim_time}" \
        ros_domain_id:="${ROS_DOMAIN_ID}" \
        rmw_implementation:="${RMW_IMPLEMENTATION}"
}
