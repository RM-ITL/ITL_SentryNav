# nav.sh 的参数边界。解析和 dry-run 不调用远端，也不创建运行目录。

NAV_MACHINE="${SENTRY_MACHINE:-nuc}"
NAV_CONFIG_FLAGS=()
NAV_BUILD_SELECTION=()
NAV_ARGS=()
NAV_DRY_RUN=false
NAV_MAP_FROM=''
NAV_MAP_SOURCE=saved
NAV_MAP_OUTPUT=''
NAV_MAP_AS=''

nav_usage_error() {
    printf '参数错误: %s\n执行 ./nav.sh %s --help 查看用法。\n' "$1" "${NAV_COMMAND:-help}" >&2
    return 2
}

load_machine_settings() {
    local config
    local -a values
    config="$(python3 -B "${NAV_SCRIPT_DIR}/scripts/machine_config.py" --lines \
        --machine "$NAV_MACHINE" "${NAV_CONFIG_FLAGS[@]}")" || return $?
    mapfile -t values <<< "$config"
    [[ ${#values[@]} == 5 ]] || { nav_usage_error '机器配置输出不完整'; return 2; }
    NUC_USER="${values[0]}"
    NUC_HOST="${values[1]}"
    NUC_WS="${values[2]}"
    NUC_ROS_SETUP="${values[3]}"
    NUC_SMALL_GICP_DIR="${values[4]}"
    NUC="${NUC_USER}@${NUC_HOST}"
}

parse_nav_options() {
    local option count selection=''
    while (( $# )); do
        case "$1" in
            --machine|--user|--host|--workspace|--ros-setup|--small-gicp-dir)
                option="$1"
                [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || {
                    nav_usage_error "$option 缺少值"; return 2;
                }
                case "$NAV_COMMAND" in
                    ssh|sync-code|build|migrate|maps|pull-slam|export-map|deploy-map|activate-slam) ;;
                    *) nav_usage_error "$NAV_COMMAND 不接受机器配置参数"; return 2 ;;
                esac
                if [[ "$option" == --machine ]]; then NAV_MACHINE="$2"
                else NAV_CONFIG_FLAGS+=("$option" "$2"); fi
                shift 2 ;;
            --packages-select|--packages-up-to)
                [[ "$NAV_COMMAND" == build || "$NAV_COMMAND" == migrate ]] || {
                    nav_usage_error '包选择只用于 build/migrate'; return 2;
                }
                [[ -z "$selection" ]] || { nav_usage_error '只能指定一次包选择方式'; return 2; }
                selection="$1"; NAV_BUILD_SELECTION+=("$1"); shift; count=0
                while (( $# )) && [[ "$1" != -* ]]; do
                    [[ "$1" =~ ^[A-Za-z][A-Za-z0-9_]*$ ]] || {
                        nav_usage_error "非法包名: $1"; return 2;
                    }
                    NAV_BUILD_SELECTION+=("$1"); ((count+=1)); shift
                done
                (( count > 0 )) || { nav_usage_error "$selection 至少需要一个包名"; return 2; } ;;
            --dry-run)
                case "$NAV_COMMAND" in
                    sync-code|build|migrate|maps|pull-slam|export-map|deploy-map|activate-slam) NAV_DRY_RUN=true ;;
                    *) nav_usage_error "$NAV_COMMAND 不支持 --dry-run"; return 2 ;;
                esac
                shift ;;
            --from|--source|--output|--as)
                option="$1"
                [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || {
                    nav_usage_error "$option 缺少值"; return 2;
                }
                case "$NAV_COMMAND:$option" in
                    deploy-map:--from) NAV_MAP_FROM="$2" ;;
                    pull-slam:--source)
                        case "$2" in saved|deployed) NAV_MAP_SOURCE="$2" ;;
                            *) nav_usage_error '--source 须为 saved/deployed'; return 2 ;;
                        esac ;;
                    pull-slam:--output) NAV_MAP_OUTPUT="$2" ;;
                    activate-slam:--as)
                        [[ "$2" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]] || {
                            nav_usage_error '--as 需要合法地图名'; return 2;
                        }
                        NAV_MAP_AS="$2" ;;
                    *) nav_usage_error "$NAV_COMMAND 不接受 $option"; return 2 ;;
                esac
                shift 2 ;;
            --dds-peer|--dds-profile)
                case "$NAV_COMMAND" in
                    local-rviz|rviz|raw-rviz|sim-rviz) ;;
                    *) nav_usage_error "$NAV_COMMAND 不接受 DDS 参数"; return 2 ;;
                esac
                [[ $# -ge 2 && -n "$2" && "$2" != --* ]] || {
                    nav_usage_error "$1 缺少值"; return 2;
                }
                NAV_DDS_ARGS+=("$1" "$2"); shift 2 ;;
            -*) nav_usage_error "未知选项: $1"; return 2 ;;
            *) NAV_ARGS+=("$1"); shift ;;
        esac
    done
    case "$NAV_COMMAND" in
        ssh|sync-code|build|migrate|maps)
            (( ${#NAV_ARGS[@]} == 0 )) || { nav_usage_error '不接受位置参数'; return 2; } ;;
        pull-slam|export-map|deploy-map|activate-slam)
            count=2; [[ "$NAV_COMMAND" != activate-slam ]] || count=1
            (( ${#NAV_ARGS[@]} >= 1 && ${#NAV_ARGS[@]} <= count )) || {
                nav_usage_error '需要地图名，且不能有多余参数'; return 2;
            }
            [[ "${NAV_ARGS[0]}" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]] || {
                nav_usage_error '地图名只能包含字母、数字、下划线和短横线'; return 2;
            }
            case "${NAV_ARGS[1]:-reality}" in
                reality|simulation|real|sim) ;;
                *) nav_usage_error '模式须为 reality/simulation'; return 2 ;;
            esac ;;
        local-rviz|rviz|raw-rviz|sim-rviz)
            (( ${#NAV_ARGS[@]} <= 1 )) || { nav_usage_error 'RViz 只接受一个布尔位置参数'; return 2; }
            option="${NAV_ARGS[0]:-true}"
            case "${option,,}" in
                true|false|1|0|yes|no|on|off) ;;
                *) nav_usage_error 'RViz 开关须为 true/false'; return 2 ;;
            esac ;;
    esac
}

build_remote_command() {
    local remote_ws remote_dependency argument command
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_dependency="$(remote_path_expr "$NUC_SMALL_GICP_DIR")"
    command="set -e
unset COLCON_CURRENT_PREFIX AMENT_CURRENT_PREFIX
source $(remote_path_expr "$NUC_ROS_SETUP")
cd ${remote_ws}
python3 src/small_gicp_relocalization/cmake/check_small_gicp.py --path ${remote_dependency}
colcon build --base-paths src --symlink-install"
    for argument in "${NAV_BUILD_SELECTION[@]}"; do command+=" $(shell_quote "$argument")"; done
    command+=" --cmake-args -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=${remote_dependency}"
    local operation=partial-build
    if (( ${#NAV_BUILD_SELECTION[@]} == 0 )); then
        operation=build
        command+=$'\npython3 -B scripts/config_contracts.py --check --installed'
    fi
    if [[ "${1:-}" == preview ]]; then
        printf '# 远端独占维护租约 + 遗留进程检查；失败保持。模式: %s\n%s\n' "$operation" "$command"
        printf '# 仅完整默认构建及配置检查成功清除未完成标记；部分包构建保持 first-trial 禁止。\n'
    else
        local prefix
        prefix="$(maintenance_prefix "$operation")" || return $?
        printf '%s bash -c %s\n' "$prefix" "$(shell_quote "$command")"
    fi
}

show_nav_dry_run() {
    printf '[DRY-RUN] 命令: %s\n目标: %s\n工作区: %s\n' "$NAV_COMMAND" "$NUC" "$NUC_WS"
    printf 'ROS 环境: %s\nsmall_gicp: %s\n' "$NUC_ROS_SETUP" "$NUC_SMALL_GICP_DIR"
    case "$NAV_COMMAND" in
        build|migrate)
            [[ "$NAV_COMMAND" != migrate ]] || printf '步骤: 检查连接 → 核验来源并同步代码 → 核验依赖并编译\n'
            build_remote_command preview ;;
        sync-code) printf '步骤: 核验来源锁 → 远端独占维护租约/遗留进程检查 → 同步源码；保留地图与未完成标记，完整 build 后再启动\n' ;;
        maps) printf '步骤: 列出 NUC 保存原件、导航地图和安装文件；不选择或启动地图\n' ;;
        *) printf '地图: %s\n模式: %s\n步骤: 检查地图 → %s（保留现有事务与回滚）\n' \
               "${NAV_ARGS[0]}" "${NAV_ARGS[1]:-reality}" "$NAV_COMMAND" ;;
    esac
    if [[ "$NAV_COMMAND" == pull-slam ]]; then
        printf '拉取来源: %s\n本地目录: %s\n' "$NAV_MAP_SOURCE" "${NAV_MAP_OUTPUT:-自动创建独立快照目录}"
    fi
    if [[ -n "$NAV_MAP_FROM" ]]; then
        python3 -B "${NAV_SCRIPT_DIR}/scripts/map_edit.py" "$NAV_MAP_FROM" --world "${NAV_ARGS[0]}" || return $?
    fi
    [[ -z "$NAV_MAP_AS" ]] || printf '安装后的地图名: %s\n' "$NAV_MAP_AS"
    printf '仅显示计划；远端文件存在性、来源和运行状态将在实际执行时核验。\n'
}

nav_main() {
    NAV_COMMAND="${1:-help}"
    (( $# == 0 )) || shift
    local argument
    local -a NAV_DDS_ARGS=()
    case "$NAV_COMMAND" in
        first-trial) python3 -B "${NAV_SCRIPT_DIR}/scripts/new_sentry_trial.py" "$@"; return $? ;;
        record) bash "${NAV_SCRIPT_DIR}/scripts/record_real_evidence.sh" "$@"; return $? ;;
        evidence) python3 -B "${NAV_SCRIPT_DIR}/scripts/evidence_tool.py" "$@"; return $? ;;
        params) python3 -B "${NAV_SCRIPT_DIR}/scripts/params.py" "$@"; return $? ;;
        config-check) python3 -B "${NAV_SCRIPT_DIR}/scripts/config_contracts.py" "$@"; return $? ;;
        analyze-nav) python3 -B "${NAV_SCRIPT_DIR}/scripts/analyze_navigation.py" "$@"; return $? ;;
        doctor) python3 -B "${NAV_SCRIPT_DIR}/scripts/nav_doctor.py" "$@"; return $? ;;
        verify) bash "${NAV_SCRIPT_DIR}/scripts/verify_new_sentry_nav.sh" "$@"; return $? ;;
        verify-safety-chain) python3 -B "${NAV_SCRIPT_DIR}/scripts/verify_safety_chain.py" "$@"; return $? ;;
        help|-h|--help)
            (( $# <= 1 )) || { nav_usage_error 'help 只接受一个命令名'; return 2; }
            case "${1:-help}" in
                help|-h|--help) cmd_help ;;
                *) nav_main "$1" --help ;;
            esac
            return $? ;;
        ssh|sync-code|build|migrate|maps|pull-slam|export-map|deploy-map|activate-slam|local-rviz|rviz|raw-rviz|sim-rviz) ;;
        *) nav_usage_error "未知命令: $NAV_COMMAND"; return 2 ;;
    esac
    for argument in "$@"; do
        if [[ "$argument" == -h || "$argument" == --help ]]; then cmd_help "$NAV_COMMAND"; return 0; fi
    done
    parse_nav_options "$@" || return $?
    case "$NAV_COMMAND" in
        local-rviz|rviz) cmd_local_rviz "${NAV_ARGS[0]:-true}" navigation false "${NAV_DDS_ARGS[@]}"; return $? ;;
        raw-rviz) cmd_local_rviz "${NAV_ARGS[0]:-true}" raw false "${NAV_DDS_ARGS[@]}"; return $? ;;
        sim-rviz) cmd_local_rviz "${NAV_ARGS[0]:-true}" navigation true "${NAV_DDS_ARGS[@]}"; return $? ;;
    esac
    load_machine_settings || return $?
    if [[ "$NAV_DRY_RUN" == true ]]; then show_nav_dry_run; return $?; fi
    case "$NAV_COMMAND" in
        ssh) cmd_ssh ;;
        sync-code) cmd_sync_code ;;
        build) cmd_build ;;
        migrate) cmd_migrate ;;
        maps) cmd_maps ;;
        pull-slam) cmd_pull_slam "${NAV_ARGS[0]}" "${NAV_ARGS[1]:-reality}" "$NAV_MAP_SOURCE" "$NAV_MAP_OUTPUT" ;;
        export-map) cmd_export_map "${NAV_ARGS[@]}" ;;
        deploy-map) cmd_deploy_map "${NAV_ARGS[0]}" "${NAV_ARGS[1]:-reality}" "$NAV_MAP_FROM" ;;
        activate-slam) cmd_activate_slam "${NAV_ARGS[0]}" "$NAV_MAP_AS" ;;
    esac
}
