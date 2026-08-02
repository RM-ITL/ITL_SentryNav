#!/bin/bash
# ===========================================================
# ITL_SentryNav 工作流脚本（从 ITL_SentryUpstream/nav.sh 移植删减）
# 用法: ./nav.sh <命令> [参数]
# ============================================================

set -euo pipefail

# ======================== 配置区 ========================
NUC_USER="${NUC_USER:-shaobing}"
NUC_HOST="${NUC_HOST:-192.168.8.117}"
NUC_WS="${NUC_WS:-~/ros_ws/ITL_SentryNav}"
NUC_ROS_SETUP="/opt/ros/humble/setup.bash"
NUC_SMALL_GICP_DIR="~/small_gicp"  # NUC 离线环境：small_gicp 本地副本（CMake FetchContent 走本地）
LAPTOP_WS="$(cd "$(dirname "$0")" && pwd)"

# 地图组织：sentry_localization 包内
NAV_PKG="src/sentry_localization"
REALITY_MAP_DIR="${NAV_PKG}/maps/reality"
REALITY_PCD_DIR="${NAV_PKG}/pcd/reality"
SIMULATION_MAP_DIR="${NAV_PKG}/maps/simulation"
SIMULATION_PCD_DIR="${NAV_PKG}/pcd/simulation"
DEFAULT_MODE="reality"
SLAM_OUTPUT_DIR="outputs/slam"
NUC="${NUC_USER}@${NUC_HOST}"
SSH_CONTROL_PATH="/tmp/itl_sentry_nav_mux_%r@%h:%p"
SSH_OPTIONS=(
    -o ControlMaster=auto
    -o ControlPersist=10m
    -o "ControlPath=${SSH_CONTROL_PATH}"
)

# ======================== 颜色 ========================
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

info()  { echo -e "${GREEN}[INFO]${NC} $*"; }
warn()  { echo -e "${YELLOW}[WARN]${NC} $*"; }
error() { echo -e "${RED}[ERROR]${NC} $*"; exit 1; }

ssh_base() { ssh "${SSH_OPTIONS[@]}" "$@"; }
scp_base() { scp "${SSH_OPTIONS[@]}" "$@"; }
remote_shell() { ssh_base "${NUC}" "bash -lc '$1'"; }
remote_ros_shell() {
    remote_shell "source ${NUC_ROS_SETUP} && $1"
}

check_ssh_connection() {
    info "检查 SSH 连通性: ${NUC}"
    remote_shell "echo connected >/dev/null"
}

normalize_mode() {
    local mode="${1:-${DEFAULT_MODE}}"
    case "$mode" in
        reality|simulation) echo "$mode" ;;
        real) echo "reality" ;;
        sim) echo "simulation" ;;
        *) error "未知模式: ${mode}（可选: reality / simulation）" ;;
    esac
}

set_mode_paths() {
    local mode
    mode="$(normalize_mode "${1:-${DEFAULT_MODE}}")"
    case "$mode" in
        reality)
            MAP_DIR="${REALITY_MAP_DIR}"
            PCD_DIR="${REALITY_PCD_DIR}"
            ;;
        simulation)
            MAP_DIR="${SIMULATION_MAP_DIR}"
            PCD_DIR="${SIMULATION_PCD_DIR}"
            ;;
    esac
}

backup_existing_assets() {
    local world="$1" map_dir="$2" pcd_dir="$3"
    local archive_dir="${LAPTOP_WS}/${map_dir}/archive"
    local has_existing=false
    for f in "${LAPTOP_WS}/${map_dir}/${world}".{yaml,pgm} "${LAPTOP_WS}/${pcd_dir}/${world}.pcd"; do
        [[ -f "$f" ]] && has_existing=true && break
    done
    if $has_existing; then
        local ts; ts=$(date +%Y%m%d_%H%M%S)
        local bak="${archive_dir}/${world}_${ts}"
        mkdir -p "$bak"
        for f in "${LAPTOP_WS}/${map_dir}/${world}".{yaml,pgm}; do [[ -f "$f" ]] && cp "$f" "$bak/"; done
        [[ -f "${LAPTOP_WS}/${pcd_dir}/${world}.pcd" ]] && cp "${LAPTOP_WS}/${pcd_dir}/${world}.pcd" "$bak/"
        info "已备份旧地图到 ${map_dir}/archive/${world}_${ts}/"
    fi
}

fix_yaml_image_path() {
    local yaml_file="$1" image_name="$2"
    if [[ -f "$yaml_file" ]]; then
        sed -i "s|^image:.*|image: ${image_name}|" "$yaml_file"
        info "已修正 $(realpath --relative-to="${LAPTOP_WS}" "$yaml_file") image 路径为相对"
    fi
}

# ======================== 命令实现 ========================

cmd_ssh() {
    info "连接 NUC: ${NUC}"
    info "提示: 建议先 tmux 或 tmux attach"
    ssh_base "${NUC}"
}

# 记录本次部署真正使用的上游源码状态。
#
# 背景：src/ 下多个包是指向 ITL_SentryUpstream / ITL_AutoAim 的绝对路径 symlink，
# 而下面的 rsync 用 --copy-unsafe-links 把它们解引用后实体复制到 NUC。
# 因此 NUC 上构建的输入是"上游工作树的当前内容"，而不是 MANIFEST.md 里记录的
# commit hash —— 上游只要有未提交改动，MANIFEST 的 hash 就无法复现 NUC 二进制。
# 短期内无法转 .repos/submodule，至少要让每次部署留下可核对的实际来源快照。
write_upstream_provenance() {
    local out="${LAPTOP_WS}/tmp/deploy_provenance.txt"
    mkdir -p "$(dirname "$out")"
    {
        echo "# ITL_SentryNav 部署来源快照（由 nav.sh sync-code 自动生成，勿手改）"
        echo "# 生成时间: $(date -Iseconds)"
        echo "# 说明: rsync --copy-unsafe-links 会解引用 symlink，故实际构建输入是下列"
        echo "#       工作树内容。dirty=yes 表示该上游仓有未提交改动，MANIFEST.md 的"
        echo "#       commit hash 不足以复现本次部署。"
        echo
        printf '%-28s %-12s %-42s %s\n' "本仓路径" "类型" "来源仓 HEAD" "dirty"
        local entry target repo head dirty kind
        for entry in "${LAPTOP_WS}"/src/*; do
            [[ -e "$entry" ]] || continue
            if [[ -L "$entry" ]]; then
                kind="symlink"
                target="$(readlink -f "$entry" || true)"
            else
                kind="in-repo"
                target="$entry"
            fi
            # 部分包自带嵌套 .git（point_lio / livox_ros_driver2 /
            # small_gicp_relocalization）。它们是 submodule gitlink 文件，且当前
            # gitdir 指向已不存在的 .git/modules/<name>，git 无法读出 HEAD。
            # 这类包的源码版本目前完全不可追溯，必须如实标记而不是静默跳过。
            if [[ -f "$target/.git" ]]; then
                if git -C "$target" rev-parse HEAD >/dev/null 2>&1; then
                    head="$(git -C "$target" rev-parse HEAD)"
                    [[ -n "$(git -C "$target" status --porcelain 2>/dev/null)" ]] && dirty="yes" || dirty="no"
                else
                    head="BROKEN-GITLINK-untraceable"
                    dirty="unknown"
                fi
                printf '%-28s %-12s %-42s %s\n' "src/$(basename "$entry")" "$kind" "$head" "$dirty"
                continue
            fi

            repo="$(git -C "$target" rev-parse --show-toplevel 2>/dev/null || echo '')"
            if [[ -n "$repo" ]]; then
                head="$(git -C "$repo" rev-parse HEAD 2>/dev/null || echo unknown)"
                if [[ -n "$(git -C "$repo" status --porcelain -- "$target" 2>/dev/null)" ]]; then
                    dirty="yes"
                else
                    dirty="no"
                fi
            else
                head="not-a-git-repo"
                dirty="unknown"
            fi
            printf '%-28s %-12s %-42s %s\n' "src/$(basename "$entry")" "$kind" "$head" "$dirty"
        done
    } > "$out"
    info "已生成部署来源快照: tmp/deploy_provenance.txt"
    if grep -q ' yes$' "$out"; then
        warn "上游存在未提交改动（见快照 dirty=yes 行）：本次 NUC 构建无法仅凭 MANIFEST commit 复现。"
    fi
    if grep -q 'BROKEN-GITLINK-untraceable' "$out"; then
        warn "存在 gitlink 已失效的包（快照中 BROKEN-GITLINK-untraceable）：其源码版本完全不可追溯。"
    fi
}

cmd_sync_code() {
    info "同步代码: 笔记本 → NUC"
    info "目标: ${NUC}:${NUC_WS}/"
    write_upstream_provenance
    remote_shell "mkdir -p ${NUC_WS}"
    rsync -avz --delete --copy-unsafe-links \
        --exclude='build/' --exclude='install/' --exclude='log/' \
        --exclude='.git/' --exclude='/outputs/' --exclude='/docs/' \
        --exclude="/${REALITY_MAP_DIR}/" --exclude="/${REALITY_PCD_DIR}/" \
        --include='src/***' --include='scripts/***' \
        --include='nav.sh' --include='README.md' --include='MANIFEST.md' \
        --include='.gitignore' --exclude='*' \
        "${LAPTOP_WS}/" "${NUC}:${NUC_WS}/"
    # 快照随代码上机，便于现场直接核对本次构建的真实来源。
    if [[ -f "${LAPTOP_WS}/tmp/deploy_provenance.txt" ]]; then
        scp_base "${LAPTOP_WS}/tmp/deploy_provenance.txt" "${NUC}:${NUC_WS}/deploy_provenance.txt" \
            >/dev/null 2>&1 && info "来源快照已同步到 ${NUC_WS}/deploy_provenance.txt" \
            || warn "来源快照同步失败（不影响代码同步）"
    fi
    info "同步完成。如改了 C++，远程编译: ./nav.sh build"
}

cmd_build() {
    info "在 NUC 上远程编译 ITL_SentryNav..."
    info "small_gicp FetchContent 走本地副本: ${NUC_SMALL_GICP_DIR}"
    remote_ros_shell "cd ${NUC_WS} && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=${NUC_SMALL_GICP_DIR}"
}

normalize_bool() {
    local value="${1:-true}"
    case "${value,,}" in
        true|1|yes|on) echo "true" ;;
        false|0|no|off) echo "false" ;;
        *) error "布尔参数只能是 true/false（也接受 1/0、yes/no、on/off）" ;;
    esac
}

cmd_local_rviz() {
    local enabled profile rviz_name rviz_config use_sim_time
    enabled="$(normalize_bool "${1:-true}")"
    profile="${2:-navigation}"
    # 仿真下必须为 true：仿真节点的时间戳是 sim time（从 0 开始），wall time 是 1.7e9
    # 量级，两者相差十几亿秒，RViz 会把所有 TF 判成过期，机器人和 TF 一律显示不出来。
    use_sim_time="$(normalize_bool "${3:-false}")"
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

    [[ -n "${DISPLAY:-}" ]] || error "当前终端没有 DISPLAY，无法启动本地 RViz。"
    [[ -f "$rviz_config" ]] \
        || error "本地 sisyphus_nav 尚未构建。先执行: colcon build --symlink-install --packages-select sisyphus_nav"

    export ROS_DOMAIN_ID="${SENTRY_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-0}}"
    export ROS_LOCALHOST_ONLY=0
    export RMW_IMPLEMENTATION="${SENTRY_RMW_IMPLEMENTATION:-${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}}"

    set +u
    # 避免从其他 colcon overlay 遗留的内部变量把 /opt/ros 的 setup 错指向当前目录。
    unset COLCON_CURRENT_PREFIX
    source /opt/ros/humble/setup.bash
    source "${LAPTOP_WS}/install/setup.bash"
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

cmd_pull_slam() {
    local world="${1:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh pull-slam <场地名> [reality|simulation]"

    local ts; ts=$(date +%Y%m%d_%H%M%S)
    local snapshot_dir="${LAPTOP_WS}/${SLAM_OUTPUT_DIR}/${world}_${ts}"
    mkdir -p "$snapshot_dir"

    info "从 NUC 拉取建图快照到 ${SLAM_OUTPUT_DIR}/${world}_${ts}/"
    check_ssh_connection

    local yaml_ok=0 pgm_ok=0
    scp_base "${NUC}:~/${world}.yaml" "${snapshot_dir}/${world}.yaml" 2>/dev/null \
        && yaml_ok=1 && info "YAML → ${snapshot_dir}/${world}.yaml" \
        || warn "${world}.yaml 未找到（默认在 NUC ~ 下）"
    scp_base "${NUC}:~/${world}.pgm" "${snapshot_dir}/${world}.pgm" 2>/dev/null \
        && pgm_ok=1 && info "PGM → ${snapshot_dir}/${world}.pgm" \
        || warn "${world}.pgm 未找到"

    [[ $yaml_ok -eq 1 ]] && fix_yaml_image_path "${snapshot_dir}/${world}.yaml" "${world}.pgm"

    if [[ $yaml_ok -eq 1 && $pgm_ok -eq 1 ]]; then
        info "二维地图快照完整。查看：eog ${snapshot_dir}/${world}.pgm"
    else
        warn "快照不完整。请确认 NUC 上 map_saver_cli -f ~/${world} 是否运行过"
    fi
}

cmd_export_map() {
    local world="${1:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh export-map <场地名> [reality|simulation]"

    info "从 NUC 导出建图到导航输入: ${world}"
    check_ssh_connection
    mkdir -p "${LAPTOP_WS}/${MAP_DIR}" "${LAPTOP_WS}/${PCD_DIR}"
    backup_existing_assets "$world" "$MAP_DIR" "$PCD_DIR"

    scp_base "${NUC}:~/${world}.yaml" "${LAPTOP_WS}/${MAP_DIR}/${world}.yaml" \
        || warn "${world}.yaml 未找到"
    scp_base "${NUC}:~/${world}.pgm" "${LAPTOP_WS}/${MAP_DIR}/${world}.pgm" \
        || warn "${world}.pgm 未找到"

    fix_yaml_image_path "${LAPTOP_WS}/${MAP_DIR}/${world}.yaml" "${world}.pgm"

    info "下一步: ./nav.sh deploy-map ${world}"
}

cmd_deploy_map() {
    local world="${1:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh deploy-map <场地名> [reality|simulation]"

    local yaml="${LAPTOP_WS}/${MAP_DIR}/${world}.yaml"
    local pgm="${LAPTOP_WS}/${MAP_DIR}/${world}.pgm"
    local missing=0
    for f in "$yaml" "$pgm"; do [[ -f "$f" ]] || { warn "缺少 $f"; missing=1; }; done
    [[ $missing -eq 1 ]] && error "文件不完整，先 export-map"

    info "发布地图到 NUC: ${world}"
    check_ssh_connection
    remote_shell "mkdir -p ${NUC_WS}/${MAP_DIR} ${NUC_WS}/${PCD_DIR}"
    scp_base "$yaml" "$pgm" "${NUC}:${NUC_WS}/${MAP_DIR}/"
    local pcd="${LAPTOP_WS}/${PCD_DIR}/${world}.pcd"
    [[ -f "$pcd" ]] && scp_base "$pcd" "${NUC}:${NUC_WS}/${PCD_DIR}/" \
        && info "同时部署可选 PCD: ${world}.pcd"
    info "在 NUC 重新链接 sentry_localization..."
    remote_ros_shell "cd ${NUC_WS} && colcon build --symlink-install --packages-select sentry_localization"
    info "地图部署完成。"
    info "正式入口: ros2 launch sentry_bringup competition.launch.py world:=${world} slam:=false"
    info "当前旧 C 板入口: ros2 launch lower_serial_probe legacy_nav_validation.launch.py world:=${world} use_static_map:=true enabled:=true dry_run:=false operator_gate_verified:=true"
}

cmd_activate_slam() {
    local world="${1:-}"
    [[ -z "$world" ]] && error "用法: ./nav.sh activate-slam <场地名>"
    info "直接把 NUC 当前建图结果装进 NUC 导航输入: ${world}"
    check_ssh_connection
    remote_shell "mkdir -p ${NUC_WS}/${REALITY_MAP_DIR} ${NUC_WS}/${REALITY_PCD_DIR}"
    remote_shell "cp ~/${world}.yaml ${NUC_WS}/${REALITY_MAP_DIR}/${world}.yaml"
    remote_shell "cp ~/${world}.pgm ${NUC_WS}/${REALITY_MAP_DIR}/${world}.pgm"
    remote_shell "sed -i \"s|^image:.*|image: ${world}.pgm|\" ${NUC_WS}/${REALITY_MAP_DIR}/${world}.yaml"
    remote_ros_shell "cd ${NUC_WS} && colcon build --symlink-install --packages-select sentry_localization"
    info "地图激活完成。"
    info "正式入口: ros2 launch sentry_bringup competition.launch.py world:=${world} slam:=false"
    info "当前旧 C 板入口: ros2 launch lower_serial_probe legacy_nav_validation.launch.py world:=${world} use_static_map:=true enabled:=true dry_run:=false operator_gate_verified:=true"
}

cmd_migrate() {
    info "开始迁移到 NUC: ${NUC}"
    check_ssh_connection
    cmd_sync_code
    cmd_build
    info "迁移完成。./nav.sh ssh 后启动"
}

cmd_help() {
    echo -e "${CYAN}ITL_SentryNav 工作流脚本${NC}"
    echo ""
    echo "用法: ./nav.sh <命令> [参数]"
    echo ""
    echo "连接 / 部署:"
    echo "  ssh                            SSH 到 NUC"
    echo "  sync-code                      笔记本代码 → NUC (rsync)"
    echo "  build                          NUC 远程编译"
    echo "  migrate                        sync-code + build"
    echo ""
    echo "本地远程导航 RViz（不在 NUC 启动 GUI）:"
    echo "  local-rviz [true|false]        本地显示运行地图/TF/代价地图/路径，并可发送 Goal"
    echo "  rviz [true|false]              local-rviz 的短别名"
    echo "  raw-rviz [true|false]          本地只看 /livox/lidar/pointcloud，Fixed Frame=mid360_frame"
    echo "  sim-rviz [true|false]          同 local-rviz 但 use_sim_time:=true（仿真必须用这个）"
    echo "  环境变量: SENTRY_ROS_DOMAIN_ID（默认 0）、SENTRY_RMW_IMPLEMENTATION（默认 rmw_fastrtps_cpp）"
    echo ""
    echo "二维栅格地图管理（NUC 上 slam:=true 建图后用）:"
    echo "  pull-slam <场地名> [模式]      建图结果 → outputs/slam/<场地名_时间戳>/（先检查）"
    echo "  export-map <场地名> [模式]     建图结果 → 笔记本导航输入"
    echo "  deploy-map <场地名> [模式]     笔记本地图 → NUC + 远程编译 sentry_localization"
    echo "  activate-slam <场地名>         NUC 当前建图结果直接装进 NUC 导航输入（最快 1 步）"
    echo ""
    echo "配置（编辑本脚本顶部）:"
    echo "  NUC_HOST     NUC 地址（当前: ${NUC_HOST}）"
    echo "  NUC_USER     NUC 用户（当前: ${NUC_USER}）"
    echo "  NUC_WS       NUC 上仓库路径（当前: ${NUC_WS}）"
    echo ""
    echo "典型工作流:"
    echo "  1. 先停止 NUC 上现有导航，再执行 ./nav.sh migrate"
    echo "  2. ./nav.sh ssh                             # 连上 NUC，进入 tmux"
    echo "     ros2 launch sentry_bringup competition.launch.py world:=<name> slam:=true use_rviz:=false"
    echo "     # 笔记本另开终端: ./nav.sh local-rviz true"
    echo "     # 遥控车走完场地"
    echo "     ros2 run nav2_map_server map_saver_cli -f ~/<name>"
    echo "     # 地图确认无明显重影后结束建图"
    echo "  3. ./nav.sh pull-slam <name>                # 拉到 outputs/slam 检查"
    echo "  4. ./nav.sh export-map <name>               # 确认后放进笔记本输入"
    echo "  5. ./nav.sh deploy-map <name>               # 推回 NUC + 编译"
    echo "  6. ./nav.sh ssh"
    echo "     source ~/lower_serial_probe_ws/install/setup.bash"
    echo "     ros2 launch lower_serial_probe legacy_nav_validation.launch.py world:=<name> use_static_map:=true use_rviz:=false enabled:=true dry_run:=false operator_gate_verified:=true"
    echo ""
    echo "完整逐步命令: docs/current/二维栅格建图流程.md"
}

# ======================== 入口 ========================
case "${1:-help}" in
    ssh)          cmd_ssh ;;
    sync-code)    cmd_sync_code ;;
    build)        cmd_build ;;
    local-rviz|rviz) cmd_local_rviz "${2:-true}" "navigation" ;;
    raw-rviz)     cmd_local_rviz "${2:-true}" "raw" ;;
    sim-rviz)     cmd_local_rviz "${2:-true}" "navigation" "true" ;;
    pull-slam)    cmd_pull_slam "${2:-}" "${3:-}" ;;
    export-map)   cmd_export_map "${2:-}" "${3:-}" ;;
    activate-slam) cmd_activate_slam "${2:-}" ;;
    deploy-map)   cmd_deploy_map "${2:-}" "${3:-}" ;;
    migrate)      cmd_migrate ;;
    help|--help)  cmd_help ;;
    *)            error "未知命令: $1\n执行 ./nav.sh help 查看帮助" ;;
esac
