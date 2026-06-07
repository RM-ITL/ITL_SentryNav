#!/bin/bash
# ===========================================================
# ITL_SentryNav 工作流脚本（从 ITL_SentryUpstream/nav.sh 移植删减）
# 用法: ./nav.sh <命令> [参数]
# ============================================================

set -euo pipefail

# ======================== 配置区 ========================
NUC_USER="shaobing"
NUC_HOST="192.168.8.107"
NUC_WS="~/ros_ws/ITL_SentryNav"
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
PCD_OUTPUT="src/point_lio/PCD/scans.pcd"  # Point-LIO 建图输出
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

cmd_sync_code() {
    info "同步代码: 笔记本 → NUC"
    info "目标: ${NUC}:${NUC_WS}/"
    remote_shell "mkdir -p ${NUC_WS}"
    rsync -avz --delete --copy-unsafe-links \
        --exclude='build/' --exclude='install/' --exclude='log/' \
        --exclude='.git/' --exclude='/outputs/' --exclude='/docs/' \
        --exclude="/${REALITY_MAP_DIR}/" --exclude="/${REALITY_PCD_DIR}/" \
        --include='src/***' --include='scripts/***' \
        --include='nav.sh' --include='README.md' --include='MANIFEST.md' \
        --include='.gitignore' --exclude='*' \
        "${LAPTOP_WS}/" "${NUC}:${NUC_WS}/"
    info "同步完成。如改了 C++，远程编译: ./nav.sh build"
}

cmd_build() {
    info "在 NUC 上远程编译 ITL_SentryNav..."
    info "small_gicp FetchContent 走本地副本: ${NUC_SMALL_GICP_DIR}"
    remote_ros_shell "cd ${NUC_WS} && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=${NUC_SMALL_GICP_DIR}"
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

    local pcd_ok=0 yaml_ok=0 pgm_ok=0
    scp_base "${NUC}:${NUC_WS}/${PCD_OUTPUT}" "${snapshot_dir}/${world}.pcd" 2>/dev/null \
        && pcd_ok=1 && info "PCD → ${snapshot_dir}/${world}.pcd" \
        || warn "PCD 拉取失败"
    scp_base "${NUC}:~/${world}.yaml" "${snapshot_dir}/${world}.yaml" 2>/dev/null \
        && yaml_ok=1 && info "YAML → ${snapshot_dir}/${world}.yaml" \
        || warn "${world}.yaml 未找到（默认在 NUC ~ 下）"
    scp_base "${NUC}:~/${world}.pgm" "${snapshot_dir}/${world}.pgm" 2>/dev/null \
        && pgm_ok=1 && info "PGM → ${snapshot_dir}/${world}.pgm" \
        || warn "${world}.pgm 未找到"

    [[ $yaml_ok -eq 1 ]] && fix_yaml_image_path "${snapshot_dir}/${world}.yaml" "${world}.pgm"

    if [[ $yaml_ok -eq 1 && $pgm_ok -eq 1 && $pcd_ok -eq 1 ]]; then
        info "快照完整。查看：eog ${snapshot_dir}/${world}.pgm / pcl_viewer ${snapshot_dir}/${world}.pcd"
    else
        warn "快照不完整。请确认 NUC 上 map_saver_cli -f ${world} 是否运行过"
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

    scp_base "${NUC}:${NUC_WS}/${PCD_OUTPUT}" "${LAPTOP_WS}/${PCD_DIR}/${world}.pcd" \
        || warn "PCD 拉取失败"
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
    local pcd="${LAPTOP_WS}/${PCD_DIR}/${world}.pcd"
    local missing=0
    for f in "$yaml" "$pgm" "$pcd"; do [[ -f "$f" ]] || { warn "缺少 $f"; missing=1; }; done
    [[ $missing -eq 1 ]] && error "文件不完整，先 export-map"

    info "发布地图到 NUC: ${world}"
    check_ssh_connection
    remote_shell "mkdir -p ${NUC_WS}/${MAP_DIR} ${NUC_WS}/${PCD_DIR}"
    scp_base "$yaml" "$pgm" "${NUC}:${NUC_WS}/${MAP_DIR}/"
    scp_base "$pcd" "${NUC}:${NUC_WS}/${PCD_DIR}/"
    info "在 NUC 重新链接 sentry_localization..."
    remote_ros_shell "cd ${NUC_WS} && colcon build --symlink-install --packages-select sentry_localization"
    info "完成。NUC 上启动: ros2 launch sentry_bringup competition.launch.py world:=${world} slam:=false"
}

cmd_activate_slam() {
    local world="${1:-}"
    [[ -z "$world" ]] && error "用法: ./nav.sh activate-slam <场地名>"
    info "直接把 NUC 当前建图结果装进 NUC 导航输入: ${world}"
    check_ssh_connection
    remote_shell "mkdir -p ${NUC_WS}/${REALITY_MAP_DIR} ${NUC_WS}/${REALITY_PCD_DIR}"
    remote_shell "cp ~/${world}.yaml ${NUC_WS}/${REALITY_MAP_DIR}/${world}.yaml"
    remote_shell "cp ~/${world}.pgm ${NUC_WS}/${REALITY_MAP_DIR}/${world}.pgm"
    remote_shell "cp ${NUC_WS}/${PCD_OUTPUT} ${NUC_WS}/${REALITY_PCD_DIR}/${world}.pcd"
    remote_shell "sed -i \"s|^image:.*|image: ${world}.pgm|\" ${NUC_WS}/${REALITY_MAP_DIR}/${world}.yaml"
    remote_ros_shell "cd ${NUC_WS} && colcon build --symlink-install --packages-select sentry_localization"
    info "完成。NUC 上启动: ros2 launch sentry_bringup competition.launch.py world:=${world} slam:=false"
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
    echo "地图管理（NUC 上 ros2 launch ... slam:=true 建图后用）:"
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
    echo "  1. ./nav.sh migrate                         # 同步代码 + 远程编译"
    echo "  2. ./nav.sh ssh                             # 连上 NUC，tmux"
    echo "     ros2 launch sentry_bringup competition.launch.py world:=<name> slam:=true"
    echo "     # 遥控车走完场地"
    echo "     ros2 run nav2_map_server map_saver_cli -f <name>"
    echo "     # 优雅退出 Point-LIO（让它写 scans.pcd）"
    echo "  3. ./nav.sh pull-slam <name>                # 拉到 outputs/slam 检查"
    echo "  4. ./nav.sh export-map <name>               # 确认后放进笔记本输入"
    echo "  5. ./nav.sh deploy-map <name>               # 推回 NUC + 编译"
    echo "  6. ./nav.sh ssh"
    echo "     ros2 launch sentry_bringup competition.launch.py world:=<name> slam:=false"
}

# ======================== 入口 ========================
case "${1:-help}" in
    ssh)          cmd_ssh ;;
    sync-code)    cmd_sync_code ;;
    build)        cmd_build ;;
    pull-slam)    cmd_pull_slam "${2:-}" "${3:-}" ;;
    export-map)   cmd_export_map "${2:-}" "${3:-}" ;;
    activate-slam) cmd_activate_slam "${2:-}" ;;
    deploy-map)   cmd_deploy_map "${2:-}" "${3:-}" ;;
    migrate)      cmd_migrate ;;
    help|--help)  cmd_help ;;
    *)            error "未知命令: $1\n执行 ./nav.sh help 查看帮助" ;;
esac
