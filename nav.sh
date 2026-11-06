#!/bin/bash
# ===========================================================
# ITL_SentryNav 工作流脚本（从 ITL_SentryUpstream/nav.sh 移植删减）
# 用法: ./nav.sh <命令> [参数]
# ============================================================

set -euo pipefail

# ======================== 配置区 ========================
NAV_SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LAPTOP_WS="${NAV_SCRIPT_DIR}"

# 地图组织：sentry_localization 包内
NAV_PKG="src/sentry_localization"
REALITY_MAP_DIR="${NAV_PKG}/maps/reality"
REALITY_PCD_DIR="${NAV_PKG}/pcd/reality"
SIMULATION_MAP_DIR="${NAV_PKG}/maps/simulation"
SIMULATION_PCD_DIR="${NAV_PKG}/pcd/simulation"
DEFAULT_MODE="reality"
SLAM_OUTPUT_DIR="outputs/slam"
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
error_status() {
    local status="$1"
    shift
    (( status != 0 )) || status=1
    echo -e "${RED}[ERROR]${NC} $*" >&2
    exit "$status"
}

source "${NAV_SCRIPT_DIR}/scripts/nav/remote.sh"

install_transaction_signal_traps() {
    trap 'exit 130' INT
    trap 'exit 143' TERM
    trap 'exit 129' HUP
    trap 'exit 131' QUIT
}

check_ssh_connection() {
    info "检查 SSH 连通性: ${NUC}"
    remote_shell "echo connected >/dev/null"
}

source "${NAV_SCRIPT_DIR}/scripts/nav/map_transactions.sh"

cmd_ssh() {
    info "连接 NUC: ${NUC}"
    info "提示: 建议先 tmux 或 tmux attach"
    ssh_base "${NUC}"
}

# 从已核验的暂存源码同步，并记录逐文件身份。
source "${NAV_SCRIPT_DIR}/scripts/nav/deployment.sh"

source "${NAV_SCRIPT_DIR}/scripts/nav/rviz.sh"

source "${NAV_SCRIPT_DIR}/scripts/nav/maps.sh"

cmd_migrate() {
    info "开始迁移到 NUC: ${NUC}"
    check_ssh_connection
    cmd_sync_code
    cmd_build
    info "迁移完成。./nav.sh ssh 后启动"
}

cmd_help() {
    cat <<'USAGE'
ITL_SentryNav 工作流
用法: ./nav.sh <命令> [参数]
所有命令支持 -h/--help；未知参数在执行前返回 2。

连接与部署:
  ssh                              连接 NUC
  sync-code [--dry-run]             核验来源并同步代码，保留实车地图
  build [--dry-run]                 核验固定依赖后远程编译
  migrate [--dry-run]               检查连接、同步代码、核验依赖并编译
  build/migrate 可选: --packages-up-to <包...> 或 --packages-select <包...>
  --packages-up-to 包含工作区依赖；--packages-select 用于已有依赖安装的增量构建。
  同步/构建拒绝运行中的工作区，不自动停栈；同步或失败后保留维护标记。
  部分包构建不清标记；完整默认 build 与配置检查成功后才允许 first-trial。

机器配置（上述命令与地图命令可用）:
  --machine <名称或JSON路径>        默认 config/machines/nuc.json
  --host <主机> --user <用户> --workspace <远端绝对路径或~/路径>
  --ros-setup <路径> --small-gicp-dir <路径>
  优先级: 显式参数 > NUC_* 环境变量 > 机器配置 > 通用默认值
  环境变量: SENTRY_MACHINE、NUC_HOST、NUC_USER、NUC_WS、NUC_ROS_SETUP、NUC_SMALL_GICP_DIR
  dry-run 保留远端 ~/ 表示，只显示计划，不查询远端 HOME 或写入文件。

新车录包与业务（在 NUC 各用一个终端）:
  record --mode <mapping|navigation> --label <标签> [录制选项]
  first-trial <mapping|navigation> --world <trial_新图名> --robot-radius <米>
  first-trial 的 --dry-run 显示最终配置；半径必须显式提供并有车辆包络依据。
  first-trial --config <tuning.yaml> 显式选数据；仍由安装编译器冻结并执行原安全检查。
  先开录包，再启动业务；录包 READY 且业务预检通过后按现场流程操作。

二维地图管理:
  maps                             列出 NUC 保存的地图与安装状态
  activate-slam <保存名> [--as <新名>]  不编辑：直接在 NUC 复制并安装，保留原图
  pull-slam <地图名> [reality|simulation] [--output <新目录>] [--source saved|deployed]
                                   拉回编辑；默认从 ~/，deployed 从导航地图目录
  deploy-map <导航名> [reality|simulation] [--from <本地.yaml>]
                                   传回所选编辑副本并安装；自动改文件名和 image
  export-map <地图名> [reality|simulation]
                                   从 NUC ~/ 重新下载到本机源码；不会采用编辑副本
  地图命令支持 --dry-run；新图无需手动移动，也无需另跑全仓构建。

可视化:
  local-rviz|rviz [true|false]       本地远程导航 RViz
  raw-rviz [true|false]             原始 Mid360 点云
  sim-rviz [true|false]             仿真时钟下的 RViz
  可选 --dds-peer <IPv4> 或 --dds-profile <持久XML路径>

检查:
  params show|explain|diff|check      tuning.yaml 参数、说明、来源与源/安装检查（不连接 ROS）
  params generate                   从 tuning.yaml 生成首轮 Nav2 覆盖；不修改运行中节点
  params convert --legacy-root <目录> --output <文件>  显式离线转换旧配置，不覆盖目标
  params plan --entry <入口>          固定入口计划；--installed 查安装态，--output 写新产物
  params explain --plan <目录>       解释固定计划；--role/--node/--parameter 定位原生参数
  params plan|explain --format text  显式人类摘要；旧默认 JSON 和 --json 保留
  params compare --plan <目录>       离线核对参数证据；匹配不等于安全放行
  params capture --plan <目录>       显式有界采集；不设置参数或解除保持
  config-check --check [--installed]  类型、范围、共享参数、几何与安装一致性
  analyze-nav <实验目录> --output <新目录> [--window 开始:结束]  只读导航时间线与空间分析
  evidence check <实验目录> [--mode navigation] [--output <新报告>]
  evidence archive <实验目录> <归档目录>   本地可恢复归档，保留原件
  evidence fetch <user@host> <远端实验目录> <归档目录>   显式连接取包，保留源端
  evidence --help                   查看独立的数据、话题、参数和版本检查
  doctor                           只读检查本机环境、来源和安装
  doctor --runtime --mode <mapping|navigation> [预检选项]
  verify --help                    查看静态、包级、mock、主链与仿真验证的覆盖范围
  verify-safety-chain --output <新目录> [--domain 216]  隔离 DDS/PTY 安全链故障注入

Odin 默认关闭；use_odin 不是启用副链的有效接线，副链需显式使用 sentry_odin_overlay。
本地完整操作流程: docs/guide/10-录包建图与导航.md
USAGE
    if [[ -n "${1:-}" ]]; then printf '\n当前命令: %s；参数见上面对应段。\n' "$1"; fi
    python3 -B "${NAV_SCRIPT_DIR}/scripts/new_sentry_trial.py" --examples
}

# ======================== 入口 ========================
source "${NAV_SCRIPT_DIR}/scripts/nav_options.sh"
# 支持既有运维函数测试/本地调用；source 本身只加载配置，不执行远程动作。
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then
    load_machine_settings
else
    nav_main "$@"
fi
