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
error_status() {
    local status="$1"
    shift
    (( status != 0 )) || status=1
    echo -e "${RED}[ERROR]${NC} $*" >&2
    exit "$status"
}

ssh_base() { ssh "${SSH_OPTIONS[@]}" "$@"; }
scp_base() { scp -O "${SSH_OPTIONS[@]}" "$@"; }

shell_quote() {
    local value="$1"
    printf "'%s'" "${value//\'/\'\\\'\'}"
}

# Emit a remote-shell expression for a path. Keep a leading `~/` expandable on the NUC,
# while quoting the rest so a workspace path containing spaces or shell metacharacters is safe.
remote_path_expr() {
    local path="$1"
    case "$path" in
        '~') printf '"$HOME"' ;;
        '~/'*)
            printf '"$HOME/"'
            shell_quote "${path:2}"
            ;;
        *) shell_quote "$path" ;;
    esac
}

# scp -O invokes the remote user's shell for the target path. Keep the shell
# expression in the single argv element; scp will pass it to that shell.
remote_scp_arg() {
    printf '%s:%s' "$NUC" "$(remote_path_expr "$1")"
}

# rsync --protect-args sends the destination as a protected protocol argument,
# so a literal `~/...` would not be expanded by a remote shell. Resolve only
# the leading `~/` through the remote HOME and pass the resulting path as data.
remote_transfer_path() {
    local path="$1" remote_home
    case "$path" in
        '~')
            remote_home="$(remote_shell 'printf %s "$HOME"')"
            [[ -n "$remote_home" ]] || error "无法读取 NUC 的 HOME"
            printf '%s' "$remote_home"
            ;;
        '~/'*)
            remote_home="$(remote_shell 'printf %s "$HOME"')"
            [[ -n "$remote_home" ]] || error "无法读取 NUC 的 HOME"
            printf '%s/%s' "$remote_home" "${path:2}"
            ;;
        *) printf '%s' "$path" ;;
    esac
}

remote_rsync_arg() {
    printf '%s:%s' "$NUC" "$(remote_transfer_path "$1")"
}

remote_shell() {
    local command="$1"
    # 通过 stdin 交给远端 bash，避免把已转义的命令再次交给本地/远端 shell 解析。
    ssh_base "${NUC}" "bash -s" <<< "$command"
}
remote_ros_shell() {
    local setup_path
    setup_path="$(remote_path_expr "$NUC_ROS_SETUP")"
    remote_shell "source ${setup_path} && $1"
}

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

normalize_mode() {
    local mode="${1:-${DEFAULT_MODE}}"
    case "$mode" in
        reality|simulation) echo "$mode" ;;
        real) echo "reality" ;;
        sim) echo "simulation" ;;
        *) error "未知模式: ${mode}（可选: reality / simulation）" ;;
    esac
}

validate_world_name() {
    local world="$1"
    [[ "$world" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]] || \
        error "地图名只能包含字母、数字、下划线和短横线，且不能以符号开头: ${world}"
}

validate_transaction_id() {
    local transaction_id="$1"
    [[ "$transaction_id" =~ ^[A-Za-z0-9][A-Za-z0-9_-]*$ ]] || \
        error "地图事务 ID 只能包含字母、数字、下划线和短横线，且不能以符号开头: ${transaction_id}"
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
        if [[ -e "$f" || -L "$f" ]]; then
            [[ -f "$f" && ! -L "$f" ]] || error "已有地图资产必须是普通文件: ${f}"
            has_existing=true
            break
        fi
    done
    if $has_existing; then
        local ts; ts=$(date +%Y%m%d_%H%M%S)
        local bak="${archive_dir}/${world}_${ts}_${BASHPID}"
        mkdir -p "$bak" || return $?
        for f in "${LAPTOP_WS}/${map_dir}/${world}".{yaml,pgm}; do
            if [[ -e "$f" || -L "$f" ]]; then
                cp -- "$f" "$bak/" || return $?
            fi
        done
        if [[ -e "${LAPTOP_WS}/${pcd_dir}/${world}.pcd" || -L "${LAPTOP_WS}/${pcd_dir}/${world}.pcd" ]]; then
            cp -- "${LAPTOP_WS}/${pcd_dir}/${world}.pcd" "$bak/" || return $?
        fi
        info "已备份旧地图到 ${map_dir}/archive/${world}_${ts}_${BASHPID}/"
    fi
}

# Replace the two local navigation assets as a recoverable transaction. A pair
# of independent cp/mv calls can otherwise leave a new YAML beside an old PGM
# when the second operation or the post-write validation fails.
commit_local_map_pair() (
    local staging_dir="$1" target_dir="$2" world="$3"
    local stage_yaml="${staging_dir}/${world}.yaml"
    local stage_pgm="${staging_dir}/${world}.pgm"
    local target_yaml="${target_dir}/${world}.yaml"
    local target_pgm="${target_dir}/${world}.pgm"
    local backup_dir="${target_dir}/.map_commit_${world}_${BASHPID}"
    local backup_yaml="${backup_dir}/${world}.yaml"
    local backup_pgm="${backup_dir}/${world}.pgm"
    local yaml_backed_up=0 pgm_backed_up=0 yaml_installed=0 pgm_installed=0
    local backup_created=0 commit_complete=0 rollback_ok=1

    rollback() {
        local status=$?
        trap - EXIT
        trap ':' INT TERM HUP QUIT
        if (( ! commit_complete )); then
            if (( yaml_installed )); then
                if ! rm -f -- "$target_yaml"; then
                    warn "回滚时无法删除新 YAML: ${target_yaml}"
                    rollback_ok=0
                fi
            fi
            if (( pgm_installed )); then
                if ! rm -f -- "$target_pgm"; then
                    warn "回滚时无法删除新 PGM: ${target_pgm}"
                    rollback_ok=0
                fi
            fi
            if (( yaml_backed_up )); then
                if ! mv -- "$backup_yaml" "$target_yaml"; then
                    warn "回滚时无法恢复旧 YAML: ${target_yaml}"
                    rollback_ok=0
                fi
            fi
            if (( pgm_backed_up )); then
                if ! mv -- "$backup_pgm" "$target_pgm"; then
                    warn "回滚时无法恢复旧 PGM: ${target_pgm}"
                    rollback_ok=0
                fi
            fi
        fi
        rm -rf -- "$staging_dir" || warn "回滚清理本地地图 staging 目录失败"
        if (( backup_created )); then
            if (( rollback_ok )); then
                rm -rf -- "$backup_dir" || warn "回滚清理本地地图备份目录失败"
            else
                warn "回滚不完整，保留本地地图备份目录: ${backup_dir}"
            fi
        fi
        exit "$status"
    }
    trap rollback EXIT
    install_transaction_signal_traps

    validate_map_pair "$stage_yaml" "${world}.pgm"
    [[ -d "$staging_dir" && ! -L "$staging_dir" ]] || error "地图 staging 目录无效: ${staging_dir}"
    [[ -d "$target_dir" && ! -L "$target_dir" ]] || error "地图目标目录无效: ${target_dir}"
    for asset in "$stage_yaml" "$stage_pgm"; do
        [[ -f "$asset" && ! -L "$asset" ]] || error "地图 staging 资产必须是普通文件: ${asset}"
    done
    for asset in "$target_yaml" "$target_pgm"; do
        [[ ! -L "$asset" ]] || error "地图目标资产不能是符号链接: ${asset}"
        if [[ -e "$asset" ]]; then
            [[ -f "$asset" ]] || error "地图目标资产必须是普通文件: ${asset}"
        fi
    done
    if mkdir -- "$backup_dir"; then
        backup_created=1
    else
        local status=$?
        exit "$status"
    fi
    if [[ -e "$target_yaml" || -L "$target_yaml" ]]; then
        if mv -- "$target_yaml" "$backup_yaml"; then
            yaml_backed_up=1
        else
            local status=$?
            exit "$status"
        fi
    fi
    if [[ -e "$target_pgm" || -L "$target_pgm" ]]; then
        if mv -- "$target_pgm" "$backup_pgm"; then
            pgm_backed_up=1
        else
            local status=$?
            exit "$status"
        fi
    fi
    if mv -- "$stage_yaml" "$target_yaml"; then
        yaml_installed=1
    else
        local status=$?
        exit "$status"
    fi
    if mv -- "$stage_pgm" "$target_pgm"; then
        pgm_installed=1
    else
        local status=$?
        exit "$status"
    fi
    validate_map_pair "$target_yaml" "${world}.pgm"

    # The pair is valid; a cleanup failure must not remove the new pair after the
    # old backup may already be partially deleted. Leave a warning and keep the
    # committed pair intact for the caller's post-check.
    commit_complete=1
    if ! rm -rf -- "$backup_dir" "$staging_dir"; then
        warn "地图已提交，但临时目录清理失败: ${backup_dir}"
    fi
    trap - EXIT
)

fix_yaml_image_path() {
    local yaml_file="$1" image_name="$2"
    [[ -f "$yaml_file" && ! -L "$yaml_file" ]] || return 0
    sed -i "s|^image:.*|image: ${image_name}|" "$yaml_file" || return $?
    info "已修正 $(realpath --relative-to="${LAPTOP_WS}" "$yaml_file") image 路径为相对"
}

# 本地和远端共用内容校验程序，通过 stdin 传递，不依赖远端脚本版本。
map_content_validator_source() {
    cat <<'PY_MAP_CONTENT'
import math
import pathlib
import sys
import yaml

def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(name + " 必须是有限数")
    return float(value)

def validate_pgm(path):
    data = path.read_bytes()
    pos = 0
    whitespace = b" \t\r\n\v\f"
    def token(optional=False):
        nonlocal pos
        while pos < len(data):
            if data[pos] in whitespace:
                pos += 1
            elif data[pos] == 35:
                end = data.find(b"\n", pos)
                pos = len(data) if end < 0 else end + 1
            else:
                break
        if pos == len(data):
            if optional:
                return None
            raise ValueError("PGM 头部或像素内容不完整")
        start = pos
        while pos < len(data) and data[pos] not in whitespace and data[pos] != 35:
            pos += 1
        return data[start:pos]
    magic = token()
    if magic not in (b"P2", b"P5"):
        raise ValueError("地图图像必须是有效 P2/P5 PGM")
    width, height, maximum = int(token()), int(token()), int(token())
    if width <= 0 or height <= 0 or not 1 <= maximum <= 65535:
        raise ValueError("PGM 尺寸或灰度范围无效")
    count = width * height
    if magic == b"P5":
        if pos >= len(data) or data[pos] not in whitespace:
            raise ValueError("PGM 二进制头缺少分隔符")
        # CRLF 是一个头部分隔符，不能继续跳过可能为白空格值的真实像素。
        pos += 2 if data[pos:pos+2] == b"\r\n" else 1
        pixels = memoryview(data)[pos:]
        size = 1 if maximum < 256 else 2
        if len(pixels) != count * size:
            raise ValueError("PGM 像素字节数与尺寸不匹配")
        if size == 1 and maximum < 255 and max(pixels) > maximum:
            raise ValueError("PGM 像素超出灰度范围")
        if size == 2 and maximum < 65535:
            if any(int.from_bytes(pixels[i:i+2], "big") > maximum for i in range(0, len(pixels), 2)):
                raise ValueError("PGM 像素超出灰度范围")
    else:
        if count > len(data):
            raise ValueError("PGM 像素内容不足")
        for _ in range(count):
            value = int(token())
            if not 0 <= value <= maximum:
                raise ValueError("PGM 像素超出灰度范围")
        if token(optional=True) is not None:
            raise ValueError("PGM 包含多余像素")
    return width, height

try:
    yaml_path = pathlib.Path(sys.argv[1])
    config = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    if not isinstance(config, dict):
        raise ValueError("地图 YAML 必须是字段映射")
    if number(config["resolution"], "resolution") <= 0:
        raise ValueError("resolution 必须大于零")
    origin = config["origin"]
    if not isinstance(origin, list) or len(origin) != 3:
        raise ValueError("origin 必须包含三个有限数")
    for value in origin:
        number(value, "origin")
    free = number(config["free_thresh"], "free_thresh")
    occupied = number(config["occupied_thresh"], "occupied_thresh")
    if not 0 <= free < occupied <= 1:
        raise ValueError("阈值必须满足 0 <= free_thresh < occupied_thresh <= 1")
    if type(config["negate"]) is not int or config["negate"] not in (0, 1):
        raise ValueError("negate 必须是整数 0 或 1")
    if config.get("mode", "trinary") not in ("trinary", "scale", "raw"):
        raise ValueError("未知地图 mode")
    image = config["image"]
    if not isinstance(image, str) or not image.strip():
        raise ValueError("image 必须是非空字符串")
    path = pathlib.Path(image.strip())
    if not path.is_absolute():
        path = yaml_path.parent / path
    if yaml_path.is_symlink() or path.is_symlink() or not path.is_file():
        raise ValueError("地图 YAML/图像必须是非符号链接普通文件")
    validate_pgm(path)
except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as error:
    print("地图内容校验失败：" + str(error), file=sys.stderr)
    raise SystemExit(1)
PY_MAP_CONTENT
}

validate_map_content() {
    local validator_source
    validator_source="$(map_content_validator_source)" || return $?
    python3 - "$1" <<< "$validator_source"
}

validate_remote_map_content() {
    local yaml_expr validator_source
    yaml_expr="$(remote_path_expr "$1")"
    validator_source="$(map_content_validator_source)" || return $?
    remote_shell "python3 - ${yaml_expr} <<'PY_MAP_VALIDATION'
${validator_source}
PY_MAP_VALIDATION"
}

validate_map_pair() {
    local yaml_file="$1" expected_image="$2"
    [[ -f "$yaml_file" && ! -L "$yaml_file" ]] || error "地图 YAML 不存在或不是普通文件: ${yaml_file}"
    [[ -f "${yaml_file%/*}/${expected_image}" && ! -L "${yaml_file%/*}/${expected_image}" && -s "${yaml_file%/*}/${expected_image}" ]] || \
        error "地图图像不存在、为空或不是普通文件: ${yaml_file%/*}/${expected_image}"

    if ! python3 - "$yaml_file" "$expected_image" <<'PY'
import pathlib
import sys

try:
    import yaml
except ImportError:
    print("缺少 PyYAML；请安装 python3-yaml 后再执行地图部署", file=sys.stderr)
    raise SystemExit(2)

yaml_input = pathlib.Path(sys.argv[1])
if yaml_input.is_symlink():
    print(f"地图 YAML 不能是符号链接: {yaml_input}", file=sys.stderr)
    raise SystemExit(1)
yaml_path = yaml_input.resolve()
expected_name = sys.argv[2]
try:
    with yaml_path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
except (OSError, yaml.YAMLError) as exc:
    print(f"地图 YAML 无法读取或解析: {yaml_path}: {exc}", file=sys.stderr)
    raise SystemExit(1)

if not isinstance(config, dict) or not isinstance(config.get("image"), str):
    print(f"地图 YAML 缺少字符串 image 字段: {yaml_path}", file=sys.stderr)
    raise SystemExit(1)

image_name = config["image"].strip()
if not image_name:
    print(f"地图 YAML 的 image 字段为空: {yaml_path}", file=sys.stderr)
    raise SystemExit(1)
image_path = pathlib.Path(image_name)
if not image_path.is_absolute():
    image_path = yaml_path.parent / image_path
if not image_path.is_file() or image_path.is_symlink():
    print(f"地图 YAML 引用的图像不存在或不是普通文件: {image_path}", file=sys.stderr)
    raise SystemExit(1)
expected_path = (yaml_path.parent / expected_name).resolve()
if image_path.resolve() != expected_path:
    print(
        f"地图 YAML 的 image 未指向同一 stem 图像: {image_name} != {expected_name}",
        file=sys.stderr,
    )
    raise SystemExit(1)
PY
    then
        error "地图配对校验失败: ${yaml_file}"
    fi
    validate_map_content "$yaml_file" || error "地图内容不可用: ${yaml_file}"
}

validate_remote_map_pair() {
    local remote_dir="$1" world="$2"
    validate_world_name "$world"
    local remote_yaml="${remote_dir}/${world}.yaml"
    local remote_pgm="${remote_dir}/${world}.pgm"
    local yaml_arg pgm_arg
    yaml_arg="$(remote_path_expr "$remote_yaml")"
    pgm_arg="$(remote_path_expr "$remote_pgm")"

    # Parse the deployed YAML on the NUC instead of matching one exact text spelling. This catches
    # missing files, malformed YAML, empty image fields, and image paths that resolve elsewhere.
    remote_shell "python3 - ${yaml_arg} ${pgm_arg} <<'PY'
import pathlib
import sys

try:
    import yaml
except ImportError:
    print('缺少 PyYAML；请在 NUC 安装 python3-yaml', file=sys.stderr)
    raise SystemExit(2)

yaml_input = pathlib.Path(sys.argv[1])
pgm_input = pathlib.Path(sys.argv[2])
if yaml_input.is_symlink() or pgm_input.is_symlink():
    print(f'远端地图 YAML/PGM 不能是符号链接: {yaml_input} / {pgm_input}', file=sys.stderr)
    raise SystemExit(1)
yaml_path = yaml_input.resolve()
pgm_path = pgm_input.resolve()
if not yaml_path.is_file() or not pgm_path.is_file() or pgm_path.stat().st_size == 0:
    print(f'远端地图文件不完整或 PGM 为空: {yaml_path} / {pgm_path}', file=sys.stderr)
    raise SystemExit(1)
try:
    with yaml_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
except (OSError, yaml.YAMLError) as exc:
    print(f'远端地图 YAML 无法读取或解析: {yaml_path}: {exc}', file=sys.stderr)
    raise SystemExit(1)

if not isinstance(config, dict) or not isinstance(config.get('image'), str):
    print(f'远端地图 YAML 缺少字符串 image 字段: {yaml_path}', file=sys.stderr)
    raise SystemExit(1)
image_name = config['image'].strip()
if not image_name:
    print(f'远端地图 YAML 的 image 字段为空: {yaml_path}', file=sys.stderr)
    raise SystemExit(1)
image_path = pathlib.Path(image_name)
if not image_path.is_absolute():
    image_path = yaml_path.parent / image_path
if not image_path.is_file() or image_path.is_symlink():
    print(f'远端地图 YAML 引用的图像不存在或不是普通文件: {image_path}', file=sys.stderr)
    raise SystemExit(1)
if image_path.resolve() != pgm_path:
    print(
        f'远端地图 YAML 的 image 未指向部署的 PGM: {image_name} != {pgm_path.name}',
        file=sys.stderr,
    )
    raise SystemExit(1)
PY" || return $?
    validate_remote_map_content "$remote_yaml"
}

# Commit a validated YAML/PGM pair while retaining the previous pair until the
# new pair has been installed and parsed successfully on the NUC. There is no
# single-file rename for two independent assets, so failed second moves and
# post-commit validation must explicitly restore the old pair.
commit_remote_map_pair() {
    local stage_dir="$1" target_dir="$2" world="$3" pcd_dir="${4:-}"
    local transaction_id="${5:-${MAP_TRANSACTION_ID:-$$}}"
    validate_world_name "$world"
    validate_transaction_id "$transaction_id"
    local stage_dir_expr target_dir_expr backup_dir backup_dir_expr pcd_dir_expr="''"
    stage_dir_expr="$(remote_path_expr "$stage_dir")"
    target_dir_expr="$(remote_path_expr "$target_dir")"
    backup_dir="$(remote_map_backup_path "$target_dir" "$world" "$transaction_id")"
    backup_dir_expr="$(remote_path_expr "$backup_dir")"
    [[ -z "$pcd_dir" ]] || pcd_dir_expr="$(remote_path_expr "$pcd_dir")"

    remote_shell "set -euo pipefail
stage_dir=${stage_dir_expr}
target_dir=${target_dir_expr}
backup_dir=${backup_dir_expr}
pcd_dir=${pcd_dir_expr}
expected_transaction_id=${transaction_id}
stage_yaml=\"\$stage_dir/${world}.yaml\"
stage_pgm=\"\$stage_dir/${world}.pgm\"
target_yaml=\"\$target_dir/${world}.yaml\"
target_pgm=\"\$target_dir/${world}.pgm\"
backup_yaml=\"\$backup_dir/${world}.yaml\"
backup_pgm=\"\$backup_dir/${world}.pgm\"
backup_manifest=\"\$backup_dir/manifest\"
pcd_stage=\"\$stage_dir/${world}.pcd\"
pcd_target=''
pcd_backup=''
pcd_requested=0
pcd_present=0
pcd_backed_up=0
pcd_installed=0
yaml_present=0
pgm_present=0
yaml_backed_up=0
pgm_backed_up=0
yaml_installed=0
pgm_installed=0
backup_created=0
commit_complete=0
rollback_ok=1
manifest_checked=0
manifest_rollback_ready=0
reconcile_transaction_state() {
    local line key value backup_entries entry_name
    transaction_format_seen=0
    transaction_id_seen=0
    transaction_state_seen=0
    transaction_yaml_seen=0
    transaction_pgm_seen=0
    transaction_pcd_requested_seen=0
    transaction_pcd_seen=0
    transaction_yaml_present=0
    transaction_pgm_present=0
    transaction_pcd_requested=0
    transaction_pcd_present=0
    transaction_manifest_id=''
    transaction_manifest_state=''
    [[ -d \"\$backup_dir\" && ! -L \"\$backup_dir\" ]] || return 1
    [[ -f \"\$backup_manifest\" && ! -L \"\$backup_manifest\" ]] || return 1
    while IFS= read -r line || [[ -n \"\$line\" ]]; do
        key=\${line%%=*}
        value=\${line#*=}
        case \"\$key=\$value\" in
            format=1)
                (( transaction_format_seen )) && return 1
                transaction_format_seen=1
                ;;
            transaction_id=*)
                (( transaction_id_seen )) && return 1
                transaction_id_seen=1
                transaction_manifest_id=\$value
                ;;
            state=prepared|state=committed)
                (( transaction_state_seen )) && return 1
                transaction_state_seen=1
                transaction_manifest_state=\$value
                ;;
            yaml_present=0|yaml_present=1)
                (( transaction_yaml_seen )) && return 1
                transaction_yaml_seen=1
                transaction_yaml_present=\$value
                ;;
            pgm_present=0|pgm_present=1)
                (( transaction_pgm_seen )) && return 1
                transaction_pgm_seen=1
                transaction_pgm_present=\$value
                ;;
            pcd_requested=0|pcd_requested=1)
                (( transaction_pcd_requested_seen )) && return 1
                transaction_pcd_requested_seen=1
                transaction_pcd_requested=\$value
                ;;
            pcd_present=0|pcd_present=1)
                (( transaction_pcd_seen )) && return 1
                transaction_pcd_seen=1
                transaction_pcd_present=\$value
                ;;
            *)
                return 1
                ;;
        esac
    done < \"\$backup_manifest\"
    (( transaction_format_seen && transaction_id_seen && transaction_state_seen &&
       transaction_yaml_seen && transaction_pgm_seen &&
       transaction_pcd_requested_seen && transaction_pcd_seen )) || return 1
    [[ \"\$transaction_manifest_id\" == \"\$expected_transaction_id\" ]] || return 1
    (( ! transaction_pcd_present || transaction_pcd_requested )) || return 1
    if [[ -n \"\$pcd_dir\" ]]; then
        (( transaction_pcd_requested )) || return 1
    else
        (( ! transaction_pcd_requested )) || return 1
    fi
    if ! find \"\$backup_dir\" -mindepth 1 -maxdepth 1 -printf '%f\\0' |
        while IFS= read -r -d '' entry_name; do
            case \"\$entry_name\" in
                manifest|${world}.yaml|${world}.pgm) ;;
                ${world}.pcd)
                    (( transaction_pcd_requested )) || return 1
                    ;;
                *)
                    return 1
                    ;;
            esac
        done
    then
        return 1
    fi
    for asset in "\$target_yaml" "\$target_pgm"; do
        if [[ -e "\$asset" || -L "\$asset" ]]; then
            [[ -f "\$asset" && ! -L "\$asset" ]] || return 1
        fi
    done
    if (( transaction_pcd_requested )) &&
       [[ -e "\$pcd_target" || -L "\$pcd_target" ]]; then
        [[ -f "\$pcd_target" && ! -L "\$pcd_target" ]] || return 1
    fi
    if [[ \"\$transaction_manifest_state\" == committed ]]; then
        commit_complete=1
        return 0
    fi
    yaml_backed_up=0
    pgm_backed_up=0
    pcd_backed_up=0
    if (( transaction_yaml_present )); then
        if [[ -f \"\$backup_yaml\" && ! -L \"\$backup_yaml\" ]]; then
            yaml_backed_up=1
        elif [[ -e \"\$backup_yaml\" || -L \"\$backup_yaml\" ]]; then
            return 1
        elif [[ ! -e \"\$target_yaml\" && ! -L \"\$target_yaml\" ]]; then
            return 1
        fi
    elif [[ -e \"\$backup_yaml\" || -L \"\$backup_yaml\" ]]; then
        return 1
    fi
    if (( transaction_pgm_present )); then
        if [[ -f \"\$backup_pgm\" && ! -L \"\$backup_pgm\" ]]; then
            pgm_backed_up=1
        elif [[ -e \"\$backup_pgm\" || -L \"\$backup_pgm\" ]]; then
            return 1
        elif [[ ! -e \"\$target_pgm\" && ! -L \"\$target_pgm\" ]]; then
            return 1
        fi
    elif [[ -e \"\$backup_pgm\" || -L \"\$backup_pgm\" ]]; then
        return 1
    fi
    if (( transaction_pcd_requested )); then
        if (( transaction_pcd_present )); then
            if [[ -f \"\$pcd_backup\" && ! -L \"\$pcd_backup\" ]]; then
                pcd_backed_up=1
            elif [[ -e \"\$pcd_backup\" || -L \"\$pcd_backup\" ]]; then
                return 1
            elif [[ ! -e \"\$pcd_target\" && ! -L \"\$pcd_target\" ]]; then
                return 1
            fi
        elif [[ -e \"\$pcd_backup\" || -L \"\$pcd_backup\" ]]; then
            return 1
        fi
    fi
    yaml_installed=0
    pgm_installed=0
    pcd_installed=0
    if [[ -e \"\$target_yaml\" || -L \"\$target_yaml\" ]] &&
       (( ! transaction_yaml_present || yaml_backed_up )); then
        yaml_installed=1
    fi
    if [[ -e \"\$target_pgm\" || -L \"\$target_pgm\" ]] &&
       (( ! transaction_pgm_present || pgm_backed_up )); then
        pgm_installed=1
    fi
    if (( transaction_pcd_requested )) &&
       [[ -e \"\$pcd_target\" || -L \"\$pcd_target\" ]] &&
       (( ! transaction_pcd_present || pcd_backed_up )); then
        pcd_installed=1
    fi
    return 0
}
rollback() {
    local status=\$?
    trap - EXIT
    trap ':' INT TERM HUP QUIT
    if [[ -e \"\$backup_dir\" || -L \"\$backup_dir\" ]]; then
        manifest_checked=1
        if ! reconcile_transaction_state; then
            echo \"远端地图事务 manifest 无效，保留备份目录: \$backup_dir\" >&2
            rollback_ok=0
        else
            manifest_rollback_ready=1
        fi
    fi
    if (( ! commit_complete && ( ! manifest_checked || manifest_rollback_ready) )); then
        if (( yaml_installed )); then
            if ! rm -f -- \"\$target_yaml\"; then
                echo \"回滚时无法删除新 YAML: \$target_yaml\" >&2
                rollback_ok=0
            fi
        fi
        if (( pgm_installed )); then
            if ! rm -f -- \"\$target_pgm\"; then
                echo \"回滚时无法删除新 PGM: \$target_pgm\" >&2
                rollback_ok=0
            fi
        fi
        if (( pcd_installed )); then
            if ! rm -f -- \"\$pcd_target\"; then
                echo \"回滚时无法删除新 PCD: \$pcd_target\" >&2
                rollback_ok=0
            fi
        fi
        if (( yaml_backed_up )); then
            if ! mv -- \"\$backup_yaml\" \"\$target_yaml\"; then
                echo \"回滚时无法恢复旧 YAML: \$target_yaml\" >&2
                rollback_ok=0
            fi
        fi
        if (( pgm_backed_up )); then
            if ! mv -- \"\$backup_pgm\" \"\$target_pgm\"; then
                echo \"回滚时无法恢复旧 PGM: \$target_pgm\" >&2
                rollback_ok=0
            fi
        fi
        if (( pcd_backed_up )); then
            if ! mv -- \"\$pcd_backup\" \"\$pcd_target\"; then
                echo \"回滚时无法恢复旧 PCD: \$pcd_target\" >&2
                rollback_ok=0
            fi
        fi
    fi
    if [[ -e \"\$stage_dir\" || -L \"\$stage_dir\" ]]; then
        if [[ -d \"\$stage_dir\" && ! -L \"\$stage_dir\" ]]; then
            if ! rm -rf -- \"\$stage_dir\"; then
                echo \"回滚清理远端地图 staging 目录失败\" >&2
            fi
        else
            echo \"回滚保留异常远端地图 staging 路径: \$stage_dir\" >&2
        fi
    fi
    if [[ -e \"\$backup_dir\" || -L \"\$backup_dir\" ]]; then
        if (( commit_complete )); then
            :
        elif (( rollback_ok )); then
            if [[ -d \"\$backup_dir\" && ! -L \"\$backup_dir\" ]]; then
                if ! rm -rf -- \"\$backup_dir\"; then
                    echo \"回滚清理远端地图备份目录失败\" >&2
                fi
            else
                echo \"回滚清理远端地图备份目录失败，保留异常目录: \$backup_dir\" >&2
            fi
        else
            echo \"回滚不完整，保留远端地图备份目录: \$backup_dir\" >&2
        fi
    fi
    exit \"\$status\"
}
trap rollback EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
trap 'exit 131' QUIT
check_stage_asset() {
    local asset=\"\$1\"
    [[ -d \"\$stage_dir\" && ! -L \"\$stage_dir\" ]] || {
        echo \"远端地图 staging 目录无效: \$stage_dir\" >&2
        return 1
    }
    [[ -f \"\$asset\" && ! -L \"\$asset\" ]] || {
        echo \"远端 staging 地图资产必须是普通文件: \$asset\" >&2
        return 1
    }
}
check_stage_asset \"\$stage_yaml\"
check_stage_asset \"\$stage_pgm\"
[[ -d \"\$target_dir\" && ! -L \"\$target_dir\" ]] || {
    echo \"远端地图目标目录无效: \$target_dir\" >&2
    exit 1
}
for asset in \"\$target_yaml\" \"\$target_pgm\"; do
    [[ ! -L \"\$asset\" ]] || {
        echo \"地图目标资产不能是符号链接: \$asset\" >&2
        exit 1
    }
    if [[ -e \"\$asset\" ]]; then
        [[ -f \"\$asset\" ]] || {
            echo \"地图目标资产必须是普通文件: \$asset\" >&2
            exit 1
        }
    fi
done
if [[ -n \"\$pcd_dir\" ]]; then
    [[ -d \"\$pcd_dir\" && ! -L \"\$pcd_dir\" ]] || {
        echo \"远端 PCD 目标目录无效: \$pcd_dir\" >&2
        exit 1
    }
    [[ -f \"\$pcd_stage\" && ! -L \"\$pcd_stage\" && -s \"\$pcd_stage\" ]] || {
        echo \"staged PCD 为空、缺失或不是普通文件: \$pcd_stage\" >&2
        exit 1
    }
    pcd_requested=1
    pcd_target=\"\$pcd_dir/${world}.pcd\"
    pcd_backup=\"\$backup_dir/${world}.pcd\"
    [[ ! -L \"\$pcd_target\" ]] || {
        echo \"PCD 目标资产不能是符号链接: \$pcd_target\" >&2
        exit 1
    }
    if [[ -e \"\$pcd_target\" ]]; then
        [[ -f \"\$pcd_target\" ]] || {
            echo \"PCD 目标资产必须是普通文件: \$pcd_target\" >&2
            exit 1
        }
        pcd_present=1
    fi
fi
[[ -e \"\$target_yaml\" ]] && yaml_present=1
[[ -e \"\$target_pgm\" ]] && pgm_present=1
[[ ! -e \"\$backup_dir\" && ! -L \"\$backup_dir\" ]] || {
    echo \"远端地图事务备份路径已被占用，拒绝复用事务 ID: \$backup_dir\" >&2
    exit 73
}
if mkdir -- \"\$backup_dir\"; then
    backup_created=1
else
    status=\$?
    exit \"\$status\"
fi
[[ ! -e \"\$backup_manifest\" && ! -L \"\$backup_manifest\" ]] || {
    echo \"远端地图事务清单路径已被占用: \$backup_manifest\" >&2
    exit 1
}
if ! printf '%s\\n' \\
    format=1 \\
    transaction_id=${transaction_id} \\
    state=prepared \\
    yaml_present=\$yaml_present \\
    pgm_present=\$pgm_present \\
    pcd_requested=\$pcd_requested \\
    pcd_present=\$pcd_present > \"\$backup_manifest\"; then
    echo \"无法写入远端地图事务清单，保留事务现场: \$backup_manifest\" >&2
    exit 1
fi
if (( pcd_requested )); then
    [[ ! -d \"\$pcd_target\" ]] || { echo \"PCD 目标资产不能是目录: \$pcd_target\" >&2; exit 1; }
    if [[ -e \"\$pcd_target\" || -L \"\$pcd_target\" ]]; then
        if mv -- \"\$pcd_target\" \"\$pcd_backup\"; then
            pcd_backed_up=1
        else
            exit \$?
        fi
    fi
fi
if [[ -e \"\$target_yaml\" || -L \"\$target_yaml\" ]]; then
    if mv -- \"\$target_yaml\" \"\$backup_yaml\"; then
        yaml_backed_up=1
    else
        exit \$?
    fi
fi
if [[ -e \"\$target_pgm\" || -L \"\$target_pgm\" ]]; then
    if mv -- \"\$target_pgm\" \"\$backup_pgm\"; then
        pgm_backed_up=1
    else
        exit \$?
    fi
fi
check_stage_asset \"\$stage_yaml\"
if mv -- \"\$stage_yaml\" \"\$target_yaml\"; then
    yaml_installed=1
else
    exit \$?
fi
check_stage_asset \"\$stage_pgm\"
if mv -- \"\$stage_pgm\" \"\$target_pgm\"; then
    pgm_installed=1
else
    exit \$?
fi
if (( pcd_requested )); then
    check_stage_asset \"\$pcd_stage\"
    if mv -- \"\$pcd_stage\" \"\$pcd_target\"; then
        pcd_installed=1
    else
        exit \$?
    fi
    [[ -f \"\$pcd_target\" && ! -L \"\$pcd_target\" && -s \"\$pcd_target\" ]] || {
        echo \"提交后的 PCD 为空或缺失: \$pcd_target\" >&2
        exit 1
    }
fi
python3 - \"\$target_yaml\" \"\$target_pgm\" <<'PY'
import pathlib
import sys

try:
    import yaml
except ImportError:
    print('缺少 PyYAML；请在 NUC 安装 python3-yaml', file=sys.stderr)
    raise SystemExit(2)

yaml_input = pathlib.Path(sys.argv[1])
pgm_input = pathlib.Path(sys.argv[2])
if yaml_input.is_symlink() or pgm_input.is_symlink():
    print(f'提交后的地图 YAML/PGM 不能是符号链接: {yaml_input} / {pgm_input}', file=sys.stderr)
    raise SystemExit(1)
yaml_path = yaml_input.resolve()
pgm_path = pgm_input.resolve()
if not yaml_path.is_file() or not pgm_path.is_file() or pgm_path.stat().st_size == 0:
    print(f'提交后的地图文件不完整或 PGM 为空: {yaml_path} / {pgm_path}', file=sys.stderr)
    raise SystemExit(1)
try:
    with yaml_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
except (OSError, yaml.YAMLError) as exc:
    print(f'提交后的地图 YAML 无法读取或解析: {yaml_path}: {exc}', file=sys.stderr)
    raise SystemExit(1)

if not isinstance(config, dict) or not isinstance(config.get('image'), str):
    print(f'提交后的地图 YAML 缺少字符串 image 字段: {yaml_path}', file=sys.stderr)
    raise SystemExit(1)
image_name = config['image'].strip()
if not image_name:
    print(f'提交后的地图 YAML 的 image 字段为空: {yaml_path}', file=sys.stderr)
    raise SystemExit(1)
image_path = pathlib.Path(image_name)
if not image_path.is_absolute():
    image_path = yaml_path.parent / image_path
if not image_path.is_file() or image_path.is_symlink():
    print(f'提交后的远端地图 YAML 引用的图像不存在或不是普通文件: {image_path}', file=sys.stderr)
    raise SystemExit(1)
if image_path.resolve() != pgm_path:
    print(
        f'提交后的地图 YAML 未指向部署的 PGM: {image_name} != {pgm_path.name}',
        file=sys.stderr,
    )
    raise SystemExit(1)
PY
manifest_tmp=\"\$backup_dir/.manifest.tmp\"
[[ ! -e \"\$manifest_tmp\" && ! -L \"\$manifest_tmp\" ]] || {
    echo \"远端地图事务清单临时路径已被占用: \$manifest_tmp\" >&2
    exit 1
}
if ! printf '%s\\n' \\
    'format=1' \\
    \"transaction_id=${transaction_id}\" \\
    'state=committed' \\
    \"yaml_present=\$yaml_present\" \\
    \"pgm_present=\$pgm_present\" \\
    \"pcd_requested=\$pcd_requested\" \\
    \"pcd_present=\$pcd_present\" > \"\$manifest_tmp\"; then
    echo \"无法更新远端地图事务清单状态: \$backup_manifest\" >&2
    exit 1
fi
if ! mv -- \"\$manifest_tmp\" \"\$backup_manifest\"; then
    echo \"无法提交远端地图事务清单状态: \$backup_manifest\" >&2
    exit 1
fi
commit_complete=1
# Keep backup_dir until the caller has rebuilt and revalidated the installed package.
# Only the staging directory is disposable at this point.
if [[ -e \"\$stage_dir\" || -L \"\$stage_dir\" ]]; then
    if [[ -d \"\$stage_dir\" && ! -L \"\$stage_dir\" ]]; then
        if ! rm -rf -- \"\$stage_dir\"; then
            echo \"地图已提交，但远端 staging 目录清理失败: \$stage_dir\" >&2
        fi
    else
        echo \"地图已提交，但保留异常远端 staging 路径: \$stage_dir\" >&2
    fi
fi
trap - EXIT
"
}

# Keep the remote commit backup until the caller has rebuilt and revalidated the
# installed package. This closes the window where source assets are new but the
# package install still points at the old map.
remote_map_backup_path() {
    local target_dir="$1" world="$2" transaction_id="${3:-${MAP_TRANSACTION_ID:-$$}}"
    validate_world_name "$world"
    validate_transaction_id "$transaction_id"
    printf '%s/.map_commit_%s_%s' "$target_dir" "$world" "$transaction_id"
}

remote_map_backup_state() {
    local target_dir="$1" world="$2" transaction_id="${3:-${MAP_TRANSACTION_ID:-$$}}"
    REMOTE_MAP_BACKUP_STATE=unknown
    validate_world_name "$world"
    validate_transaction_id "$transaction_id"
    local backup_dir backup_expr state
    backup_dir="$(remote_map_backup_path "$target_dir" "$world" "$transaction_id")"
    backup_expr="$(remote_path_expr "$backup_dir")"
    if ! state="$(remote_shell "set -euo pipefail
backup_dir=${backup_expr}
expected_transaction_id=${transaction_id}
if [[ ! -e \"\$backup_dir\" && ! -L \"\$backup_dir\" ]]; then
    printf '%s\\n' absent
elif [[ ! -d \"\$backup_dir\" || -L \"\$backup_dir\" ]]; then
    printf '%s\\n' invalid
elif [[ ! -f \"\$backup_dir/manifest\" || -L \"\$backup_dir/manifest\" ]]; then
    printf '%s\\n' invalid
else
    format_seen=0
    transaction_seen=0
    state_seen=0
    yaml_seen=0
    pgm_seen=0
    pcd_requested_seen=0
    pcd_seen=0
    yaml_value=0
    pgm_value=0
    pcd_requested_value=0
    pcd_value=0
    transaction_value=''
    state_value=''
    while IFS= read -r line || [[ -n \"\$line\" ]]; do
        case \"\$line\" in
            format=1)
                (( format_seen )) && { printf '%s\\n' invalid; exit 0; }
                format_seen=1
                ;;
            transaction_id=*)
                (( transaction_seen )) && { printf '%s\\n' invalid; exit 0; }
                transaction_seen=1
                transaction_value=\"\${line#transaction_id=}\"
                ;;
            yaml_present=0|yaml_present=1)
                (( yaml_seen )) && { printf '%s\\n' invalid; exit 0; }
                yaml_seen=1
                yaml_value="\${line#yaml_present=}"
                ;;
            pgm_present=0|pgm_present=1)
                (( pgm_seen )) && { printf '%s\\n' invalid; exit 0; }
                pgm_seen=1
                pgm_value="\${line#pgm_present=}"
                ;;
            pcd_requested=0|pcd_requested=1)
                (( pcd_requested_seen )) && { printf '%s\\n' invalid; exit 0; }
                pcd_requested_seen=1
                pcd_requested_value="\${line#pcd_requested=}"
                ;;
            pcd_present=0|pcd_present=1)
                (( pcd_seen )) && { printf '%s\\n' invalid; exit 0; }
                pcd_seen=1
                pcd_value="\${line#pcd_present=}"
                ;;
            state=prepared|state=committed)
                (( state_seen )) && { printf '%s\\n' invalid; exit 0; }
                state_seen=1
                state_value=\"\${line#state=}\"
                ;;
            *)
                printf '%s\\n' invalid
                exit 0
                ;;
        esac
    done < \"\$backup_dir/manifest\"
    if (( format_seen && transaction_seen && state_seen && yaml_seen && pgm_seen &&
          pcd_requested_seen && pcd_seen )) &&
       [[ \"\$transaction_value\" == \"\$expected_transaction_id\" ]] &&
       (( ! pcd_value || pcd_requested_value )); then
        printf '%s\\n' \"\$state_value\"
    else
        printf '%s\\n' invalid
    fi
fi")"; then
        return 2
    fi
    case "$state" in
        prepared|committed)
            REMOTE_MAP_BACKUP_STATE="$state"
            return 0
            ;;
        absent)
            REMOTE_MAP_BACKUP_STATE=absent
            return 1
            ;;
        invalid)
            REMOTE_MAP_BACKUP_STATE=invalid
            return 3
            ;;
        *)
            REMOTE_MAP_BACKUP_STATE=unknown
            return 2
            ;;
    esac
}

ensure_remote_map_backup_absent() {
    local target_dir="$1" world="$2" transaction_id="$3" status
    if remote_map_backup_state "$target_dir" "$world" "$transaction_id"; then
        error "远端地图事务备份已存在，拒绝复用事务 ID: $(remote_map_backup_path "$target_dir" "$world" "$transaction_id")"
    else
        status=$?
        (( status == 1 )) || error "无法确认远端地图事务备份状态，拒绝提交"
    fi
}

cleanup_remote_map_backup() {
    local target_dir="$1" world="$2" transaction_id="${3:-${MAP_TRANSACTION_ID:-$$}}"
    validate_world_name "$world"
    validate_transaction_id "$transaction_id"
    local backup_dir backup_expr
    backup_dir="$(remote_map_backup_path "$target_dir" "$world" "$transaction_id")"
    backup_expr="$(remote_path_expr "$backup_dir")"
    remote_shell "set -euo pipefail
backup_dir=${backup_expr}
expected_transaction_id=${transaction_id}
backup_manifest=\"\$backup_dir/manifest\"
[[ -d \"\$backup_dir\" && ! -L \"\$backup_dir\" ]] || {
    echo \"远端地图事务备份不存在或不是目录，拒绝清理: \$backup_dir\" >&2
    exit 1
}
[[ -f \"\$backup_manifest\" && ! -L \"\$backup_manifest\" ]] || {
    echo \"远端地图事务清单不存在或不是普通文件，拒绝清理: \$backup_manifest\" >&2
    exit 1
}
manifest_format_seen=0
manifest_transaction_seen=0
manifest_state_seen=0
manifest_yaml_seen=0
manifest_pgm_seen=0
manifest_pcd_requested_seen=0
manifest_pcd_seen=0
manifest_yaml_present=0
manifest_pgm_present=0
manifest_pcd_requested=0
manifest_pcd_present=0
manifest_transaction_id=''
manifest_state=''
while IFS= read -r line || [[ -n \"\$line\" ]]; do
    case \"\$line\" in
        format=1)
            (( manifest_format_seen )) && { echo \"远端地图事务清单重复 format\" >&2; exit 1; }
            manifest_format_seen=1
            ;;
        transaction_id=*)
            (( manifest_transaction_seen )) && { echo \"远端地图事务清单重复 transaction_id\" >&2; exit 1; }
            manifest_transaction_seen=1
            manifest_transaction_id=\"\${line#transaction_id=}\"
            ;;
        state=prepared|state=committed)
            (( manifest_state_seen )) && { echo \"远端地图事务清单重复 state\" >&2; exit 1; }
            manifest_state_seen=1
            manifest_state=\"\${line#state=}\"
            ;;
        yaml_present=0)
            (( manifest_yaml_seen )) && { echo \"远端地图事务清单重复 yaml_present\" >&2; exit 1; }
            manifest_yaml_seen=1
            manifest_yaml_present=0
            ;;
        yaml_present=1)
            (( manifest_yaml_seen )) && { echo \"远端地图事务清单重复 yaml_present\" >&2; exit 1; }
            manifest_yaml_seen=1
            manifest_yaml_present=1
            ;;
        pgm_present=0)
            (( manifest_pgm_seen )) && { echo \"远端地图事务清单重复 pgm_present\" >&2; exit 1; }
            manifest_pgm_seen=1
            manifest_pgm_present=0
            ;;
        pgm_present=1)
            (( manifest_pgm_seen )) && { echo \"远端地图事务清单重复 pgm_present\" >&2; exit 1; }
            manifest_pgm_seen=1
            manifest_pgm_present=1
            ;;
        pcd_requested=0)
            (( manifest_pcd_requested_seen )) && { echo \"远端地图事务清单重复 pcd_requested\" >&2; exit 1; }
            manifest_pcd_requested_seen=1
            manifest_pcd_requested=0
            ;;
        pcd_requested=1)
            (( manifest_pcd_requested_seen )) && { echo \"远端地图事务清单重复 pcd_requested\" >&2; exit 1; }
            manifest_pcd_requested_seen=1
            manifest_pcd_requested=1
            ;;
        pcd_present=0)
            (( manifest_pcd_seen )) && { echo \"远端地图事务清单重复 pcd_present\" >&2; exit 1; }
            manifest_pcd_seen=1
            manifest_pcd_present=0
            ;;
        pcd_present=1)
            (( manifest_pcd_seen )) && { echo \"远端地图事务清单重复 pcd_present\" >&2; exit 1; }
            manifest_pcd_seen=1
            manifest_pcd_present=1
            ;;
        *)
            echo \"远端地图事务清单格式非法: \$line\" >&2
            exit 1
            ;;
    esac
done < \"\$backup_manifest\"
if (( ! manifest_format_seen || ! manifest_transaction_seen || ! manifest_state_seen ||
      ! manifest_yaml_seen || ! manifest_pgm_seen || ! manifest_pcd_requested_seen ||
      ! manifest_pcd_seen )); then
    echo \"远端地图事务清单字段不完整，拒绝清理: \$backup_manifest\" >&2
    exit 1
fi
[[ \"\$manifest_transaction_id\" == \"\$expected_transaction_id\" ]] || {
    echo \"远端地图事务 ID 不匹配，拒绝清理: \$backup_manifest\" >&2
    exit 1
}
[[ \"\$manifest_state\" == committed ]] || {
    echo \"远端地图事务尚未进入 committed 状态，拒绝清理: \$backup_manifest\" >&2
    exit 1
}
(( ! manifest_pcd_present || manifest_pcd_requested )) || {
    echo \"远端地图事务清单的 PCD 状态不一致，拒绝清理: \$backup_manifest\" >&2
    exit 1
}
check_backup_asset() {
    local asset=\"\$1\" present=\"\$2\" label=\"\$3\"
    if (( present )); then
        [[ -f \"\$asset\" && ! -L \"\$asset\" ]] || {
            echo \"远端旧 \$label 备份缺失或不是普通文件: \$asset\" >&2
            return 1
        }
    else
        [[ ! -e \"\$asset\" && ! -L \"\$asset\" ]] || {
            echo \"无旧 \$label 的事务却存在异常备份: \$asset\" >&2
            return 1
        }
    fi
}
check_backup_asset \"\$backup_dir/${world}.yaml\" \"\$manifest_yaml_present\" YAML
check_backup_asset \"\$backup_dir/${world}.pgm\" \"\$manifest_pgm_present\" PGM
if (( manifest_pcd_requested )); then
    check_backup_asset \"\$backup_dir/${world}.pcd\" \"\$manifest_pcd_present\" PCD
else
    [[ ! -e \"\$backup_dir/${world}.pcd\" && ! -L \"\$backup_dir/${world}.pcd\" ]] || {
        echo \"未请求 PCD 的事务却存在 PCD 备份\" >&2
        exit 1
    }
fi
backup_entries=''
if ! find \"\$backup_dir\" -mindepth 1 -maxdepth 1 -printf '%f\\0' |
    while IFS= read -r -d '' name; do
        case \"\$name\" in
            manifest|${world}.yaml|${world}.pgm|${world}.pcd) ;;
            *)
                echo \"远端地图事务备份含未知文件，拒绝清理: \$backup_dir/\$name\" >&2
                exit 1
                ;;
        esac
    done
then
    echo \"无法安全枚举远端地图事务备份目录，拒绝清理: \$backup_dir\" >&2
    exit 1
fi
rm -rf -- \"\$backup_dir\"
"
}

validate_remote_pcd() {
    local remote_dir="$1" world="$2"
    validate_world_name "$world"
    local pcd_expr
    pcd_expr="$(remote_path_expr "${remote_dir}/${world}.pcd")"
    remote_shell "test -f ${pcd_expr} && test ! -L ${pcd_expr} && test -s ${pcd_expr}"
}

rollback_remote_map_pair() {
    local target_dir="$1" world="$2" pcd_dir="${3:-}"
    local transaction_id="${4:-${MAP_TRANSACTION_ID:-$$}}"
    validate_world_name "$world"
    validate_transaction_id "$transaction_id"
    local target_dir_expr backup_dir backup_dir_expr pcd_dir_expr="''"
    target_dir_expr="$(remote_path_expr "$target_dir")"
    backup_dir="$(remote_map_backup_path "$target_dir" "$world" "$transaction_id")"
    backup_dir_expr="$(remote_path_expr "$backup_dir")"
    [[ -z "$pcd_dir" ]] || pcd_dir_expr="$(remote_path_expr "$pcd_dir")"

    remote_shell "set -euo pipefail
 trap ':' INT TERM HUP QUIT
 target_dir=${target_dir_expr}
 backup_dir=${backup_dir_expr}
 pcd_dir=${pcd_dir_expr}
 target_yaml=\"\$target_dir/${world}.yaml\"
 target_pgm=\"\$target_dir/${world}.pgm\"
 backup_yaml=\"\$backup_dir/${world}.yaml\"
 backup_pgm=\"\$backup_dir/${world}.pgm\"
 backup_manifest=\"\$backup_dir/manifest\"
 if [[ ! -d \"\$backup_dir\" || -L \"\$backup_dir\" ]]; then
     echo \"远端地图事务备份不存在或不是目录，无法回滚: \$backup_dir\" >&2
     exit 1
 fi
 [[ -f \"\$backup_manifest\" && ! -L \"\$backup_manifest\" ]] || {
     echo \"远端地图事务清单不存在或不是普通文件，无法安全回滚: \$backup_manifest\" >&2
     exit 1
 }
 [[ -d \"\$target_dir\" && ! -L \"\$target_dir\" ]] || {
     echo \"远端地图目标目录无效，拒绝回滚: \$target_dir\" >&2
     exit 1
 }
 if [[ -n \"\$pcd_dir\" ]]; then
     [[ -d \"\$pcd_dir\" && ! -L \"\$pcd_dir\" ]] || {
         echo \"远端 PCD 目标目录无效，拒绝回滚: \$pcd_dir\" >&2
         exit 1
     }
     pcd_target=\"\$pcd_dir/${world}.pcd\"
     pcd_backup=\"\$backup_dir/${world}.pcd\"
 fi

 manifest_format_seen=0
 manifest_transaction_seen=0
 manifest_state_seen=0
 manifest_yaml_seen=0
 manifest_pgm_seen=0
 manifest_pcd_requested_seen=0
 manifest_pcd_seen=0
 manifest_yaml_present=0
 manifest_pgm_present=0
 manifest_pcd_requested=0
 manifest_pcd_present=0
 manifest_transaction_id=''
 manifest_state=''
 while IFS= read -r line || [[ -n \"\$line\" ]]; do
     case \"\$line\" in
         format=1)
             (( manifest_format_seen )) && { echo \"远端地图事务清单重复 format\" >&2; exit 1; }
             manifest_format_seen=1
             ;;
         transaction_id=*)
             (( manifest_transaction_seen )) && exit 1
             manifest_transaction_seen=1
             manifest_transaction_id=\${line#transaction_id=}
             ;;
         state=prepared|state=committed)
             (( manifest_state_seen )) && exit 1
             manifest_state_seen=1
             manifest_state=\${line#state=}
             ;;
         yaml_present=0)
             (( manifest_yaml_seen )) && { echo \"远端地图事务清单重复 yaml_present\" >&2; exit 1; }
             manifest_yaml_seen=1
             manifest_yaml_present=0
             ;;
         yaml_present=1)
             (( manifest_yaml_seen )) && { echo \"远端地图事务清单重复 yaml_present\" >&2; exit 1; }
             manifest_yaml_seen=1
             manifest_yaml_present=1
             ;;
         pgm_present=0)
             (( manifest_pgm_seen )) && { echo \"远端地图事务清单重复 pgm_present\" >&2; exit 1; }
             manifest_pgm_seen=1
             manifest_pgm_present=0
             ;;
         pgm_present=1)
             (( manifest_pgm_seen )) && { echo \"远端地图事务清单重复 pgm_present\" >&2; exit 1; }
             manifest_pgm_seen=1
             manifest_pgm_present=1
             ;;
         pcd_requested=0)
             (( manifest_pcd_requested_seen )) && { echo \"远端地图事务清单重复 pcd_requested\" >&2; exit 1; }
             manifest_pcd_requested_seen=1
             manifest_pcd_requested=0
             ;;
         pcd_requested=1)
             (( manifest_pcd_requested_seen )) && { echo \"远端地图事务清单重复 pcd_requested\" >&2; exit 1; }
             manifest_pcd_requested_seen=1
             manifest_pcd_requested=1
             ;;
         pcd_present=0)
             (( manifest_pcd_seen )) && { echo \"远端地图事务清单重复 pcd_present\" >&2; exit 1; }
             manifest_pcd_seen=1
             manifest_pcd_present=0
             ;;
         pcd_present=1)
             (( manifest_pcd_seen )) && { echo \"远端地图事务清单重复 pcd_present\" >&2; exit 1; }
             manifest_pcd_seen=1
             manifest_pcd_present=1
             ;;
         *)
             echo \"远端地图事务清单格式非法: \$line\" >&2
             exit 1
             ;;
     esac
 done < \"\$backup_manifest\"
 if (( ! manifest_format_seen || ! manifest_transaction_seen || ! manifest_state_seen ||
       ! manifest_yaml_seen || ! manifest_pgm_seen ||
       ! manifest_pcd_requested_seen || ! manifest_pcd_seen )); then
     echo \"远端地图事务清单字段不完整，拒绝回滚: \$backup_manifest\" >&2
     exit 1
 fi
 if [[ \${manifest_transaction_id} != ${transaction_id} ]]; then
     printf '%s' '远端地图事务 ID 不匹配，拒绝回滚' >&2
     exit 1
 fi
 if [[ \${manifest_state} != prepared && \${manifest_state} != committed ]]; then
     printf '%s' '远端地图事务状态非法，拒绝回滚' >&2
     exit 1
 fi
 if (( manifest_pcd_present && ! manifest_pcd_requested )); then
     printf '%s' '远端地图事务清单的 PCD 状态不一致，拒绝回滚' >&2
     exit 1
 fi
 if (( manifest_pcd_requested != (\$([[ -n \"\$pcd_dir\" ]] && echo 1 || echo 0)) )); then
     echo \"远端地图事务的 PCD 选项与当前回滚请求不一致\" >&2
     exit 1
 fi
 backup_entries=''
 if ! find \"\$backup_dir\" -mindepth 1 -maxdepth 1 -printf '%f\\0' |
     while IFS= read -r -d '' entry_name; do
         case \"\$entry_name\" in
             manifest|${world}.yaml|${world}.pgm) ;;
             ${world}.pcd)
                 (( manifest_pcd_requested )) || {
                     echo \"未请求 PCD 的事务却存在 PCD 备份\" >&2
                     exit 1
                 }
                 ;;
             *)
                 echo \"远端地图事务备份含未知文件，拒绝回滚: \$backup_dir/\$entry_name\" >&2
                 exit 1
                 ;;
         esac
     done
 then
     echo \"无法安全枚举远端地图事务备份目录，拒绝回滚: \$backup_dir\" >&2
     exit 1
 fi

 yaml_backup_ready=0
 if (( manifest_yaml_present )); then
     if [[ -f \"\$backup_yaml\" && ! -L \"\$backup_yaml\" ]]; then
         yaml_backup_ready=1
     elif [[ -e \"\$backup_yaml\" || -L \"\$backup_yaml\" ]]; then
         echo \"远端旧 YAML 备份缺失或不是普通文件: \$backup_yaml\" >&2
         exit 1
     elif [[ \"\$manifest_state\" != prepared || ! -f \"\$target_yaml\" || -L \"\$target_yaml\" ]]; then
         echo \"远端旧 YAML 备份与目标状态均不完整，拒绝回滚: \$backup_yaml\" >&2
         exit 1
     fi
 else
     [[ ! -e \"\$backup_yaml\" && ! -L \"\$backup_yaml\" ]] || {
         echo \"无旧 YAML 的事务却存在异常备份: \$backup_yaml\" >&2
         exit 1
     }
 fi
 pgm_backup_ready=0
 if (( manifest_pgm_present )); then
     if [[ -f \"\$backup_pgm\" && ! -L \"\$backup_pgm\" ]]; then
         pgm_backup_ready=1
     elif [[ -e \"\$backup_pgm\" || -L \"\$backup_pgm\" ]]; then
         echo \"远端旧 PGM 备份缺失或不是普通文件: \$backup_pgm\" >&2
         exit 1
     elif [[ \"\$manifest_state\" != prepared || ! -f \"\$target_pgm\" || -L \"\$target_pgm\" ]]; then
         echo \"远端旧 PGM 备份与目标状态均不完整，拒绝回滚: \$backup_pgm\" >&2
         exit 1
     fi
 else
     [[ ! -e \"\$backup_pgm\" && ! -L \"\$backup_pgm\" ]] || {
         echo \"无旧 PGM 的事务却存在异常备份: \$backup_pgm\" >&2
         exit 1
     }
 fi
 pcd_backup_ready=0
 if (( manifest_pcd_requested )); then
     if (( manifest_pcd_present )); then
         if [[ -f \"\$pcd_backup\" && ! -L \"\$pcd_backup\" ]]; then
             pcd_backup_ready=1
         elif [[ -e \"\$pcd_backup\" || -L \"\$pcd_backup\" ]]; then
             echo \"远端旧 PCD 备份缺失或不是普通文件: \$pcd_backup\" >&2
             exit 1
         elif [[ \"\$manifest_state\" != prepared || ! -f \"\$pcd_target\" || -L \"\$pcd_target\" ]]; then
             echo \"远端旧 PCD 备份与目标状态均不完整，拒绝回滚: \$pcd_backup\" >&2
             exit 1
         fi
     else
         [[ ! -e \"\$pcd_backup\" && ! -L \"\$pcd_backup\" ]] || {
             echo \"无旧 PCD 的事务却存在异常备份: \$pcd_backup\" >&2
             exit 1
         }
     fi
 else
     [[ ! -e \"\$backup_dir/${world}.pcd\" && ! -L \"\$backup_dir/${world}.pcd\" ]] || {
         echo \"未请求 PCD 的事务却存在 PCD 备份\" >&2
         exit 1
     }
 fi

 for asset in \"\$target_yaml\" \"\$target_pgm\"; do
     [[ ! -L \"\$asset\" ]] || {
         echo \"地图目标资产不能是符号链接，拒绝回滚: \$asset\" >&2
         exit 1
     }
     if [[ -e \"\$asset\" ]]; then
         [[ -f \"\$asset\" ]] || {
             echo \"地图目标资产必须是普通文件，拒绝回滚: \$asset\" >&2
             exit 1
         }
     fi
 done
 if [[ -n \"\$pcd_dir\" ]]; then
     [[ ! -L \"\$pcd_target\" ]] || {
         echo \"PCD 目标资产不能是符号链接，拒绝回滚: \$pcd_target\" >&2
         exit 1
     }
     if [[ -e \"\$pcd_target\" ]]; then
         [[ -f \"\$pcd_target\" ]] || {
             echo \"PCD 目标资产必须是普通文件，拒绝回滚: \$pcd_target\" >&2
             exit 1
         }
     fi
 fi

 rollback_ok=1
 if (( manifest_yaml_present && yaml_backup_ready )); then
     if ! rm -f -- \"\$target_yaml\"; then
         echo \"回滚时无法删除新 YAML: \$target_yaml\" >&2
         rollback_ok=0
     fi
     if ! mv -- \"\$backup_yaml\" \"\$target_yaml\"; then
         echo \"回滚时无法恢复旧 YAML: \$target_yaml\" >&2
         rollback_ok=0
     fi
 elif (( ! manifest_yaml_present )); then
     if ! rm -f -- \"\$target_yaml\"; then
         echo \"回滚时无法删除新 YAML: \$target_yaml\" >&2
         rollback_ok=0
     fi
 fi
 if (( manifest_pgm_present && pgm_backup_ready )); then
     if ! rm -f -- \"\$target_pgm\"; then
         echo \"回滚时无法删除新 PGM: \$target_pgm\" >&2
         rollback_ok=0
     fi
     if ! mv -- \"\$backup_pgm\" \"\$target_pgm\"; then
         echo \"回滚时无法恢复旧 PGM: \$target_pgm\" >&2
         rollback_ok=0
     fi
 elif (( ! manifest_pgm_present )); then
     if ! rm -f -- \"\$target_pgm\"; then
         echo \"回滚时无法删除新 PGM: \$target_pgm\" >&2
         rollback_ok=0
     fi
 fi
 if (( manifest_pcd_requested )); then
     if (( manifest_pcd_present && pcd_backup_ready )); then
         if ! rm -f -- \"\$pcd_target\"; then
             echo \"回滚时无法删除新 PCD: \$pcd_target\" >&2
             rollback_ok=0
         fi
         if ! mv -- \"\$pcd_backup\" \"\$pcd_target\"; then
             echo \"回滚时无法恢复旧 PCD: \$pcd_target\" >&2
             rollback_ok=0
         fi
     elif (( ! manifest_pcd_present )); then
         if ! rm -f -- \"\$pcd_target\"; then
             echo \"回滚时无法删除新 PCD: \$pcd_target\" >&2
             rollback_ok=0
         fi
     fi
 fi
 if (( manifest_yaml_present )); then
     [[ -f \"\$target_yaml\" && ! -L \"\$target_yaml\" ]] || {
         echo \"回滚后旧 YAML 仍缺失或类型异常: \$target_yaml\" >&2
         rollback_ok=0
     }
 else
     [[ ! -e \"\$target_yaml\" && ! -L \"\$target_yaml\" ]] || {
         echo \"回滚后意外留下 YAML: \$target_yaml\" >&2
         rollback_ok=0
     }
 fi
 if (( manifest_pgm_present )); then
     [[ -f \"\$target_pgm\" && ! -L \"\$target_pgm\" ]] || {
         echo \"回滚后旧 PGM 仍缺失或类型异常: \$target_pgm\" >&2
         rollback_ok=0
     }
 else
     [[ ! -e \"\$target_pgm\" && ! -L \"\$target_pgm\" ]] || {
         echo \"回滚后意外留下 PGM: \$target_pgm\" >&2
         rollback_ok=0
     }
 fi
 if (( manifest_pcd_requested )); then
     if (( manifest_pcd_present )); then
         [[ -f \"\$pcd_target\" && ! -L \"\$pcd_target\" ]] || {
             echo \"回滚后旧 PCD 仍缺失或类型异常: \$pcd_target\" >&2
             rollback_ok=0
         }
     else
         [[ ! -e \"\$pcd_target\" && ! -L \"\$pcd_target\" ]] || {
             echo \"回滚后意外留下 PCD: \$pcd_target\" >&2
             rollback_ok=0
         }
     fi
 fi
 if (( ! rollback_ok )); then
     echo \"远端地图回滚未完成，保留备份目录: \$backup_dir\" >&2
     exit 1
 fi
 if [[ -d \"\$backup_dir\" && ! -L \"\$backup_dir\" ]]; then
     if ! rm -rf -- \"\$backup_dir\"; then
         echo \"回滚成功但清理远端地图备份目录失败: \$backup_dir\" >&2
         exit 1
     fi
 else
     echo \"回滚成功但备份目录类型异常，保留现场: \$backup_dir\" >&2
     exit 1
 fi
"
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
    python3 "${LAPTOP_WS}/scripts/check_source_lock.py" --workspace "${LAPTOP_WS}" \
        || error "来源锁核验失败，停止同步"
    write_upstream_provenance
    local remote_ws remote_sync_target
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_shell "mkdir -p ${remote_ws}"
    remote_sync_target="$(remote_rsync_arg "$NUC_WS")"
    rsync -avz --protect-args --delete --copy-unsafe-links \
        --exclude='build/' --exclude='install/' --exclude='log/' \
        --exclude='.git/' --exclude='/outputs/' --exclude='/docs/' \
        --exclude="/${REALITY_MAP_DIR}/" --exclude="/${REALITY_PCD_DIR}/" \
        --include='src/***' --include='scripts/***' \
        --include='nav.sh' --include='README.md' --include='MANIFEST.md' \
        --include='SOURCE_LOCK.json' \
        --include='.gitignore' --exclude='*' \
        "${LAPTOP_WS}/" "$remote_sync_target/"
    # 快照随代码上机，便于现场直接核对本次构建的真实来源。
    if [[ -f "${LAPTOP_WS}/tmp/deploy_provenance.txt" ]]; then
        scp_base "${LAPTOP_WS}/tmp/deploy_provenance.txt" "$(remote_scp_arg "${NUC_WS}/deploy_provenance.txt")" \
            >/dev/null 2>&1 && info "来源快照已同步到 ${NUC_WS}/deploy_provenance.txt" \
            || warn "来源快照同步失败（不影响代码同步）"
    fi
    info "同步完成。如改了 C++，远程编译: ./nav.sh build"
}

cmd_build() {
    info "在 NUC 上远程编译 ITL_SentryNav..."
    info "small_gicp FetchContent 走本地副本: ${NUC_SMALL_GICP_DIR}"
    local remote_ws remote_small_gicp
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_small_gicp="$(remote_path_expr "$NUC_SMALL_GICP_DIR")"
    remote_ros_shell "cd ${remote_ws} && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DFETCHCONTENT_SOURCE_DIR_SMALL_GICP=${remote_small_gicp}"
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
    validate_world_name "$world"

    local ts; ts=$(date +%Y%m%d_%H%M%S)
    local snapshot_dir="${LAPTOP_WS}/${SLAM_OUTPUT_DIR}/${world}_${ts}"
    mkdir -p "$snapshot_dir"

    info "从 NUC 拉取建图快照到 ${SLAM_OUTPUT_DIR}/${world}_${ts}/"
    check_ssh_connection || error "无法连接 NUC，未拉取地图"

    local yaml_ok=0 pgm_ok=0
    scp_base "$(remote_scp_arg "~/${world}.yaml")" "${snapshot_dir}/${world}.yaml" 2>/dev/null \
        && yaml_ok=1 && info "YAML → ${snapshot_dir}/${world}.yaml" \
        || warn "${world}.yaml 未找到（默认在 NUC ~ 下）"
    scp_base "$(remote_scp_arg "~/${world}.pgm")" "${snapshot_dir}/${world}.pgm" 2>/dev/null \
        && pgm_ok=1 && info "PGM → ${snapshot_dir}/${world}.pgm" \
        || warn "${world}.pgm 未找到"

    [[ $yaml_ok -eq 1 ]] && fix_yaml_image_path "${snapshot_dir}/${world}.yaml" "${world}.pgm"

    if [[ $yaml_ok -eq 1 && $pgm_ok -eq 1 ]]; then
        validate_map_pair "${snapshot_dir}/${world}.yaml" "${world}.pgm"
        info "二维地图快照完整。查看：eog ${snapshot_dir}/${world}.pgm"
    else
        error "快照不完整。请确认 NUC 上 map_saver_cli --free 0.196 -f ~/${world} 是否运行过"
    fi
}

cmd_export_map() (
    local world="${1:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh export-map <场地名> [reality|simulation]"
    validate_world_name "$world"

    info "从 NUC 导出建图到导航输入: ${world}"
    check_ssh_connection || error "无法连接 NUC，未导出地图"

    # 下载先进入独立 staging 目录。只有两份文件都存在且 YAML image 配对通过，才触碰导航输入；
    # 否则目标目录里残留的旧 YAML/PGM 不会被误认为本次导出的新快照。
    mkdir -p "${LAPTOP_WS}/tmp" || error "无法创建本地地图 staging 根目录"
    local staging_dir
    staging_dir="$(mktemp -d "${LAPTOP_WS}/tmp/map_export.XXXXXX")" \
        || error "无法创建本地地图 staging 目录"
    trap 'rm -rf -- "$staging_dir"' EXIT
    install_transaction_signal_traps
    local staged_yaml="${staging_dir}/${world}.yaml"
    local staged_pgm="${staging_dir}/${world}.pgm"

    scp_base "$(remote_scp_arg "~/${world}.yaml")" "$staged_yaml" \
        || warn "${world}.yaml 未找到"
    scp_base "$(remote_scp_arg "~/${world}.pgm")" "$staged_pgm" \
        || warn "${world}.pgm 未找到"

    fix_yaml_image_path "$staged_yaml" "${world}.pgm" \
        || error "无法修正导出地图 YAML"
    validate_map_pair "$staged_yaml" "${world}.pgm"

    mkdir -p "${LAPTOP_WS}/${MAP_DIR}" "${LAPTOP_WS}/${PCD_DIR}" \
        || error "无法创建本地地图目录"
    backup_existing_assets "$world" "$MAP_DIR" "$PCD_DIR" \
        || error "无法备份现有地图，未替换导航输入"
    if commit_local_map_pair "$staging_dir" "${LAPTOP_WS}/${MAP_DIR}" "$world"; then
        :
    else
        local commit_status=$?
        error_status "$commit_status" "本地地图提交失败，旧 YAML/PGM 已尝试恢复"
    fi

    info "地图已通过校验并写入 ${MAP_DIR}/${world}.{yaml,pgm}"
    info "下一步: ./nav.sh deploy-map ${world}"
)

cmd_deploy_map() (
    local world="${1:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh deploy-map <场地名> [reality|simulation]"
    validate_world_name "$world"

    local yaml="${LAPTOP_WS}/${MAP_DIR}/${world}.yaml"
    local pgm="${LAPTOP_WS}/${MAP_DIR}/${world}.pgm"
    local missing=0
    for f in "$yaml" "$pgm"; do [[ -f "$f" ]] || { warn "缺少 $f"; missing=1; }; done
    [[ $missing -eq 1 ]] && error "文件不完整，先 export-map"
    validate_map_pair "$yaml" "${world}.pgm"

    # Do not normalize the checked-in/source YAML in place. A remote transfer or
    # commit failure must leave the caller's local pair byte-for-byte unchanged.
    mkdir -p "${LAPTOP_WS}/tmp" || error "无法创建本地地图 staging 根目录"
    local local_stage
    local_stage="$(mktemp -d "${LAPTOP_WS}/tmp/map_deploy.XXXXXX")" \
        || error "无法创建本地地图 staging 目录"
    local staged_yaml="${local_stage}/${world}.yaml"
    local staged_pgm="${local_stage}/${world}.pgm"
    cleanup_local_stage() {
        rm -rf -- "$local_stage" >/dev/null 2>&1 || true
    }
    trap cleanup_local_stage EXIT
    install_transaction_signal_traps
    cp -- "$yaml" "$staged_yaml" || error "无法暂存本地地图 YAML"
    cp -- "$pgm" "$staged_pgm" || error "无法暂存本地地图 PGM"
    fix_yaml_image_path "$staged_yaml" "${world}.pgm" \
        || error "无法修正本地地图 YAML"
    validate_map_pair "$staged_yaml" "${world}.pgm"

    local pcd="${LAPTOP_WS}/${PCD_DIR}/${world}.pcd"
    local staged_pcd="${local_stage}/${world}.pcd"
    if [[ -e "$pcd" || -L "$pcd" ]]; then
        [[ -f "$pcd" && ! -L "$pcd" && -s "$pcd" ]] \
            || error "可选 PCD 必须是非空普通文件: ${pcd}"
        cp -- "$pcd" "$staged_pcd" || error "无法暂存可选 PCD"
    fi

    info "发布地图到 NUC: ${world}"
    check_ssh_connection || error "无法连接 NUC，未部署地图"
    local remote_ws remote_map_dir remote_pcd_dir
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_map_dir="$(remote_path_expr "${NUC_WS}/${MAP_DIR}")"
    remote_pcd_dir="$(remote_path_expr "${NUC_WS}/${PCD_DIR}")"

    # 先把两份文件传到 NUC 上的独立目录，并在那里校验；这样 YAML 传输成功而 PGM
    # 失败时不会用目标目录里遗留的旧 PGM 误通过校验。
    local transaction_id="${BASHPID}"
    local stage_name=".map_deploy_${world}_${transaction_id}"
    local remote_stage="${NUC_WS}/${MAP_DIR}/${stage_name}"
    local remote_stage_dir
    local remote_stage_owner_expr
    local remote_pcd_dir_arg=""
    local remote_transaction_phase=idle
    local remote_rollback_attempted=0
    local failure_status
    local remote_stage_created=0
    local pending_signal=0
    remote_stage_dir="$(remote_path_expr "$remote_stage")"
    remote_stage_owner_expr="$(remote_path_expr "${remote_stage}/.transaction")"
    cleanup_remote_stage() {
        remote_shell "set -euo pipefail
stage_dir=${remote_stage_dir}
owner_file=${remote_stage_owner_expr}
expected_transaction_id=${transaction_id}
[[ ! -e \"\$stage_dir\" && ! -L \"\$stage_dir\" ]] && exit 0
[[ -d \"\$stage_dir\" && ! -L \"\$stage_dir\" ]] || exit 1
[[ -f \"\$owner_file\" && ! -L \"\$owner_file\" ]] || exit 1
[[ \"\$(<\"\$owner_file\")\" == \"\$expected_transaction_id\" ]] || exit 1
rm -rf -- \"\$stage_dir\"" >/dev/null 2>&1
    }
    cleanup_deploy_transaction() {
        local status=$?
        trap ':' INT TERM HUP QUIT
        local probe_status
        if [[ "$remote_transaction_phase" == committing || "$remote_transaction_phase" == committed ]] &&
           (( ! remote_rollback_attempted )); then
            remote_rollback_attempted=1
            if remote_map_backup_state "${NUC_WS}/${MAP_DIR}" "$world" "$transaction_id"; then
                if rollback_remote_map_pair "${NUC_WS}/${MAP_DIR}" "$world" \
                    "$remote_pcd_dir_arg" "$transaction_id"; then
                    remote_transaction_phase=closed
                else
                    warn "部署进程异常退出，远端新地图回滚失败；请保留并人工检查 .map_commit_${world}_${transaction_id}"
                fi
            else
                probe_status=$?
                case "$probe_status" in
                    1) remote_transaction_phase=closed ;;
                    3) warn "部署进程异常退出，远端地图事务状态非法；保留并人工检查 .map_commit_${world}_${transaction_id}" ;;
                    *) warn "部署进程异常退出，无法确认远端地图事务备份状态；保留并人工检查 .map_commit_${world}_${transaction_id}" ;;
                esac
            fi
        fi
        if (( remote_stage_created )); then
            if ! cleanup_remote_stage; then
                warn "部署进程退出，无法确认或清理远端地图 staging；保留现场: ${remote_stage}"
            fi
        fi
        cleanup_local_stage
        return "$status"
    }

    trap cleanup_deploy_transaction EXIT
    trap 'pending_signal=130' INT
    trap 'pending_signal=143' TERM
    trap 'pending_signal=129' HUP
    trap 'pending_signal=131' QUIT
    if remote_shell "set -euo pipefail
mkdir -p ${remote_map_dir} ${remote_pcd_dir}
mkdir -- ${remote_stage_dir}
owner_file=${remote_stage_owner_expr}
[[ ! -e \"\$owner_file\" && ! -L \"\$owner_file\" ]]
printf '%s\\n' ${transaction_id} > \"\$owner_file\""; then
        remote_stage_created=1
    else
        local stage_status=$?
        install_transaction_signal_traps
        if (( pending_signal )); then
            exit "$pending_signal"
        fi
        error_status "$stage_status" "无法创建 NUC 地图 staging 目录，目标地图未替换"
    fi
    install_transaction_signal_traps
    if (( pending_signal )); then
        exit "$pending_signal"
    fi
    scp_base "$staged_yaml" "$staged_pgm" "$(remote_scp_arg "${remote_stage}/")" \
        || error "地图传输到 NUC 失败，目标地图未替换"
    validate_remote_map_pair "$remote_stage" "$world" \
        || error "远端 staging 地图校验失败，目标地图未替换"

    if [[ -f "$staged_pcd" ]]; then
        scp_base "$staged_pcd" "$(remote_scp_arg "${remote_stage}/${world}.pcd")" \
            || error "可选 PCD 部署失败: ${world}.pcd，目标地图未替换"
        remote_shell "test ! -L ${remote_stage_dir}/${world}.pcd && test -f ${remote_stage_dir}/${world}.pcd && test -s ${remote_stage_dir}/${world}.pcd" \
            || error "可选 PCD 暂存文件为空或缺失: ${world}.pcd，目标地图未替换"
        info "同时暂存可选 PCD: ${world}.pcd"
    fi

    if [[ -f "$staged_pcd" ]]; then
        remote_pcd_dir_arg="${NUC_WS}/${PCD_DIR}"
    fi
    ensure_remote_map_backup_absent "${NUC_WS}/${MAP_DIR}" "$world" "$transaction_id" \
        || error "无法确认远端地图事务备份状态，目标地图未替换"
    remote_transaction_phase=committing
    if [[ -n "$remote_pcd_dir_arg" ]]; then
        if commit_remote_map_pair "$remote_stage" "${NUC_WS}/${MAP_DIR}" "$world" \
            "$remote_pcd_dir_arg" "$transaction_id"; then
            :
        else
            failure_status=$?
            error_status "$failure_status" "地图/PCD 提交失败，远端旧资产已尝试恢复"
        fi
        remote_transaction_phase=committed
        info "同时部署可选 PCD: ${world}.pcd"
    else
        if commit_remote_map_pair "$remote_stage" "${NUC_WS}/${MAP_DIR}" "$world" \
            "" "$transaction_id"; then
            :
        else
            failure_status=$?
            error_status "$failure_status" "地图提交失败，远端旧资产已尝试恢复"
        fi
        remote_transaction_phase=committed
    fi

    rollback_after_deploy_failure() {
        local reason="$1" failure_status="${2:-1}" rollback_status
        trap ':' INT TERM HUP QUIT
        remote_rollback_attempted=1
        warn "$reason，开始恢复远端旧地图"
        if [[ -n "$remote_pcd_dir_arg" ]]; then
            if rollback_remote_map_pair "${NUC_WS}/${MAP_DIR}" "$world" \
                "$remote_pcd_dir_arg" "$transaction_id"; then
                :
            else
                rollback_status=$?
                error_status "$rollback_status" "$reason；远端旧地图回滚失败"
            fi
        else
            if rollback_remote_map_pair "${NUC_WS}/${MAP_DIR}" "$world" \
                "" "$transaction_id"; then
                :
            else
                rollback_status=$?
                error_status "$rollback_status" "$reason；远端旧地图回滚失败"
            fi
        fi
        remote_transaction_phase=closed
        error_status "$failure_status" "$reason；远端旧地图已恢复"
    }
    if validate_remote_map_pair "${NUC_WS}/${MAP_DIR}" "$world"; then

        :
    else
        failure_status=$?
        rollback_after_deploy_failure "远端已提交地图校验失败" "$failure_status"
    fi
    if [[ -n "$remote_pcd_dir_arg" ]]; then
        if validate_remote_pcd "$remote_pcd_dir_arg" "$world"; then
            :
        else
            failure_status=$?
            rollback_after_deploy_failure "远端已提交 PCD 校验失败" "$failure_status"
        fi
    fi
    info "在 NUC 重新链接 sentry_localization..."
    if remote_ros_shell "cd ${remote_ws} && colcon build --symlink-install --packages-select sentry_localization"; then
        :
    else
        failure_status=$?
        rollback_after_deploy_failure "NUC 重新编译 sentry_localization 失败" "$failure_status"
    fi
    if validate_remote_map_pair "${NUC_WS}/${MAP_DIR}" "$world"; then
        :
    else
        failure_status=$?
        rollback_after_deploy_failure "重新编译后远端地图校验失败" "$failure_status"
    fi
    if [[ -n "$remote_pcd_dir_arg" ]]; then
        if validate_remote_pcd "$remote_pcd_dir_arg" "$world"; then
            :
        else
            failure_status=$?
            rollback_after_deploy_failure "重新编译后远端 PCD 校验失败" "$failure_status"
        fi
    fi
    # 最终校验通过后事务已经完成；备份清理失败不能再触发回滚。
    remote_transaction_phase=closed
    cleanup_remote_map_backup "${NUC_WS}/${MAP_DIR}" "$world" "$transaction_id" \
        || warn "地图已部署并校验，但远端旧资产备份清理失败"
    info "地图部署完成。"
    info "新车导航入口与串口参数见 docs/guide/03-真车导航.md；须显式选择 lidar_mount:=inverted_520"
)

cmd_activate_slam() (
    local world="${1:-}"
    [[ -z "$world" ]] && error "用法: ./nav.sh activate-slam <场地名>"
    validate_world_name "$world"
    info "直接把 NUC 当前建图结果装进 NUC 导航输入: ${world}"
    check_ssh_connection || error "无法连接 NUC，未激活地图"

    local remote_ws remote_source_yaml remote_source_pgm remote_map_dir
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_source_yaml="$(remote_path_expr "~/${world}.yaml")"
    remote_source_pgm="$(remote_path_expr "~/${world}.pgm")"
    remote_map_dir="$(remote_path_expr "${NUC_WS}/${REALITY_MAP_DIR}")"

    remote_shell "test -f ${remote_source_yaml} && test ! -L ${remote_source_yaml} && test -f ${remote_source_pgm} && test ! -L ${remote_source_pgm}" \
        || error "NUC 当前没有完整的 ${world}.yaml/.pgm，先运行 map_saver_cli --free 0.196 -f ~/${world}"

    local transaction_id="${BASHPID}"
    local stage_name=".map_activate_${world}_${transaction_id}"
    local remote_transaction_phase=idle
    local remote_rollback_attempted=0
    local failure_status
    local remote_stage_created=0
    local pending_signal=0
    local remote_stage="${NUC_WS}/${REALITY_MAP_DIR}/${stage_name}"
    local remote_stage_dir remote_stage_yaml
    local remote_stage_owner_expr
    remote_stage_dir="$(remote_path_expr "$remote_stage")"
    remote_stage_yaml="$(remote_path_expr "${remote_stage}/${world}.yaml")"
    remote_stage_owner_expr="$(remote_path_expr "${remote_stage}/.transaction")"
    cleanup_remote_stage() {
        remote_shell "set -euo pipefail
stage_dir=${remote_stage_dir}
owner_file=${remote_stage_owner_expr}
expected_transaction_id=${transaction_id}
[[ ! -e \"\$stage_dir\" && ! -L \"\$stage_dir\" ]] && exit 0
[[ -d \"\$stage_dir\" && ! -L \"\$stage_dir\" ]] || exit 1
[[ -f \"\$owner_file\" && ! -L \"\$owner_file\" ]] || exit 1
[[ \"\$(<\"\$owner_file\")\" == \"\$expected_transaction_id\" ]] || exit 1
rm -rf -- \"\$stage_dir\"" >/dev/null 2>&1
    }
    cleanup_activate_transaction() {
        local status=$?
        trap ':' INT TERM HUP QUIT
        local probe_status
        if [[ "$remote_transaction_phase" == committing || "$remote_transaction_phase" == committed ]] &&
           (( ! remote_rollback_attempted )); then
            remote_rollback_attempted=1
            if remote_map_backup_state "${NUC_WS}/${REALITY_MAP_DIR}" "$world" "$transaction_id"; then
                if rollback_remote_map_pair "${NUC_WS}/${REALITY_MAP_DIR}" "$world" \
                    "" "$transaction_id"; then
                    remote_transaction_phase=closed
                else
                    warn "激活进程异常退出，远端新地图回滚失败；请保留并人工检查 .map_commit_${world}_${transaction_id}"
                fi
            else
                probe_status=$?
                case "$probe_status" in
                    1) remote_transaction_phase=closed ;;
                    3) warn "激活进程异常退出，远端地图事务状态非法；保留并人工检查 .map_commit_${world}_${transaction_id}" ;;
                    *) warn "激活进程异常退出，无法确认远端地图事务备份状态；保留并人工检查 .map_commit_${world}_${transaction_id}" ;;
                esac
            fi
        fi
        if (( remote_stage_created )); then
            if ! cleanup_remote_stage; then
                warn "激活进程退出，无法确认或清理远端地图 staging；保留现场: ${remote_stage}"
            fi
        fi
        return "$status"
    }

    trap cleanup_activate_transaction EXIT
    trap 'pending_signal=130' INT
    trap 'pending_signal=143' TERM
    trap 'pending_signal=129' HUP
    trap 'pending_signal=131' QUIT
    if remote_shell "set -euo pipefail
mkdir -p ${remote_map_dir}
mkdir -- ${remote_stage_dir}
owner_file=${remote_stage_owner_expr}
[[ ! -e \"\$owner_file\" && ! -L \"\$owner_file\" ]]
printf '%s\\n' ${transaction_id} > \"\$owner_file\""; then
        remote_stage_created=1
    else
        local stage_status=$?
        install_transaction_signal_traps
        if (( pending_signal )); then
            exit "$pending_signal"
        fi
        error_status "$stage_status" "无法创建 NUC 地图 staging 目录，目标地图未替换"
    fi
    install_transaction_signal_traps
    if (( pending_signal )); then
        exit "$pending_signal"
    fi
    remote_shell "cp ${remote_source_yaml} ${remote_stage_dir}/${world}.yaml && cp ${remote_source_pgm} ${remote_stage_dir}/${world}.pgm" \
        || error "无法复制 NUC 当前建图结果，目标地图未替换"
    remote_shell "sed -i \"s|^image:.*|image: ${world}.pgm|\" ${remote_stage_yaml}" \
        || error "无法修正 NUC 地图 YAML，目标地图未替换"
    validate_remote_map_pair "$remote_stage" "$world" \
        || error "NUC 当前建图结果校验失败，目标地图未替换"
    ensure_remote_map_backup_absent "${NUC_WS}/${REALITY_MAP_DIR}" "$world" "$transaction_id" \
        || error "无法确认远端地图事务备份状态，目标地图未替换"
    remote_transaction_phase=committing
    if commit_remote_map_pair "$remote_stage" "${NUC_WS}/${REALITY_MAP_DIR}" "$world" \
        "" "$transaction_id"; then
        :
    else
        failure_status=$?
        error_status "$failure_status" "地图提交失败，远端旧资产已尝试恢复"
    fi
    remote_transaction_phase=committed
    rollback_after_activate_failure() {
        local reason="$1" failure_status="${2:-1}" rollback_status
        trap ':' INT TERM HUP QUIT
        remote_rollback_attempted=1
        warn "$reason，开始恢复远端旧地图"
        if rollback_remote_map_pair "${NUC_WS}/${REALITY_MAP_DIR}" "$world" \
            "" "$transaction_id"; then
            :
        else
            rollback_status=$?
            error_status "$rollback_status" "$reason；远端旧地图回滚失败"
        fi
        remote_transaction_phase=closed
        error_status "$failure_status" "$reason；远端旧地图已恢复"
    }
    if validate_remote_map_pair "${NUC_WS}/${REALITY_MAP_DIR}" "$world"; then

        :
    else
        failure_status=$?
        rollback_after_activate_failure "远端已提交地图校验失败" "$failure_status"
    fi
    if remote_ros_shell "cd ${remote_ws} && colcon build --symlink-install --packages-select sentry_localization"; then
        :
    else
        failure_status=$?
        rollback_after_activate_failure "NUC 重新编译 sentry_localization 失败" "$failure_status"
    fi
    if validate_remote_map_pair "${NUC_WS}/${REALITY_MAP_DIR}" "$world"; then
        :
    else
        failure_status=$?
        rollback_after_activate_failure "重新编译后远端地图校验失败" "$failure_status"
    fi
    # 最终校验通过后事务已经完成；备份清理失败不能再触发回滚。
    remote_transaction_phase=closed
    cleanup_remote_map_backup "${NUC_WS}/${REALITY_MAP_DIR}" "$world" "$transaction_id" \
        || warn "地图已激活并校验，但远端旧资产备份清理失败"
    info "地图激活完成。"
    info "新车导航入口与串口参数见 docs/guide/03-真车导航.md；须显式选择 lidar_mount:=inverted_520"
)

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
    echo "  可选参数: --dds-peer <IPv4> 或 --dds-profile <持久XML路径>；默认组播"
    echo "  环境变量: SENTRY_ROS_DOMAIN_ID（默认 0）、SENTRY_RMW_IMPLEMENTATION（默认 rmw_fastrtps_cpp）"
    echo ""
    echo "二维栅格地图管理（NUC 上 slam:=true 建图后用）:"
    echo "  first-trial <mapping|navigation> --world <trial_新图名> --robot-radius <实测米>"
    echo "                                 在本机/NUC 本仓启动新车首轮链；导航预检期间强制零速"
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
    echo "  以下示例用于新车 inverted_520；先完成 guide/02 的静止传感器检查。"
    echo "  1. 先停止 NUC 上现有导航，再执行 ./nav.sh migrate"
    echo "  2. ./nav.sh ssh                             # 连上 NUC，进入 tmux"
    echo "     ros2 launch sentry_bringup competition.launch.py slam:=true lidar_mount:=inverted_520 use_rviz:=false"
    echo "     # 笔记本另开终端: ./nav.sh local-rviz true"
    echo "     # 遥控车走完场地"
    echo "     ros2 run nav2_map_server map_saver_cli --free 0.196 --occ 0.65 -f ~/<name>"
    echo "     # 地图确认无明显重影后结束建图"
    echo "  3. ./nav.sh pull-slam <name>                # 拉到 outputs/slam 检查"
    echo "  4. ./nav.sh export-map <name>               # 确认后放进笔记本输入"
    echo "  5. ./nav.sh deploy-map <name>               # 推回 NUC + 编译"
    echo "  6. ./nav.sh ssh"
    echo "     ros2 launch sentry_bringup competition.launch.py world:=<name> slam:=false lidar_mount:=inverted_520 use_rviz:=false use_serial:=true mock_serial:=false device_name:=/dev/gimbal"
    echo ""
    echo "完整逐步命令: docs/guide/02-真车建图.md、docs/guide/03-真车导航.md"
}

# ======================== 入口 ========================
case "${1:-help}" in
    ssh)          cmd_ssh ;;
    sync-code)    cmd_sync_code ;;
    build)        cmd_build ;;
    local-rviz|rviz) cmd_local_rviz "${2:-true}" "navigation" "false" "${@:3}" ;;
    raw-rviz)     cmd_local_rviz "${2:-true}" "raw" "false" "${@:3}" ;;
    sim-rviz)     cmd_local_rviz "${2:-true}" "navigation" "true" "${@:3}" ;;
    first-trial)  python3 "${LAPTOP_WS}/scripts/new_sentry_trial.py" "${@:2}" ;;
    pull-slam)    cmd_pull_slam "${2:-}" "${3:-}" ;;
    export-map)   cmd_export_map "${2:-}" "${3:-}" ;;
    activate-slam) cmd_activate_slam "${2:-}" ;;
    deploy-map)   cmd_deploy_map "${2:-}" "${3:-}" ;;
    migrate)      cmd_migrate ;;
    help|--help)  cmd_help ;;
    *)            error "未知命令: $1\n执行 ./nav.sh help 查看帮助" ;;
esac
