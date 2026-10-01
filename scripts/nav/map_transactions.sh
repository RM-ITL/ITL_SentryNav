# Sourced by nav.sh after common settings; definitions only.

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
    cat "${NAV_SCRIPT_DIR}/scripts/map_validation.py"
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
    local yaml_file="$1" expected_image="$2" validator_source
    validator_source="$(map_content_validator_source)" || return $?
    if ! python3 - "$yaml_file" --expected-image "$expected_image" --identity-only <<< "$validator_source"; then
        error "地图配对校验失败: ${yaml_file}"
    fi
    validate_map_content "$yaml_file" || error "地图内容不可用: ${yaml_file}"
}

validate_remote_map_pair() {
    local remote_dir="$1" world="$2"
    validate_world_name "$world"
    local remote_yaml="${remote_dir}/${world}.yaml"
    local yaml_arg image_arg validator_source
    yaml_arg="$(remote_path_expr "$remote_yaml")"
    image_arg="$(shell_quote "${world}.pgm")"
    validator_source="$(map_content_validator_source)" || return $?
    remote_shell "python3 - ${yaml_arg} --expected-image ${image_arg} --identity-only <<'PY_MAP_VALIDATION'
${validator_source}
PY_MAP_VALIDATION" || return $?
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
