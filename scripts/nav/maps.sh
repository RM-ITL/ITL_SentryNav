# Sourced by nav.sh after common settings; definitions only.

cmd_maps() {
    remote_shell "python3 - $(remote_path_expr '~') $(remote_path_expr "${NUC_WS}/${REALITY_MAP_DIR}") $(remote_path_expr "${NUC_WS}/install/sentry_localization/share/sentry_localization/maps/reality") <<'PY_LIST_MAPS'
from pathlib import Path
import re
import sys
saved, source, installed = map(Path, sys.argv[1:])
names = sorted({p.stem for directory in (saved, source, installed)
                for pattern in ('*.yaml', '*.pgm') for p in directory.glob(pattern)
                if re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]*', p.stem)})
def pair(directory, name):
    return [directory/(name+suffix) for suffix in ('.yaml', '.pgm')]
def present(paths):
    return all(p.is_file() and p.stat().st_size > 0 for p in paths)
def status(paths):
    if present(paths):
        return '齐全'
    return '不完整' if any(p.exists() or p.is_symlink() for p in paths) else '—'
print('地图名\t保存原件(~/)\t导航源码\t安装文件')
for name in names:
    src, dst = pair(source, name), pair(installed, name)
    installation = status(dst)
    if present(src) and present(dst):
        installation = '与源码一致' if all(a.read_bytes() == b.read_bytes() for a,b in zip(src,dst)) else '与源码不一致'
    print('\t'.join((name, status(pair(saved,name)), status(src), installation)))
if not names:
    print('未找到地图。')
print('启动时由 --world 选择地图；此处只列文件，不切换正在运行的地图。')
PY_LIST_MAPS"
}

cmd_pull_slam() {
    local world="${1:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    local source="${3:-saved}" requested_output="${4:-}"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh pull-slam <场地名> [reality|simulation]"
    validate_world_name "$world"

    local remote_source
    case "$source" in
        saved) remote_source='~' ;;
        deployed) remote_source="${NUC_WS}/${MAP_DIR}" ;;
        *) error "地图来源须为 saved/deployed" ;;
    esac
    if [[ -n "$requested_output" && ( -e "$requested_output" || -L "$requested_output" ) ]]; then
        error "输出目录已存在，未覆盖其中的编辑；请换一个 --output 目录: $requested_output"
    fi

    check_ssh_connection || error "无法连接 NUC，未拉取地图"
    local snapshot_dir ts
    if [[ -n "$requested_output" ]]; then
        mkdir -p -- "$(dirname -- "$requested_output")"
        mkdir -- "$requested_output" || error "无法创建地图编辑目录"
        snapshot_dir="$(realpath -- "$requested_output")"
    else
        ts=$(date +%Y%m%d_%H%M%S)
        mkdir -p "${LAPTOP_WS}/${SLAM_OUTPUT_DIR}"
        snapshot_dir="$(mktemp -d "${LAPTOP_WS}/${SLAM_OUTPUT_DIR}/${world}_${ts}.XXXXXX")"
    fi
    info "从 NUC ${remote_source} 拉取地图到 ${snapshot_dir}/"

    local yaml_ok=0 pgm_ok=0
    scp_base "$(remote_scp_arg "${remote_source}/${world}.yaml")" "${snapshot_dir}/${world}.yaml" \
        && yaml_ok=1 && info "YAML → ${snapshot_dir}/${world}.yaml" \
        || warn "${world}.yaml 拉取失败（来源: ${remote_source}）"
    scp_base "$(remote_scp_arg "${remote_source}/${world}.pgm")" "${snapshot_dir}/${world}.pgm" \
        && pgm_ok=1 && info "PGM → ${snapshot_dir}/${world}.pgm" \
        || warn "${world}.pgm 未找到"

    [[ $yaml_ok -eq 1 ]] && fix_yaml_image_path "${snapshot_dir}/${world}.yaml" "${world}.pgm"

    if [[ $yaml_ok -eq 1 && $pgm_ok -eq 1 ]]; then
        validate_map_pair "${snapshot_dir}/${world}.yaml" "${world}.pgm"
        mkdir -- "${snapshot_dir}/.original"
        cp -- "${snapshot_dir}/${world}.yaml" "${snapshot_dir}/${world}.pgm" "${snapshot_dir}/.original/"
        info "可编辑图像: ${snapshot_dir}/${world}.pgm；原件保留在 .original/"
        info "传回编辑结果: ./nav.sh deploy-map ${world}_edited --from $(shell_quote "${snapshot_dir}/${world}.yaml")"
    else
        error "快照不完整，不能编辑或部署；请检查 NUC ${remote_source}/${world}.{yaml,pgm} 和上方传输错误"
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
    local input_yaml="${3:-}"
    local mode; mode="$(normalize_mode "${2:-${DEFAULT_MODE}}")"
    set_mode_paths "$mode"
    [[ -z "$world" ]] && error "用法: ./nav.sh deploy-map <场地名> [reality|simulation]"
    validate_world_name "$world"

    local yaml="${LAPTOP_WS}/${MAP_DIR}/${world}.yaml"
    local pgm="${LAPTOP_WS}/${MAP_DIR}/${world}.pgm"
    if [[ -z "$input_yaml" ]]; then
        local missing=0
        for f in "$yaml" "$pgm"; do [[ -f "$f" ]] || { warn "缺少 $f"; missing=1; }; done
        [[ $missing -eq 1 ]] && error "文件不完整；编辑副本请用 deploy-map <地图名> --from <本地.yaml>"
        validate_map_pair "$yaml" "${world}.pgm"
    fi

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
    if [[ -n "$input_yaml" ]]; then
        python3 -B "${NAV_SCRIPT_DIR}/scripts/map_edit.py" "$input_yaml" --world "$world" --output "$local_stage" \
            || error "选定的编辑地图不可用，未连接 NUC"
        info "部署选定副本: ${input_yaml} → ${world}；本地原件保留"
    else
        cp -- "$yaml" "$staged_yaml" || error "无法暂存本地地图 YAML"
        cp -- "$pgm" "$staged_pgm" || error "无法暂存本地地图 PGM"
        fix_yaml_image_path "$staged_yaml" "${world}.pgm" \
            || error "无法修正本地地图 YAML"
    fi
    validate_map_pair "$staged_yaml" "${world}.pgm"

    local pcd="${LAPTOP_WS}/${PCD_DIR}/${world}.pcd"
    local staged_pcd="${local_stage}/${world}.pcd"
    if [[ -z "$input_yaml" && ( -e "$pcd" || -L "$pcd" ) ]]; then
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
    info "在 NUC 用 first-trial navigation 选择 --world ${world}，并填写本轮半径；步骤见 docs/guide/03-真车导航.md"
)

cmd_activate_slam() (
    local saved_world="${1:-}" world="${2:-${1:-}}"
    [[ -z "$world" ]] && error "用法: ./nav.sh activate-slam <场地名>"
    validate_world_name "$world"
    validate_world_name "$saved_world"
    info "直接把 NUC 当前建图结果装进 NUC 导航输入: ${world}"
    check_ssh_connection || error "无法连接 NUC，未激活地图"

    local remote_ws remote_source_yaml remote_source_pgm remote_map_dir
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_source_yaml="$(remote_path_expr "~/${saved_world}.yaml")"
    remote_source_pgm="$(remote_path_expr "~/${saved_world}.pgm")"
    remote_map_dir="$(remote_path_expr "${NUC_WS}/${REALITY_MAP_DIR}")"

    remote_shell "test -f ${remote_source_yaml} && test ! -L ${remote_source_yaml} && test -f ${remote_source_pgm} && test ! -L ${remote_source_pgm}" \
        || error "NUC 当前没有完整的 ${saved_world}.yaml/.pgm，请先保存地图"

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
    info "在 NUC 用 first-trial navigation 选择 --world ${world}，并填写本轮半径；步骤见 docs/guide/03-真车导航.md"
)
