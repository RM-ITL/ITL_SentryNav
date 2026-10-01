# Loaded by scripts/nav/map_transactions.sh; definitions only.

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
