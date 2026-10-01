# Loaded by map_transactions.sh; sends scripts through remote_shell, never eval.

run_remote_map_transaction() {
    local action="$1" target_dir="$2" world="$3" transaction_id="$4"
    local stage_dir="${5:-}" pcd_dir="${6:-}" backup_dir program context
    case "$action" in commit|state|cleanup|rollback) ;; *) return 2 ;; esac
    validate_world_name "$world"
    validate_transaction_id "$transaction_id"
    backup_dir="$(remote_map_backup_path "$target_dir" "$world" "$transaction_id")" || return $?
    program="$(cat "${NAV_SCRIPT_DIR}/scripts/nav/map/remote/${action}.sh")" || return $?
    printf -v context 'set -euo pipefail\nworld=%s\ntransaction_id=%s\ntarget_dir=%s\nbackup_dir=%s\nstage_dir=%s\npcd_dir=%s\n' \
        "$(shell_quote "$world")" "$(shell_quote "$transaction_id")" \
        "$(remote_path_expr "$target_dir")" "$(remote_path_expr "$backup_dir")" \
        "$(remote_path_expr "$stage_dir")" "$(remote_path_expr "$pcd_dir")"
    remote_shell "${context}${program}"
}

commit_remote_map_pair() {
    run_remote_map_transaction commit "$2" "$3" "${5:-${MAP_TRANSACTION_ID:-$$}}" "$1" "${4:-}"
}

cleanup_remote_map_backup() {
    run_remote_map_transaction cleanup "$1" "$2" "${3:-${MAP_TRANSACTION_ID:-$$}}"
}

rollback_remote_map_pair() {
    run_remote_map_transaction rollback "$1" "$2" "${4:-${MAP_TRANSACTION_ID:-$$}}" '' "${3:-}"
}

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
    if ! state="$(run_remote_map_transaction state "$target_dir" "$world" "$transaction_id")"; then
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
