# Loaded by scripts/nav/map_transactions.sh; definitions only.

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
