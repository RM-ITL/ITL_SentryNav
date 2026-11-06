# Sourced by nav.sh after common settings; definitions only.

# Send this exact stdlib-only helper with the command: the old remote workspace
# need not have it installed. This function only reads local bytes (dry-run safe).
maintenance_prefix() {
    local operation="$1" helper="${2:-${NAV_SCRIPT_DIR}/scripts/workspace_guard.py}" encoded loader
    encoded="$(python3 -B -c 'import base64,pathlib,sys; print(base64.b64encode(pathlib.Path(sys.argv[1]).read_bytes()).decode())' "$helper")" || return $?
    loader="import base64; exec(compile(base64.b64decode('${encoded}'), '<workspace_guard>', 'exec'))"
    printf 'python3 -B -c %s --workspace %s --operation %s --' \
        "$(shell_quote "$loader")" "$(remote_path_expr "$NUC_WS")" "$(shell_quote "$operation")"
}

cmd_sync_code() (
    info "同步代码: 笔记本 → NUC"
    info "目标: ${NUC}:${NUC_WS}/"
    python3 "${LAPTOP_WS}/scripts/check_source_lock.py" --workspace "${LAPTOP_WS}" \
        || error "来源锁核验失败，停止同步"
    local stage_root remote_ws remote_sync_target guarded_rsync
    mkdir -p "${LAPTOP_WS}/tmp"
    stage_root="$(mktemp -d "${TMPDIR:-/tmp}/itl-sentrynav-deploy.XXXXXX")"
    trap 'rm -rf -- "$stage_root"' EXIT
    install_transaction_signal_traps
    python3 "${LAPTOP_WS}/scripts/stage_deployment.py" --workspace "${LAPTOP_WS}" \
        --output "${stage_root}/source" || error "部署文件集合核验失败，尚未连接远端"
    python3 "${LAPTOP_WS}/scripts/check_source_lock.py" --workspace "${stage_root}/source" \
        || error "暂存副本来源核验失败，尚未连接远端"
    # Source is immutable for this transfer; every file has a normalized mode and digest.
    cp "${stage_root}/source/deployment_manifest.json" "${LAPTOP_WS}/tmp/deployment_manifest.json"
    remote_ws="$(remote_path_expr "$NUC_WS")"
    remote_shell "mkdir -p ${remote_ws}"
    remote_sync_target="$(remote_rsync_arg "$NUC_WS")"
    guarded_rsync="$(maintenance_prefix sync "${stage_root}/source/scripts/workspace_guard.py")" \
        || error "无法生成维护守卫，停止同步"
    guarded_rsync+=" rsync"
    rsync -avz --protect-args --delete --rsync-path="$guarded_rsync" \
        --exclude='build/' --exclude='install/' --exclude='log/' \
        --exclude='.git/' --exclude='/outputs/' --exclude='/docs/' \
        --exclude="/${REALITY_MAP_DIR}/" --exclude="/${REALITY_PCD_DIR}/" \
        --include='src/***' --include='scripts/***' --include='config/***' \
        --include='nav.sh' --include='README.md' --include='MANIFEST.md' \
        --include='SOURCE_LOCK.json' --include='deployment_manifest.json' \
        --include='.gitignore' --exclude='*' \
        "${stage_root}/source/" "$remote_sync_target/" \
        || error_status "$?" "源码同步失败；维护标记不会自动清除，请检查远端后恢复"
    info "同步完成，维护标记保留；first-trial 在完整 ./nav.sh build 与配置检查成功前拒绝启动。逐文件身份见 deployment_manifest.json。"
)

cmd_build() {
    info "在 NUC 上远程编译 ITL_SentryNav..."
    info "目标: ${NUC}:${NUC_WS}；ROS 环境: ${NUC_ROS_SETUP}"
    info "small_gicp FetchContent 走本地副本: ${NUC_SMALL_GICP_DIR}"
    local command
    command="$(build_remote_command)" || error "无法生成受保护的构建命令，尚未连接远端"
    remote_shell "$command"
}
