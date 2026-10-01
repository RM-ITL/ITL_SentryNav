# Sourced by nav.sh after common settings; definitions only.

cmd_sync_code() (
    info "同步代码: 笔记本 → NUC"
    info "目标: ${NUC}:${NUC_WS}/"
    python3 "${LAPTOP_WS}/scripts/check_source_lock.py" --workspace "${LAPTOP_WS}" \
        || error "来源锁核验失败，停止同步"
    local stage_root remote_ws remote_sync_target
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
    rsync -avz --protect-args --delete \
        --exclude='build/' --exclude='install/' --exclude='log/' \
        --exclude='.git/' --exclude='/outputs/' --exclude='/docs/' \
        --exclude="/${REALITY_MAP_DIR}/" --exclude="/${REALITY_PCD_DIR}/" \
        --include='src/***' --include='scripts/***' --include='config/***' \
        --include='nav.sh' --include='README.md' --include='MANIFEST.md' \
        --include='SOURCE_LOCK.json' --include='deployment_manifest.json' \
        --include='.gitignore' --exclude='*' \
        "${stage_root}/source/" "$remote_sync_target/"
    info "同步完成；逐文件身份见 deployment_manifest.json。如改了 C++，远程编译: ./nav.sh build"
)

cmd_build() {
    info "在 NUC 上远程编译 ITL_SentryNav..."
    info "目标: ${NUC}:${NUC_WS}；ROS 环境: ${NUC_ROS_SETUP}"
    info "small_gicp FetchContent 走本地副本: ${NUC_SMALL_GICP_DIR}"
    remote_shell "$(build_remote_command)"
}
