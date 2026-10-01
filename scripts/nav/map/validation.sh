# Loaded by scripts/nav/map_transactions.sh; definitions only.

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

validate_remote_pcd() {
    local remote_dir="$1" world="$2"
    validate_world_name "$world"
    local pcd_expr
    pcd_expr="$(remote_path_expr "${remote_dir}/${world}.pcd")"
    remote_shell "test -f ${pcd_expr} && test ! -L ${pcd_expr} && test -s ${pcd_expr}"
}
