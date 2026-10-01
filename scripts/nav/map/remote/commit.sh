# Executed remotely after quoted transaction context; do not source locally.
set -euo pipefail
expected_transaction_id=${transaction_id}
stage_yaml="$stage_dir/${world}.yaml"
stage_pgm="$stage_dir/${world}.pgm"
target_yaml="$target_dir/${world}.yaml"
target_pgm="$target_dir/${world}.pgm"
backup_yaml="$backup_dir/${world}.yaml"
backup_pgm="$backup_dir/${world}.pgm"
backup_manifest="$backup_dir/manifest"
pcd_stage="$stage_dir/${world}.pcd"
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
    [[ -d "$backup_dir" && ! -L "$backup_dir" ]] || return 1
    [[ -f "$backup_manifest" && ! -L "$backup_manifest" ]] || return 1
    while IFS= read -r line || [[ -n "$line" ]]; do
        key=${line%%=*}
        value=${line#*=}
        case "$key=$value" in
            format=1)
                (( transaction_format_seen )) && return 1
                transaction_format_seen=1
                ;;
            transaction_id=*)
                (( transaction_id_seen )) && return 1
                transaction_id_seen=1
                transaction_manifest_id=$value
                ;;
            state=prepared|state=committed)
                (( transaction_state_seen )) && return 1
                transaction_state_seen=1
                transaction_manifest_state=$value
                ;;
            yaml_present=0|yaml_present=1)
                (( transaction_yaml_seen )) && return 1
                transaction_yaml_seen=1
                transaction_yaml_present=$value
                ;;
            pgm_present=0|pgm_present=1)
                (( transaction_pgm_seen )) && return 1
                transaction_pgm_seen=1
                transaction_pgm_present=$value
                ;;
            pcd_requested=0|pcd_requested=1)
                (( transaction_pcd_requested_seen )) && return 1
                transaction_pcd_requested_seen=1
                transaction_pcd_requested=$value
                ;;
            pcd_present=0|pcd_present=1)
                (( transaction_pcd_seen )) && return 1
                transaction_pcd_seen=1
                transaction_pcd_present=$value
                ;;
            *)
                return 1
                ;;
        esac
    done < "$backup_manifest"
    (( transaction_format_seen && transaction_id_seen && transaction_state_seen &&
       transaction_yaml_seen && transaction_pgm_seen &&
       transaction_pcd_requested_seen && transaction_pcd_seen )) || return 1
    [[ "$transaction_manifest_id" == "$expected_transaction_id" ]] || return 1
    (( ! transaction_pcd_present || transaction_pcd_requested )) || return 1
    if [[ -n "$pcd_dir" ]]; then
        (( transaction_pcd_requested )) || return 1
    else
        (( ! transaction_pcd_requested )) || return 1
    fi
    if ! find "$backup_dir" -mindepth 1 -maxdepth 1 -printf '%f\0' |
        while IFS= read -r -d '' entry_name; do
            case "$entry_name" in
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
    for asset in $target_yaml $target_pgm; do
        if [[ -e $asset || -L $asset ]]; then
            [[ -f $asset && ! -L $asset ]] || return 1
        fi
    done
    if (( transaction_pcd_requested )) &&
       [[ -e $pcd_target || -L $pcd_target ]]; then
        [[ -f $pcd_target && ! -L $pcd_target ]] || return 1
    fi
    if [[ "$transaction_manifest_state" == committed ]]; then
        commit_complete=1
        return 0
    fi
    yaml_backed_up=0
    pgm_backed_up=0
    pcd_backed_up=0
    if (( transaction_yaml_present )); then
        if [[ -f "$backup_yaml" && ! -L "$backup_yaml" ]]; then
            yaml_backed_up=1
        elif [[ -e "$backup_yaml" || -L "$backup_yaml" ]]; then
            return 1
        elif [[ ! -e "$target_yaml" && ! -L "$target_yaml" ]]; then
            return 1
        fi
    elif [[ -e "$backup_yaml" || -L "$backup_yaml" ]]; then
        return 1
    fi
    if (( transaction_pgm_present )); then
        if [[ -f "$backup_pgm" && ! -L "$backup_pgm" ]]; then
            pgm_backed_up=1
        elif [[ -e "$backup_pgm" || -L "$backup_pgm" ]]; then
            return 1
        elif [[ ! -e "$target_pgm" && ! -L "$target_pgm" ]]; then
            return 1
        fi
    elif [[ -e "$backup_pgm" || -L "$backup_pgm" ]]; then
        return 1
    fi
    if (( transaction_pcd_requested )); then
        if (( transaction_pcd_present )); then
            if [[ -f "$pcd_backup" && ! -L "$pcd_backup" ]]; then
                pcd_backed_up=1
            elif [[ -e "$pcd_backup" || -L "$pcd_backup" ]]; then
                return 1
            elif [[ ! -e "$pcd_target" && ! -L "$pcd_target" ]]; then
                return 1
            fi
        elif [[ -e "$pcd_backup" || -L "$pcd_backup" ]]; then
            return 1
        fi
    fi
    yaml_installed=0
    pgm_installed=0
    pcd_installed=0
    if [[ -e "$target_yaml" || -L "$target_yaml" ]] &&
       (( ! transaction_yaml_present || yaml_backed_up )); then
        yaml_installed=1
    fi
    if [[ -e "$target_pgm" || -L "$target_pgm" ]] &&
       (( ! transaction_pgm_present || pgm_backed_up )); then
        pgm_installed=1
    fi
    if (( transaction_pcd_requested )) &&
       [[ -e "$pcd_target" || -L "$pcd_target" ]] &&
       (( ! transaction_pcd_present || pcd_backed_up )); then
        pcd_installed=1
    fi
    return 0
}
rollback() {
    local status=$?
    trap - EXIT
    trap ':' INT TERM HUP QUIT
    if [[ -e "$backup_dir" || -L "$backup_dir" ]]; then
        manifest_checked=1
        if ! reconcile_transaction_state; then
            echo "远端地图事务 manifest 无效，保留备份目录: $backup_dir" >&2
            rollback_ok=0
        else
            manifest_rollback_ready=1
        fi
    fi
    if (( ! commit_complete && ( ! manifest_checked || manifest_rollback_ready) )); then
        if (( yaml_installed )); then
            if ! rm -f -- "$target_yaml"; then
                echo "回滚时无法删除新 YAML: $target_yaml" >&2
                rollback_ok=0
            fi
        fi
        if (( pgm_installed )); then
            if ! rm -f -- "$target_pgm"; then
                echo "回滚时无法删除新 PGM: $target_pgm" >&2
                rollback_ok=0
            fi
        fi
        if (( pcd_installed )); then
            if ! rm -f -- "$pcd_target"; then
                echo "回滚时无法删除新 PCD: $pcd_target" >&2
                rollback_ok=0
            fi
        fi
        if (( yaml_backed_up )); then
            if ! mv -- "$backup_yaml" "$target_yaml"; then
                echo "回滚时无法恢复旧 YAML: $target_yaml" >&2
                rollback_ok=0
            fi
        fi
        if (( pgm_backed_up )); then
            if ! mv -- "$backup_pgm" "$target_pgm"; then
                echo "回滚时无法恢复旧 PGM: $target_pgm" >&2
                rollback_ok=0
            fi
        fi
        if (( pcd_backed_up )); then
            if ! mv -- "$pcd_backup" "$pcd_target"; then
                echo "回滚时无法恢复旧 PCD: $pcd_target" >&2
                rollback_ok=0
            fi
        fi
    fi
    if [[ -e "$stage_dir" || -L "$stage_dir" ]]; then
        if [[ -d "$stage_dir" && ! -L "$stage_dir" ]]; then
            if ! rm -rf -- "$stage_dir"; then
                echo "回滚清理远端地图 staging 目录失败" >&2
            fi
        else
            echo "回滚保留异常远端地图 staging 路径: $stage_dir" >&2
        fi
    fi
    if [[ -e "$backup_dir" || -L "$backup_dir" ]]; then
        if (( commit_complete )); then
            :
        elif (( rollback_ok )); then
            if [[ -d "$backup_dir" && ! -L "$backup_dir" ]]; then
                if ! rm -rf -- "$backup_dir"; then
                    echo "回滚清理远端地图备份目录失败" >&2
                fi
            else
                echo "回滚清理远端地图备份目录失败，保留异常目录: $backup_dir" >&2
            fi
        else
            echo "回滚不完整，保留远端地图备份目录: $backup_dir" >&2
        fi
    fi
    exit "$status"
}
trap rollback EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP
trap 'exit 131' QUIT
check_stage_asset() {
    local asset="$1"
    [[ -d "$stage_dir" && ! -L "$stage_dir" ]] || {
        echo "远端地图 staging 目录无效: $stage_dir" >&2
        return 1
    }
    [[ -f "$asset" && ! -L "$asset" ]] || {
        echo "远端 staging 地图资产必须是普通文件: $asset" >&2
        return 1
    }
}
check_stage_asset "$stage_yaml"
check_stage_asset "$stage_pgm"
[[ -d "$target_dir" && ! -L "$target_dir" ]] || {
    echo "远端地图目标目录无效: $target_dir" >&2
    exit 1
}
for asset in "$target_yaml" "$target_pgm"; do
    [[ ! -L "$asset" ]] || {
        echo "地图目标资产不能是符号链接: $asset" >&2
        exit 1
    }
    if [[ -e "$asset" ]]; then
        [[ -f "$asset" ]] || {
            echo "地图目标资产必须是普通文件: $asset" >&2
            exit 1
        }
    fi
done
if [[ -n "$pcd_dir" ]]; then
    [[ -d "$pcd_dir" && ! -L "$pcd_dir" ]] || {
        echo "远端 PCD 目标目录无效: $pcd_dir" >&2
        exit 1
    }
    [[ -f "$pcd_stage" && ! -L "$pcd_stage" && -s "$pcd_stage" ]] || {
        echo "staged PCD 为空、缺失或不是普通文件: $pcd_stage" >&2
        exit 1
    }
    pcd_requested=1
    pcd_target="$pcd_dir/${world}.pcd"
    pcd_backup="$backup_dir/${world}.pcd"
    [[ ! -L "$pcd_target" ]] || {
        echo "PCD 目标资产不能是符号链接: $pcd_target" >&2
        exit 1
    }
    if [[ -e "$pcd_target" ]]; then
        [[ -f "$pcd_target" ]] || {
            echo "PCD 目标资产必须是普通文件: $pcd_target" >&2
            exit 1
        }
        pcd_present=1
    fi
fi
[[ -e "$target_yaml" ]] && yaml_present=1
[[ -e "$target_pgm" ]] && pgm_present=1
[[ ! -e "$backup_dir" && ! -L "$backup_dir" ]] || {
    echo "远端地图事务备份路径已被占用，拒绝复用事务 ID: $backup_dir" >&2
    exit 73
}
if mkdir -- "$backup_dir"; then
    backup_created=1
else
    status=$?
    exit "$status"
fi
[[ ! -e "$backup_manifest" && ! -L "$backup_manifest" ]] || {
    echo "远端地图事务清单路径已被占用: $backup_manifest" >&2
    exit 1
}
if ! printf '%s\n' \
    format=1 \
    transaction_id=${transaction_id} \
    state=prepared \
    yaml_present=$yaml_present \
    pgm_present=$pgm_present \
    pcd_requested=$pcd_requested \
    pcd_present=$pcd_present > "$backup_manifest"; then
    echo "无法写入远端地图事务清单，保留事务现场: $backup_manifest" >&2
    exit 1
fi
if (( pcd_requested )); then
    [[ ! -d "$pcd_target" ]] || { echo "PCD 目标资产不能是目录: $pcd_target" >&2; exit 1; }
    if [[ -e "$pcd_target" || -L "$pcd_target" ]]; then
        if mv -- "$pcd_target" "$pcd_backup"; then
            pcd_backed_up=1
        else
            exit $?
        fi
    fi
fi
if [[ -e "$target_yaml" || -L "$target_yaml" ]]; then
    if mv -- "$target_yaml" "$backup_yaml"; then
        yaml_backed_up=1
    else
        exit $?
    fi
fi
if [[ -e "$target_pgm" || -L "$target_pgm" ]]; then
    if mv -- "$target_pgm" "$backup_pgm"; then
        pgm_backed_up=1
    else
        exit $?
    fi
fi
check_stage_asset "$stage_yaml"
if mv -- "$stage_yaml" "$target_yaml"; then
    yaml_installed=1
else
    exit $?
fi
check_stage_asset "$stage_pgm"
if mv -- "$stage_pgm" "$target_pgm"; then
    pgm_installed=1
else
    exit $?
fi
if (( pcd_requested )); then
    check_stage_asset "$pcd_stage"
    if mv -- "$pcd_stage" "$pcd_target"; then
        pcd_installed=1
    else
        exit $?
    fi
    [[ -f "$pcd_target" && ! -L "$pcd_target" && -s "$pcd_target" ]] || {
        echo "提交后的 PCD 为空或缺失: $pcd_target" >&2
        exit 1
    }
fi
python3 - "$target_yaml" "$target_pgm" <<'PY'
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
manifest_tmp="$backup_dir/.manifest.tmp"
[[ ! -e "$manifest_tmp" && ! -L "$manifest_tmp" ]] || {
    echo "远端地图事务清单临时路径已被占用: $manifest_tmp" >&2
    exit 1
}
if ! printf '%s\n' \
    'format=1' \
    "transaction_id=${transaction_id}" \
    'state=committed' \
    "yaml_present=$yaml_present" \
    "pgm_present=$pgm_present" \
    "pcd_requested=$pcd_requested" \
    "pcd_present=$pcd_present" > "$manifest_tmp"; then
    echo "无法更新远端地图事务清单状态: $backup_manifest" >&2
    exit 1
fi
if ! mv -- "$manifest_tmp" "$backup_manifest"; then
    echo "无法提交远端地图事务清单状态: $backup_manifest" >&2
    exit 1
fi
commit_complete=1
# Keep backup_dir until the caller has rebuilt and revalidated the installed package.
# Only the staging directory is disposable at this point.
if [[ -e "$stage_dir" || -L "$stage_dir" ]]; then
    if [[ -d "$stage_dir" && ! -L "$stage_dir" ]]; then
        if ! rm -rf -- "$stage_dir"; then
            echo "地图已提交，但远端 staging 目录清理失败: $stage_dir" >&2
        fi
    else
        echo "地图已提交，但保留异常远端 staging 路径: $stage_dir" >&2
    fi
fi
trap - EXIT
