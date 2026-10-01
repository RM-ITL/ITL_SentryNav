# Executed remotely after quoted transaction context; do not source locally.
set -euo pipefail
expected_transaction_id=${transaction_id}
backup_manifest="$backup_dir/manifest"
[[ -d "$backup_dir" && ! -L "$backup_dir" ]] || {
    echo "远端地图事务备份不存在或不是目录，拒绝清理: $backup_dir" >&2
    exit 1
}
[[ -f "$backup_manifest" && ! -L "$backup_manifest" ]] || {
    echo "远端地图事务清单不存在或不是普通文件，拒绝清理: $backup_manifest" >&2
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
while IFS= read -r line || [[ -n "$line" ]]; do
    case "$line" in
        format=1)
            (( manifest_format_seen )) && { echo "远端地图事务清单重复 format" >&2; exit 1; }
            manifest_format_seen=1
            ;;
        transaction_id=*)
            (( manifest_transaction_seen )) && { echo "远端地图事务清单重复 transaction_id" >&2; exit 1; }
            manifest_transaction_seen=1
            manifest_transaction_id="${line#transaction_id=}"
            ;;
        state=prepared|state=committed)
            (( manifest_state_seen )) && { echo "远端地图事务清单重复 state" >&2; exit 1; }
            manifest_state_seen=1
            manifest_state="${line#state=}"
            ;;
        yaml_present=0)
            (( manifest_yaml_seen )) && { echo "远端地图事务清单重复 yaml_present" >&2; exit 1; }
            manifest_yaml_seen=1
            manifest_yaml_present=0
            ;;
        yaml_present=1)
            (( manifest_yaml_seen )) && { echo "远端地图事务清单重复 yaml_present" >&2; exit 1; }
            manifest_yaml_seen=1
            manifest_yaml_present=1
            ;;
        pgm_present=0)
            (( manifest_pgm_seen )) && { echo "远端地图事务清单重复 pgm_present" >&2; exit 1; }
            manifest_pgm_seen=1
            manifest_pgm_present=0
            ;;
        pgm_present=1)
            (( manifest_pgm_seen )) && { echo "远端地图事务清单重复 pgm_present" >&2; exit 1; }
            manifest_pgm_seen=1
            manifest_pgm_present=1
            ;;
        pcd_requested=0)
            (( manifest_pcd_requested_seen )) && { echo "远端地图事务清单重复 pcd_requested" >&2; exit 1; }
            manifest_pcd_requested_seen=1
            manifest_pcd_requested=0
            ;;
        pcd_requested=1)
            (( manifest_pcd_requested_seen )) && { echo "远端地图事务清单重复 pcd_requested" >&2; exit 1; }
            manifest_pcd_requested_seen=1
            manifest_pcd_requested=1
            ;;
        pcd_present=0)
            (( manifest_pcd_seen )) && { echo "远端地图事务清单重复 pcd_present" >&2; exit 1; }
            manifest_pcd_seen=1
            manifest_pcd_present=0
            ;;
        pcd_present=1)
            (( manifest_pcd_seen )) && { echo "远端地图事务清单重复 pcd_present" >&2; exit 1; }
            manifest_pcd_seen=1
            manifest_pcd_present=1
            ;;
        *)
            echo "远端地图事务清单格式非法: $line" >&2
            exit 1
            ;;
    esac
done < "$backup_manifest"
if (( ! manifest_format_seen || ! manifest_transaction_seen || ! manifest_state_seen ||
      ! manifest_yaml_seen || ! manifest_pgm_seen || ! manifest_pcd_requested_seen ||
      ! manifest_pcd_seen )); then
    echo "远端地图事务清单字段不完整，拒绝清理: $backup_manifest" >&2
    exit 1
fi
[[ "$manifest_transaction_id" == "$expected_transaction_id" ]] || {
    echo "远端地图事务 ID 不匹配，拒绝清理: $backup_manifest" >&2
    exit 1
}
[[ "$manifest_state" == committed ]] || {
    echo "远端地图事务尚未进入 committed 状态，拒绝清理: $backup_manifest" >&2
    exit 1
}
(( ! manifest_pcd_present || manifest_pcd_requested )) || {
    echo "远端地图事务清单的 PCD 状态不一致，拒绝清理: $backup_manifest" >&2
    exit 1
}
check_backup_asset() {
    local asset="$1" present="$2" label="$3"
    if (( present )); then
        [[ -f "$asset" && ! -L "$asset" ]] || {
            echo "远端旧 $label 备份缺失或不是普通文件: $asset" >&2
            return 1
        }
    else
        [[ ! -e "$asset" && ! -L "$asset" ]] || {
            echo "无旧 $label 的事务却存在异常备份: $asset" >&2
            return 1
        }
    fi
}
check_backup_asset "$backup_dir/${world}.yaml" "$manifest_yaml_present" YAML
check_backup_asset "$backup_dir/${world}.pgm" "$manifest_pgm_present" PGM
if (( manifest_pcd_requested )); then
    check_backup_asset "$backup_dir/${world}.pcd" "$manifest_pcd_present" PCD
else
    [[ ! -e "$backup_dir/${world}.pcd" && ! -L "$backup_dir/${world}.pcd" ]] || {
        echo "未请求 PCD 的事务却存在 PCD 备份" >&2
        exit 1
    }
fi
backup_entries=''
if ! find "$backup_dir" -mindepth 1 -maxdepth 1 -printf '%f\0' |
    while IFS= read -r -d '' name; do
        case "$name" in
            manifest|${world}.yaml|${world}.pgm|${world}.pcd) ;;
            *)
                echo "远端地图事务备份含未知文件，拒绝清理: $backup_dir/$name" >&2
                exit 1
                ;;
        esac
    done
then
    echo "无法安全枚举远端地图事务备份目录，拒绝清理: $backup_dir" >&2
    exit 1
fi
rm -rf -- "$backup_dir"
