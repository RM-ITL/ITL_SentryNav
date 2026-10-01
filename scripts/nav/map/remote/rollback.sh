# Executed remotely after quoted transaction context; do not source locally.
set -euo pipefail
 trap ':' INT TERM HUP QUIT
 target_yaml="$target_dir/${world}.yaml"
 target_pgm="$target_dir/${world}.pgm"
 backup_yaml="$backup_dir/${world}.yaml"
 backup_pgm="$backup_dir/${world}.pgm"
 backup_manifest="$backup_dir/manifest"
 if [[ ! -d "$backup_dir" || -L "$backup_dir" ]]; then
     echo "远端地图事务备份不存在或不是目录，无法回滚: $backup_dir" >&2
     exit 1
 fi
 [[ -f "$backup_manifest" && ! -L "$backup_manifest" ]] || {
     echo "远端地图事务清单不存在或不是普通文件，无法安全回滚: $backup_manifest" >&2
     exit 1
 }
 [[ -d "$target_dir" && ! -L "$target_dir" ]] || {
     echo "远端地图目标目录无效，拒绝回滚: $target_dir" >&2
     exit 1
 }
 if [[ -n "$pcd_dir" ]]; then
     [[ -d "$pcd_dir" && ! -L "$pcd_dir" ]] || {
         echo "远端 PCD 目标目录无效，拒绝回滚: $pcd_dir" >&2
         exit 1
     }
     pcd_target="$pcd_dir/${world}.pcd"
     pcd_backup="$backup_dir/${world}.pcd"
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
 while IFS= read -r line || [[ -n "$line" ]]; do
     case "$line" in
         format=1)
             (( manifest_format_seen )) && { echo "远端地图事务清单重复 format" >&2; exit 1; }
             manifest_format_seen=1
             ;;
         transaction_id=*)
             (( manifest_transaction_seen )) && exit 1
             manifest_transaction_seen=1
             manifest_transaction_id=${line#transaction_id=}
             ;;
         state=prepared|state=committed)
             (( manifest_state_seen )) && exit 1
             manifest_state_seen=1
             manifest_state=${line#state=}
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
       ! manifest_yaml_seen || ! manifest_pgm_seen ||
       ! manifest_pcd_requested_seen || ! manifest_pcd_seen )); then
     echo "远端地图事务清单字段不完整，拒绝回滚: $backup_manifest" >&2
     exit 1
 fi
 if [[ ${manifest_transaction_id} != ${transaction_id} ]]; then
     printf '%s' '远端地图事务 ID 不匹配，拒绝回滚' >&2
     exit 1
 fi
 if [[ ${manifest_state} != prepared && ${manifest_state} != committed ]]; then
     printf '%s' '远端地图事务状态非法，拒绝回滚' >&2
     exit 1
 fi
 if (( manifest_pcd_present && ! manifest_pcd_requested )); then
     printf '%s' '远端地图事务清单的 PCD 状态不一致，拒绝回滚' >&2
     exit 1
 fi
 if (( manifest_pcd_requested != ($([[ -n "$pcd_dir" ]] && echo 1 || echo 0)) )); then
     echo "远端地图事务的 PCD 选项与当前回滚请求不一致" >&2
     exit 1
 fi
 backup_entries=''
 if ! find "$backup_dir" -mindepth 1 -maxdepth 1 -printf '%f\0' |
     while IFS= read -r -d '' entry_name; do
         case "$entry_name" in
             manifest|${world}.yaml|${world}.pgm) ;;
             ${world}.pcd)
                 (( manifest_pcd_requested )) || {
                     echo "未请求 PCD 的事务却存在 PCD 备份" >&2
                     exit 1
                 }
                 ;;
             *)
                 echo "远端地图事务备份含未知文件，拒绝回滚: $backup_dir/$entry_name" >&2
                 exit 1
                 ;;
         esac
     done
 then
     echo "无法安全枚举远端地图事务备份目录，拒绝回滚: $backup_dir" >&2
     exit 1
 fi

 yaml_backup_ready=0
 if (( manifest_yaml_present )); then
     if [[ -f "$backup_yaml" && ! -L "$backup_yaml" ]]; then
         yaml_backup_ready=1
     elif [[ -e "$backup_yaml" || -L "$backup_yaml" ]]; then
         echo "远端旧 YAML 备份缺失或不是普通文件: $backup_yaml" >&2
         exit 1
     elif [[ "$manifest_state" != prepared || ! -f "$target_yaml" || -L "$target_yaml" ]]; then
         echo "远端旧 YAML 备份与目标状态均不完整，拒绝回滚: $backup_yaml" >&2
         exit 1
     fi
 else
     [[ ! -e "$backup_yaml" && ! -L "$backup_yaml" ]] || {
         echo "无旧 YAML 的事务却存在异常备份: $backup_yaml" >&2
         exit 1
     }
 fi
 pgm_backup_ready=0
 if (( manifest_pgm_present )); then
     if [[ -f "$backup_pgm" && ! -L "$backup_pgm" ]]; then
         pgm_backup_ready=1
     elif [[ -e "$backup_pgm" || -L "$backup_pgm" ]]; then
         echo "远端旧 PGM 备份缺失或不是普通文件: $backup_pgm" >&2
         exit 1
     elif [[ "$manifest_state" != prepared || ! -f "$target_pgm" || -L "$target_pgm" ]]; then
         echo "远端旧 PGM 备份与目标状态均不完整，拒绝回滚: $backup_pgm" >&2
         exit 1
     fi
 else
     [[ ! -e "$backup_pgm" && ! -L "$backup_pgm" ]] || {
         echo "无旧 PGM 的事务却存在异常备份: $backup_pgm" >&2
         exit 1
     }
 fi
 pcd_backup_ready=0
 if (( manifest_pcd_requested )); then
     if (( manifest_pcd_present )); then
         if [[ -f "$pcd_backup" && ! -L "$pcd_backup" ]]; then
             pcd_backup_ready=1
         elif [[ -e "$pcd_backup" || -L "$pcd_backup" ]]; then
             echo "远端旧 PCD 备份缺失或不是普通文件: $pcd_backup" >&2
             exit 1
         elif [[ "$manifest_state" != prepared || ! -f "$pcd_target" || -L "$pcd_target" ]]; then
             echo "远端旧 PCD 备份与目标状态均不完整，拒绝回滚: $pcd_backup" >&2
             exit 1
         fi
     else
         [[ ! -e "$pcd_backup" && ! -L "$pcd_backup" ]] || {
             echo "无旧 PCD 的事务却存在异常备份: $pcd_backup" >&2
             exit 1
         }
     fi
 else
     [[ ! -e "$backup_dir/${world}.pcd" && ! -L "$backup_dir/${world}.pcd" ]] || {
         echo "未请求 PCD 的事务却存在 PCD 备份" >&2
         exit 1
     }
 fi

 for asset in "$target_yaml" "$target_pgm"; do
     [[ ! -L "$asset" ]] || {
         echo "地图目标资产不能是符号链接，拒绝回滚: $asset" >&2
         exit 1
     }
     if [[ -e "$asset" ]]; then
         [[ -f "$asset" ]] || {
             echo "地图目标资产必须是普通文件，拒绝回滚: $asset" >&2
             exit 1
         }
     fi
 done
 if [[ -n "$pcd_dir" ]]; then
     [[ ! -L "$pcd_target" ]] || {
         echo "PCD 目标资产不能是符号链接，拒绝回滚: $pcd_target" >&2
         exit 1
     }
     if [[ -e "$pcd_target" ]]; then
         [[ -f "$pcd_target" ]] || {
             echo "PCD 目标资产必须是普通文件，拒绝回滚: $pcd_target" >&2
             exit 1
         }
     fi
 fi

 rollback_ok=1
 if (( manifest_yaml_present && yaml_backup_ready )); then
     if ! rm -f -- "$target_yaml"; then
         echo "回滚时无法删除新 YAML: $target_yaml" >&2
         rollback_ok=0
     fi
     if ! mv -- "$backup_yaml" "$target_yaml"; then
         echo "回滚时无法恢复旧 YAML: $target_yaml" >&2
         rollback_ok=0
     fi
 elif (( ! manifest_yaml_present )); then
     if ! rm -f -- "$target_yaml"; then
         echo "回滚时无法删除新 YAML: $target_yaml" >&2
         rollback_ok=0
     fi
 fi
 if (( manifest_pgm_present && pgm_backup_ready )); then
     if ! rm -f -- "$target_pgm"; then
         echo "回滚时无法删除新 PGM: $target_pgm" >&2
         rollback_ok=0
     fi
     if ! mv -- "$backup_pgm" "$target_pgm"; then
         echo "回滚时无法恢复旧 PGM: $target_pgm" >&2
         rollback_ok=0
     fi
 elif (( ! manifest_pgm_present )); then
     if ! rm -f -- "$target_pgm"; then
         echo "回滚时无法删除新 PGM: $target_pgm" >&2
         rollback_ok=0
     fi
 fi
 if (( manifest_pcd_requested )); then
     if (( manifest_pcd_present && pcd_backup_ready )); then
         if ! rm -f -- "$pcd_target"; then
             echo "回滚时无法删除新 PCD: $pcd_target" >&2
             rollback_ok=0
         fi
         if ! mv -- "$pcd_backup" "$pcd_target"; then
             echo "回滚时无法恢复旧 PCD: $pcd_target" >&2
             rollback_ok=0
         fi
     elif (( ! manifest_pcd_present )); then
         if ! rm -f -- "$pcd_target"; then
             echo "回滚时无法删除新 PCD: $pcd_target" >&2
             rollback_ok=0
         fi
     fi
 fi
 if (( manifest_yaml_present )); then
     [[ -f "$target_yaml" && ! -L "$target_yaml" ]] || {
         echo "回滚后旧 YAML 仍缺失或类型异常: $target_yaml" >&2
         rollback_ok=0
     }
 else
     [[ ! -e "$target_yaml" && ! -L "$target_yaml" ]] || {
         echo "回滚后意外留下 YAML: $target_yaml" >&2
         rollback_ok=0
     }
 fi
 if (( manifest_pgm_present )); then
     [[ -f "$target_pgm" && ! -L "$target_pgm" ]] || {
         echo "回滚后旧 PGM 仍缺失或类型异常: $target_pgm" >&2
         rollback_ok=0
     }
 else
     [[ ! -e "$target_pgm" && ! -L "$target_pgm" ]] || {
         echo "回滚后意外留下 PGM: $target_pgm" >&2
         rollback_ok=0
     }
 fi
 if (( manifest_pcd_requested )); then
     if (( manifest_pcd_present )); then
         [[ -f "$pcd_target" && ! -L "$pcd_target" ]] || {
             echo "回滚后旧 PCD 仍缺失或类型异常: $pcd_target" >&2
             rollback_ok=0
         }
     else
         [[ ! -e "$pcd_target" && ! -L "$pcd_target" ]] || {
             echo "回滚后意外留下 PCD: $pcd_target" >&2
             rollback_ok=0
         }
     fi
 fi
 if (( ! rollback_ok )); then
     echo "远端地图回滚未完成，保留备份目录: $backup_dir" >&2
     exit 1
 fi
 if [[ -d "$backup_dir" && ! -L "$backup_dir" ]]; then
     if ! rm -rf -- "$backup_dir"; then
         echo "回滚成功但清理远端地图备份目录失败: $backup_dir" >&2
         exit 1
     fi
 else
     echo "回滚成功但备份目录类型异常，保留现场: $backup_dir" >&2
     exit 1
 fi
