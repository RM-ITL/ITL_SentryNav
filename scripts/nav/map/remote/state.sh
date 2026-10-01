# Executed remotely after quoted transaction context; do not source locally.
set -euo pipefail
expected_transaction_id=${transaction_id}
if [[ ! -e "$backup_dir" && ! -L "$backup_dir" ]]; then
    printf '%s\n' absent
elif [[ ! -d "$backup_dir" || -L "$backup_dir" ]]; then
    printf '%s\n' invalid
elif [[ ! -f "$backup_dir/manifest" || -L "$backup_dir/manifest" ]]; then
    printf '%s\n' invalid
else
    format_seen=0
    transaction_seen=0
    state_seen=0
    yaml_seen=0
    pgm_seen=0
    pcd_requested_seen=0
    pcd_seen=0
    yaml_value=0
    pgm_value=0
    pcd_requested_value=0
    pcd_value=0
    transaction_value=''
    state_value=''
    while IFS= read -r line || [[ -n "$line" ]]; do
        case "$line" in
            format=1)
                (( format_seen )) && { printf '%s\n' invalid; exit 0; }
                format_seen=1
                ;;
            transaction_id=*)
                (( transaction_seen )) && { printf '%s\n' invalid; exit 0; }
                transaction_seen=1
                transaction_value="${line#transaction_id=}"
                ;;
            yaml_present=0|yaml_present=1)
                (( yaml_seen )) && { printf '%s\n' invalid; exit 0; }
                yaml_seen=1
                yaml_value=${line#yaml_present=}
                ;;
            pgm_present=0|pgm_present=1)
                (( pgm_seen )) && { printf '%s\n' invalid; exit 0; }
                pgm_seen=1
                pgm_value=${line#pgm_present=}
                ;;
            pcd_requested=0|pcd_requested=1)
                (( pcd_requested_seen )) && { printf '%s\n' invalid; exit 0; }
                pcd_requested_seen=1
                pcd_requested_value=${line#pcd_requested=}
                ;;
            pcd_present=0|pcd_present=1)
                (( pcd_seen )) && { printf '%s\n' invalid; exit 0; }
                pcd_seen=1
                pcd_value=${line#pcd_present=}
                ;;
            state=prepared|state=committed)
                (( state_seen )) && { printf '%s\n' invalid; exit 0; }
                state_seen=1
                state_value="${line#state=}"
                ;;
            *)
                printf '%s\n' invalid
                exit 0
                ;;
        esac
    done < "$backup_dir/manifest"
    if (( format_seen && transaction_seen && state_seen && yaml_seen && pgm_seen &&
          pcd_requested_seen && pcd_seen )) &&
       [[ "$transaction_value" == "$expected_transaction_id" ]] &&
       (( ! pcd_value || pcd_requested_value )); then
        printf '%s\n' "$state_value"
    else
        printf '%s\n' invalid
    fi
fi
