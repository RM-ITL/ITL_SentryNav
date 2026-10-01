# Sourced by nav.sh after common settings; definitions only.

ssh_base() { ssh "${SSH_OPTIONS[@]}" "$@"; }
scp_base() { scp -O "${SSH_OPTIONS[@]}" "$@"; }

shell_quote() {
    local value="$1"
    printf "'%s'" "${value//\'/\'\\\'\'}"
}

# Emit a remote-shell expression for a path. Keep a leading `~/` expandable on the NUC,
# while quoting the rest so a workspace path containing spaces or shell metacharacters is safe.
remote_path_expr() {
    local path="$1"
    case "$path" in
        '~') printf '"$HOME"' ;;
        '~/'*)
            printf '"$HOME/"'
            shell_quote "${path:2}"
            ;;
        *) shell_quote "$path" ;;
    esac
}

# scp -O invokes the remote user's shell for the target path. Keep the shell
# expression in the single argv element; scp will pass it to that shell.
remote_scp_arg() {
    printf '%s:%s' "$NUC" "$(remote_path_expr "$1")"
}

# rsync --protect-args sends the destination as a protected protocol argument,
# so a literal `~/...` would not be expanded by a remote shell. Resolve only
# the leading `~/` through the remote HOME and pass the resulting path as data.
remote_transfer_path() {
    local path="$1" remote_home
    case "$path" in
        '~')
            remote_home="$(remote_shell 'printf %s "$HOME"')"
            [[ -n "$remote_home" ]] || error "无法读取 NUC 的 HOME"
            printf '%s' "$remote_home"
            ;;
        '~/'*)
            remote_home="$(remote_shell 'printf %s "$HOME"')"
            [[ -n "$remote_home" ]] || error "无法读取 NUC 的 HOME"
            printf '%s/%s' "$remote_home" "${path:2}"
            ;;
        *) printf '%s' "$path" ;;
    esac
}

remote_rsync_arg() {
    printf '%s:%s' "$NUC" "$(remote_transfer_path "$1")"
}

remote_shell() {
    local command="$1"
    # 通过 stdin 交给远端 bash，避免把已转义的命令再次交给本地/远端 shell 解析。
    ssh_base "${NUC}" "bash -s" <<< "$command"
}
remote_ros_shell() {
    local setup_path
    setup_path="$(remote_path_expr "$NUC_ROS_SETUP")"
    remote_shell "source ${setup_path} && $1"
}
