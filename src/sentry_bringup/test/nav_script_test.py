from pathlib import Path
import os
import subprocess


REPO = Path(__file__).parents[3]
NAV_SCRIPT = REPO / "nav.sh"


def run_bash(script: str, env: dict[str, str]) -> subprocess.CompletedProcess[str]:
    # 此文件聚焦传输、配对和事务回滚，marker 资产不充当真实图像。
    # 内容解码由 map_content_validation_test.py 使用真实 PGM/YAML 独立覆盖。
    prelude = """
source_nav_for_transactions() {
    source ./nav.sh help >/dev/null
    validate_map_content() { return 0; }
    validate_remote_map_content() { return 0; }
}
"""
    script = prelude + script.replace("source ./nav.sh >/dev/null", "source_nav_for_transactions")
    return subprocess.run(
        ["bash", "-c", script],
        cwd=REPO,
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )


def base_env(tmp_path: Path) -> dict[str, str]:
    env = os.environ.copy()
    env["HOME"] = str(tmp_path / "local-home")
    env["FAKE_HOME"] = str(tmp_path / "remote home")
    env["NUC_USER"] = "shaobing"
    env["NUC_HOST"] = "192.168.8.117"
    return env


def test_remote_shell_and_map_validation_use_remote_bash_and_safe_path_arguments(tmp_path):
    remote_map = tmp_path / "remote home" / "ws with space" / "maps"
    remote_map.mkdir(parents=True)
    (remote_map / "arena.yaml").write_text(
        "image: ./arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"P5\n1 1\n255\n\x00")

    script = f"""
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() {{
    test "${{1:-}}" = "shaobing@192.168.8.117"
    test "${{2:-}}" = "bash -s"
    HOME="$FAKE_HOME" /bin/bash -s
}}
remote_dir='~/ws with space/maps'
remote_expr="$(remote_path_expr "$remote_dir")"
remote_shell "test -f ${{remote_expr}}/arena.yaml && test -f ${{remote_expr}}/arena.pgm"
NUC_WS='~/ws with space/$danger'
literal_danger='$danger'
remote_shell() {{ printf '%s' "$FAKE_HOME"; }}
test "$(remote_transfer_path "$NUC_WS")" = "$FAKE_HOME/ws with space/$literal_danger"
test "$(remote_rsync_arg "$NUC_WS")" = "shaobing@192.168.8.117:$FAKE_HOME/ws with space/$literal_danger"
scp_expr="$(remote_scp_arg "$NUC_WS/maps/arena.pgm")"
test "${{scp_expr%%:*}}" = "shaobing@192.168.8.117"
test "${{scp_expr#*:}}" = "$(remote_path_expr "$NUC_WS/maps/arena.pgm")"
ssh_base() {{
    test "${{1:-}}" = "shaobing@192.168.8.117"
    test "${{2:-}}" = "bash -s"
    HOME="$FAKE_HOME" /bin/bash -s
}}
remote_shell() {{
    ssh_base "${{NUC}}" "bash -s" <<< "$1"
}}
validate_remote_map_pair "$remote_dir" arena

# A syntactically valid YAML that points at another PGM must fail closed.
printf '%s\\n' 'image: other.pgm' > "$FAKE_HOME/ws with space/maps/arena.yaml"
printf '%s' 'other' > "$FAKE_HOME/ws with space/maps/other.pgm"
if validate_remote_map_pair "$remote_dir" arena; then
    printf '%s\\n' 'mismatched image unexpectedly passed' >&2
    exit 1
fi
"""
    result = run_bash(script, base_env(tmp_path))

    assert result.returncode == 0, result.stderr or result.stdout
    assert "未指向部署的 PGM" in result.stderr


def test_export_map_does_not_replace_existing_assets_after_partial_download(tmp_path):
    root = tmp_path / "workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    old_yaml = map_dir / "arena.yaml"
    old_pgm = map_dir / "arena.pgm"
    old_yaml.write_text("image: old.pgm\nresolution: 0.05\n", encoding="utf-8")
    old_pgm.write_bytes(b"old-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = """
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
ssh_base() {
    test "${2:-}" = "bash -s"
    HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    case "${1:-}" in
        *arena.yaml*)
            printf '%s\\n' 'image: arena.pgm' 'resolution: 0.05' > "$2"
            ;;
        *arena.pgm*)
            return 1
            ;;
        *)
            return 2
            ;;
    esac
}
if cmd_export_map arena reality; then
    printf '%s\\n' 'partial export unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = $'image: old.pgm\nresolution: 0.05'
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = old-map
"""
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout
    assert "地图文件不存在、为空或不是普通文件" in result.stdout + result.stderr


def test_export_then_deploy_map_round_trip_with_fake_remote(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: old.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"old-local")

    remote_home = tmp_path / "remote home"
    remote_map = remote_home / "ws with space" / "ITL_SentryNav" / "src" / "sentry_localization" / "maps" / "reality"
    remote_map.mkdir(parents=True)
    (remote_home / "arena.yaml").write_text(
        "image: /tmp/slam-output/arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_home / "arena.pgm").write_bytes(b"slam-map")
    (remote_map / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"old-remote")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="${1:-}"
    local expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local first="${1:-}" last="${!#}" source destination index last_index
    if [[ "$first" == *:* ]]; then
        source="$(remote_path "$first")"
        cp -- "$source" "$2"
        return
    fi
    destination="$(remote_path "$last")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp -- "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp -- "$1" "$destination"
    fi
}
remote_ros_shell() { :; }
cmd_export_map arena reality
local_map="$FAKE_ROOT/src/sentry_localization/maps/reality"
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
test "$(cat "$local_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$local_map/arena.pgm")" = slam-map
test "$(cat "$remote_map/arena.pgm")" = old-remote
cmd_deploy_map arena reality
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = slam-map
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test -n "$(find "$local_map/archive" -maxdepth 1 -type d -name 'arena_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_export_map_restores_old_pair_when_local_commit_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: old.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"old-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${2:-} == */staged/arena.pgm ]]; then\n"
        "    exit 97\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    stage = root / "staged"
    stage.mkdir()
    (stage / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage / "arena.pgm").write_bytes(b"new-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = str(fake_bin)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
PATH="$FAKE_BIN:$PATH"
if commit_local_map_pair "$FAKE_ROOT/staged" "$FAKE_ROOT/src/sentry_localization/maps/reality" arena; then
    printf '%s\n' 'partial local commit unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = $'image: old.pgm\nresolution: 0.05'
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = old-map
test -z "$(find "$FAKE_ROOT/src/sentry_localization/maps/reality" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_commit_local_map_pair_refuses_existing_backup_directory(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "maps"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: old.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"old-map")
    stage = root / "staged"
    stage.mkdir()
    (stage / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage / "arena.pgm").write_bytes(b"new-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mkdir = fake_bin / "mkdir"
    fake_mkdir.write_text(
        "#!/bin/bash\n"
        "if [[ ${2:-} == *'/.map_commit_'* ]]; then\n"
        "    exit 73\n"
        "fi\n"
        "exec /bin/mkdir \"$@\"\n",
        encoding="utf-8",
    )
    fake_mkdir.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = str(fake_bin)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
PATH="$FAKE_BIN:$PATH"
if commit_local_map_pair "$FAKE_ROOT/staged" "$FAKE_ROOT/maps" arena; then
    printf '%s\n' 'backup directory failure unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$FAKE_ROOT/maps/arena.yaml")" = $'image: old.pgm\nresolution: 0.05'
test "$(cat "$FAKE_ROOT/maps/arena.pgm")" = old-map
test -z "$(find "$FAKE_ROOT/maps" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test -z "$(find "$FAKE_ROOT" -maxdepth 1 -name 'staged' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_commit_local_map_pair_keeps_new_pair_when_cleanup_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "maps"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: old.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"old-map")
    stage = root / "staged"
    stage.mkdir()
    (stage / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage / "arena.pgm").write_bytes(b"new-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_rm = fake_bin / "rm"
    fake_rm.write_text(
        "#!/bin/bash\n"
        "if [[ ${3:-} == *'.map_commit_'* ]]; then\n"
        "    exit 74\n"
        "fi\n"
        "exec /bin/rm \"$@\"\n",
        encoding="utf-8",
    )
    fake_rm.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = str(fake_bin)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
PATH="$FAKE_BIN:$PATH"
commit_local_map_pair "$FAKE_ROOT/staged" "$FAKE_ROOT/maps" arena
test "$(cat "$FAKE_ROOT/maps/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$FAKE_ROOT/maps/arena.pgm")" = new-map
test -n "$(find "$FAKE_ROOT/maps" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test -d "$FAKE_ROOT/staged"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout
    assert "地图已提交，但临时目录清理失败" in result.stderr or result.stdout


def test_deploy_map_commits_spaced_remote_pair_and_optional_pcd(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (pcd_dir / "arena.pcd").write_bytes(b"new-pcd")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = "/usr/bin"
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
mkdir -p "$remote_map"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
mkdir -p "$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality"
printf '%s' old-pcd > "$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality/arena.pcd"
cmd_deploy_map arena reality
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = new-map
test "$(cat "$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality/arena.pcd")" = new-pcd
! compgen -G "$remote_map/.map_deploy_*" >/dev/null
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_keeps_committed_pair_when_remote_backup_cleanup_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (map_dir / "arena.pgm").write_bytes(b"new-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_rm = fake_bin / "rm"
    fake_rm.write_text(
        "#!/bin/bash\n"
        "if [[ ${3:-} == *'.map_commit_arena_'* ]]; then\n"
        "    exit 76\n"
        "fi\n"
        "exec /bin/rm \"$@\"\n",
        encoding="utf-8",
    )
    fake_rm.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = str(fake_bin)
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="${target#*:}"
    destination="$(HOME="$FAKE_HOME" /bin/bash -c "printf '%s' $destination")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
mkdir -p "$remote_map"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
cmd_deploy_map arena reality
# The new pair is committed; failed cleanup is warning-only and preserves evidence.
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = new-map
test -d "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
backup="$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test "$(cat "$backup/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$backup/arena.pgm")" = old-map
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = "$ORIGINAL_YAML"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout
    assert "远端旧资产备份清理失败" in result.stdout or result.stderr


def test_deploy_map_restores_old_pair_when_second_remote_move_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "printf 'mv %q %q %q fail=%s\\n' \"$1\" \"$2\" \"$3\" \"${FAKE_FAIL_PGM_MOVE:-0}\" >&2\n"
        "if [[ ${FAKE_FAIL_PGM_MOVE:-0} = 1 && ${2:-} == *'.map_deploy_'* && ${2:-} == *'/arena.pgm' ]]; then\n"
        "    exit 97\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = str(fake_bin)
    env["FAKE_FAIL_PGM_MOVE"] = "1"
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
mkdir -p "$remote_map"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
if cmd_deploy_map arena reality; then
    printf '%s\n' 'partial remote commit unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = "$ORIGINAL_YAML"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = new-map
! compgen -G "$remote_map/.map_deploy_*" >/dev/null
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_restores_map_and_pcd_when_pcd_move_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (pcd_dir / "arena.pcd").write_bytes(b"new-pcd")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${FAKE_FAIL_PCD_MOVE:-0} = 1 && ${2:-} == *'.map_deploy_'* && ${2:-} == *'/arena.pcd' && ${3:-} == */pcd/reality/arena.pcd ]]; then\n"
        "    exit 98\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = str(fake_bin)
    env["FAKE_FAIL_PCD_MOVE"] = "1"
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
remote_pcd="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality"
mkdir -p "$remote_map" "$remote_pcd"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
printf '%s' old-pcd > "$remote_pcd/arena.pcd"
if cmd_deploy_map arena reality; then
    printf '%s\n' 'partial map/PCD commit unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test "$(cat "$remote_pcd/arena.pcd")" = old-pcd
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = "$ORIGINAL_YAML"
test "$(cat "$FAKE_ROOT/src/sentry_localization/pcd/reality/arena.pcd")" = new-pcd
! compgen -G "$remote_map/.map_deploy_*" >/dev/null
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_restores_old_assets_when_remote_build_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (pcd_dir / "arena.pcd").write_bytes(b"new-pcd")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = "/usr/bin"
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { return 99; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
remote_pcd="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality"
mkdir -p "$remote_map" "$remote_pcd"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
printf '%s' old-pcd > "$remote_pcd/arena.pcd"
if cmd_deploy_map arena reality; then
    printf '%s\n' 'build failure unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test "$(cat "$remote_pcd/arena.pcd")" = old-pcd
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_deploy_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = "$ORIGINAL_YAML"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = new-map
test "$(cat "$FAKE_ROOT/src/sentry_localization/pcd/reality/arena.pcd")" = new-pcd
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_restores_old_assets_when_post_build_pcd_validation_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (pcd_dir / "arena.pcd").write_bytes(b"new-pcd")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = "/usr/bin"
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
remote_pcd="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality"
remote_ros_shell() {
    rm -f "$remote_pcd/arena.pcd"
}
mkdir -p "$remote_map" "$remote_pcd"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
printf '%s' old-pcd > "$remote_pcd/arena.pcd"
if cmd_deploy_map arena reality; then
    printf '%s\n' 'post-build PCD validation unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test "$(cat "$remote_pcd/arena.pcd")" = old-pcd
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_deploy_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = "$ORIGINAL_YAML"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = new-map
test "$(cat "$FAKE_ROOT/src/sentry_localization/pcd/reality/arena.pcd")" = new-pcd
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_activate_slam_commits_spaced_remote_pair_through_staging(tmp_path):
    remote_home = tmp_path / "remote home"
    root = remote_home / "ws with space" / "ITL_SentryNav"
    source_yaml = remote_home / "arena.yaml"
    source_pgm = remote_home / "arena.pgm"
    remote_map = root / "src" / "sentry_localization" / "maps" / "reality"
    remote_map.mkdir(parents=True)
    source_yaml.write_text(
        "image: /tmp/absolute/path/arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    source_pgm.write_bytes(b"new-map")
    (remote_map / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"old-map")

    env = base_env(tmp_path)
    env["FAKE_BIN"] = "/usr/bin"
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
NUC_WS='~/ws with space/ITL_SentryNav'
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
cmd_activate_slam arena

test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = new-map
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_activate_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_activate_slam_restores_old_pair_when_commit_validation_fails(tmp_path):
    remote_home = tmp_path / "remote home"
    root = remote_home / "ws with space" / "ITL_SentryNav"
    source_yaml = remote_home / "arena.yaml"
    source_pgm = remote_home / "arena.pgm"
    remote_map = root / "src" / "sentry_localization" / "maps" / "reality"
    remote_map.mkdir(parents=True)
    source_yaml.write_text(
        "image: /tmp/absolute/path/arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    source_pgm.write_bytes(b"new-map")
    (remote_map / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"old-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_python = fake_bin / "python3"
    fake_python.write_text(
        "#!/bin/bash\n"
        "if [[ ${2:-} == *'/maps/reality/arena.yaml' && ${2:-} != *'.map_activate_'* ]]; then\n"
        "    exit 42\n"
        "fi\n"
        "exec /usr/bin/python3 \"$@\"\n",
        encoding="utf-8",
    )
    fake_python.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_BIN"] = str(fake_bin)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
NUC_WS='~/ws with space/ITL_SentryNav'
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
if cmd_activate_slam arena; then
    printf '%s\n' 'activation unexpectedly passed' >&2
    exit 1
fi

test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_activate_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_activate_slam_restores_old_pair_when_second_remote_move_fails(tmp_path):
    remote_home = tmp_path / "remote home"
    root = remote_home / "ws with space" / "ITL_SentryNav"
    source_yaml = remote_home / "arena.yaml"
    source_pgm = remote_home / "arena.pgm"
    remote_map = root / "src" / "sentry_localization" / "maps" / "reality"
    remote_map.mkdir(parents=True)
    source_yaml.write_text(
        "image: /tmp/absolute/path/arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    source_pgm.write_bytes(b"new-map")
    (remote_map / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"old-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${FAKE_FAIL_PGM_MOVE:-0} = 1 && ${2:-} == *'.map_activate_'* && ${2:-} == *'/arena.pgm' ]]; then\n"
        "    exit 97\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_BIN"] = str(fake_bin)
    env["FAKE_FAIL_PGM_MOVE"] = "1"
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
NUC_WS='~/ws with space/ITL_SentryNav'
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
remote_ros_shell() { :; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
if cmd_activate_slam arena; then
    printf '%s\n' 'partial activation unexpectedly passed' >&2
    exit 1
fi

test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_activate_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_restores_old_assets_when_final_remote_validation_fails(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (pcd_dir / "arena.pcd").write_bytes(b"new-pcd")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = "/usr/bin"
    env["ORIGINAL_YAML"] = original_yaml.rstrip("\n")
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
remote_pcd="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality"
validation_count_file="$FAKE_ROOT/validation-count"
remote_shell() {
    if [[ "$1" == *"python3 -"* && "$1" != *".map_deploy_"* ]]; then
        local count=0
        if [[ -f "$validation_count_file" ]]; then
            count="$(<"$validation_count_file")"
        fi
        count=$((count + 1))
        printf '%s\n' "$count" > "$validation_count_file"
        if (( count == 2 )); then
            return 42
        fi
    fi
    ssh_base "${NUC}" "bash -s" <<< "$1"
}
remote_ros_shell() { :; }
mkdir -p "$remote_map" "$remote_pcd"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
printf '%s' old-pcd > "$remote_pcd/arena.pcd"
if cmd_deploy_map arena reality; then
    printf '%s\n' 'final validation unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test "$(cat "$remote_pcd/arena.pcd")" = old-pcd
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_deploy_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test "$(cat "$FAKE_ROOT/validation-count")" = 2
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = "$ORIGINAL_YAML"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = new-map
test "$(cat "$FAKE_ROOT/src/sentry_localization/pcd/reality/arena.pcd")" = new-pcd
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_rollback_remote_map_pair_keeps_backup_when_restore_fails(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    target_dir.mkdir(parents=True)
    backup_dir = target_dir / ".map_commit_arena_restore-failure"
    backup_dir.mkdir()
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"new-map")
    (backup_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (backup_dir / "arena.pgm").write_bytes(b"old-map")
    (backup_dir / "manifest").write_text(
        "format=1\ntransaction_id=restore-failure\nstate=prepared\nyaml_present=1\npgm_present=1\npcd_requested=0\npcd_present=0\n",
        encoding="ascii",
    )

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${2:-} == *'.map_commit_arena_restore-failure/arena.pgm' ]]; then\n"
        "    exit 99\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_BIN"] = str(fake_bin)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
NUC_WS='~/ws with space/ITL_SentryNav'
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
target_dir='~/ws with space/maps'
if rollback_remote_map_pair "$target_dir" arena '' restore-failure; then
    printf '%s\n' 'rollback unexpectedly passed' >&2
    exit 1
fi
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test ! -e "$remote_target/arena.pgm"
test -d "$remote_target/.map_commit_arena_restore-failure"
test -e "$remote_target/.map_commit_arena_restore-failure/arena.pgm"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_restores_old_assets_when_terminated_after_commit(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.pgm").write_bytes(b"new-map")
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (pcd_dir / "arena.pcd").write_bytes(b"new-pcd")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = "/usr/bin"
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { kill -TERM "$BASHPID"; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
remote_pcd="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/pcd/reality"
mkdir -p "$remote_map" "$remote_pcd"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
printf '%s' old-pcd > "$remote_pcd/arena.pcd"
if cmd_deploy_map arena reality; then
    printf '%s\n' 'terminated deployment unexpectedly passed' >&2
    exit 1
fi
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test "$(cat "$remote_pcd/arena.pcd")" = old-pcd
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_deploy_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_preserves_preexisting_staging_on_create_failure(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"new-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_shell() {
    local command="$1"
    if [[ "$command" == *"mkdir --"*".map_deploy_"* ]]; then
        occupied="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality/.map_deploy_arena_${BASHPID}"
        printf '%s\n' "$occupied" > "$FAKE_ROOT/occupied-path"
        mkdir -p "$occupied"
        printf '%s' occupied > "$occupied/owner"
        return 73
    fi
    HOME="$FAKE_HOME" /bin/bash -s <<< "$command"
}
set +e
cmd_deploy_map arena reality
status=$?
set -e
test "$status" != 0
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
occupied="$(cat "$FAKE_ROOT/occupied-path")"
test -f "$occupied/owner"
test "$(cat "$occupied/owner")" = occupied
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_activate_slam_preserves_preexisting_staging_on_create_failure(tmp_path):
    remote_home = tmp_path / "remote home"
    root = remote_home / "ws with space" / "ITL_SentryNav"
    source_yaml = remote_home / "arena.yaml"
    source_pgm = remote_home / "arena.pgm"
    remote_map = root / "src" / "sentry_localization" / "maps" / "reality"
    remote_map.mkdir(parents=True)
    source_yaml.write_text(
        "image: /tmp/absolute/path/arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    source_pgm.write_bytes(b"new-map")
    (remote_map / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"old-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
NUC_WS='~/ws with space/ITL_SentryNav'
remote_shell() {
    local command="$1"
    if [[ "$command" == *"mkdir --"*".map_activate_"* ]]; then
        occupied="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality/.map_activate_arena_${BASHPID}"
        printf '%s\n' "$occupied" > "$FAKE_ROOT/occupied-path"
        mkdir -p "$occupied"
        printf '%s' occupied > "$occupied/owner"
        return 73
    fi
    HOME="$FAKE_HOME" /bin/bash -s <<< "$command"
}
set +e
cmd_activate_slam arena
status=$?
set -e
test "$status" != 0
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
occupied="$(cat "$FAKE_ROOT/occupied-path")"
test -f "$occupied/owner"
test "$(cat "$occupied/owner")" = occupied
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_cleans_staging_when_terminated_during_stage_creation(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"new-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_shell() {
    local command="$1"
    HOME="$FAKE_HOME" /bin/bash -s <<< "$command"
    if [[ "$command" == *"mkdir --"*".map_deploy_"* ]]; then
        kill -TERM "$BASHPID"
    fi
}
set +e
cmd_deploy_map arena reality
status=$?
set -e
test "$status" = 143
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_deploy_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$FAKE_ROOT/src/sentry_localization/maps/reality/arena.pgm")" = new-map
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_preserves_replaced_staging_symlink_on_signal(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"new-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_shell() {
    local command="$1"
    HOME="$FAKE_HOME" /bin/bash -s <<< "$command"
    if [[ "$command" == *"mkdir --"*".map_deploy_"* ]]; then
        stage="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality/.map_deploy_arena_${BASHPID}"
        printf '%s\n' "$stage" > "$FAKE_ROOT/stage-path"
        printf '%s' protected > "$FAKE_ROOT/protected-stage"
        rm -rf -- "$stage"
        ln -s "$FAKE_ROOT/protected-stage" "$stage"
        kill -TERM "$BASHPID"
    fi
}
set +e
cmd_deploy_map arena reality
status=$?
set -e
test "$status" = 143
stage="$(cat "$FAKE_ROOT/stage-path")"
test -L "$stage"
test "$(cat "$FAKE_ROOT/protected-stage")" = protected
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_activate_slam_cleans_staging_when_terminated_during_stage_creation(tmp_path):
    remote_home = tmp_path / "remote home"
    root = remote_home / "ws with space" / "ITL_SentryNav"
    source_yaml = remote_home / "arena.yaml"
    source_pgm = remote_home / "arena.pgm"
    remote_map = root / "src" / "sentry_localization" / "maps" / "reality"
    remote_map.mkdir(parents=True)
    source_yaml.write_text(
        "image: /tmp/absolute/path/arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    source_pgm.write_bytes(b"new-map")
    (remote_map / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (remote_map / "arena.pgm").write_bytes(b"old-map")

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
NUC_WS='~/ws with space/ITL_SentryNav'
remote_shell() {
    local command="$1"
    HOME="$FAKE_HOME" /bin/bash -s <<< "$command"
    if [[ "$command" == *"mkdir --"*".map_activate_"* ]]; then
        kill -TERM "$BASHPID"
    fi
}
set +e
cmd_activate_slam arena
status=$?
set -e
test "$status" = 143
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_activate_*' -print -quit)"
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_rejects_optional_pcd_directory(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"map")
    (pcd_dir / "arena.pcd").mkdir()

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
if cmd_deploy_map arena reality; then
    printf '%s\\n' 'directory PCD unexpectedly passed' >&2
    exit 1
fi
test -d "$FAKE_ROOT/src/sentry_localization/pcd/reality/arena.pcd"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout
    assert "可选 PCD 必须是非空普通文件" in result.stderr or result.stdout


def test_deploy_map_rejects_optional_pcd_symlink(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    pcd_dir = root / "src" / "sentry_localization" / "pcd" / "reality"
    map_dir.mkdir(parents=True)
    pcd_dir.mkdir(parents=True)
    (map_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (map_dir / "arena.pgm").write_bytes(b"map")
    (pcd_dir / "real-arena.pcd").write_bytes(b"pcd")
    (pcd_dir / "arena.pcd").symlink_to("real-arena.pcd")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
if cmd_deploy_map arena reality; then
    printf '%s\\n' 'symlink PCD unexpectedly passed' >&2
    exit 1
fi
test -L "$FAKE_ROOT/src/sentry_localization/pcd/reality/arena.pcd"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout
    assert "可选 PCD 必须是非空普通文件" in result.stderr or result.stdout


def test_nav_script_keeps_remote_validation_and_staging_contracts():
    text = NAV_SCRIPT.read_text(encoding="utf-8") + "\n".join(
        path.read_text(encoding="utf-8") for path in sorted((REPO/"scripts/nav").glob("*.sh")))

    assert 'ssh_base "${NUC}" "bash -s"' in text
    assert "scp -O" in text
    assert "--protect-args" in text
    assert "remote_path_expr" in text
    assert "remote_scp_arg" in text
    # 远端路径安全与地图身份由实际调用测试覆盖，不锁定内嵌 Python 的文本布局。
    assert "cmd_export_map() (" in text
    assert "staging_dir=\"$(mktemp -d" in text
    assert "validate_map_pair \"$staged_yaml\" \"${world}.pgm\"" in text
    assert "commit_remote_map_pair" in text
    assert "remote_stage" in text
    assert '"$remote_transaction_phase" == committing' in text
    assert "remote_transaction_started" not in text
    assert "remote_transaction_closed" not in text
    assert "remote_commit_installed" not in text


def test_remote_backup_state_tracks_manifest_state(tmp_path):
    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
target_dir='~/ws with space/maps'
backup_dir="$FAKE_HOME/ws with space/maps/.map_commit_arena_txn"
mkdir -p "$backup_dir"
printf '%s\n' format=1 transaction_id=txn state=prepared yaml_present=0 pgm_present=0 pcd_requested=0 pcd_present=0 > "$backup_dir/manifest"
if remote_map_backup_state "$target_dir" arena txn; then
    test "$REMOTE_MAP_BACKUP_STATE" = prepared
else
    exit 1
fi
sed -i 's/state=prepared/state=committed/' "$backup_dir/manifest"
if remote_map_backup_state "$target_dir" arena txn; then
    test "$REMOTE_MAP_BACKUP_STATE" = committed
else
    exit 1
fi
rm -f "$backup_dir/manifest"
if remote_map_backup_state "$target_dir" arena txn; then
    exit 1
else
    status=$?
    test "$status" = 3
    test "$REMOTE_MAP_BACKUP_STATE" = invalid
fi
rm -rf "$backup_dir"
if remote_map_backup_state "$target_dir" arena txn; then
    exit 1
else
    status=$?
    test "$status" = 1
    test "$REMOTE_MAP_BACKUP_STATE" = absent
fi
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_rollback_remote_prepared_before_asset_move_preserves_old_pair(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    target_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"old-map")
    backup_dir = target_dir / ".map_commit_arena_prepared"
    backup_dir.mkdir()
    (backup_dir / "manifest").write_text(
        "format=1\ntransaction_id=prepared\nstate=prepared\nyaml_present=1\npgm_present=1\npcd_requested=0\npcd_present=0\n",
        encoding="ascii",
    )

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
if rollback_remote_map_pair '~/ws with space/maps' arena '' prepared; then
    :
else
    printf '%s\n' 'prepared rollback unexpectedly failed' >&2
    exit 1
fi
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_target/arena.pgm")" = old-map
test ! -e "$remote_target/.map_commit_arena_prepared"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_deploy_map_preserves_remote_build_exit_status_after_rollback(tmp_path):
    root = tmp_path / "laptop workspace"
    map_dir = root / "src" / "sentry_localization" / "maps" / "reality"
    map_dir.mkdir(parents=True)
    original_yaml = f"image: {map_dir / 'arena.pgm'}\nresolution: 0.05\n"
    (map_dir / "arena.yaml").write_text(original_yaml, encoding="utf-8")
    (map_dir / "arena.pgm").write_bytes(b"new-map")

    env = base_env(tmp_path)
    env["FAKE_ROOT"] = str(root)
    env["FAKE_BIN"] = "/usr/bin"
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
LAPTOP_WS="$FAKE_ROOT"
NUC_WS='~/ws with space/ITL_SentryNav'
remote_path() {
    local target="$1" expression="${target#*:}"
    HOME="$FAKE_HOME" /bin/bash -c "printf '%s' ${expression}"
}
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
scp_base() {
    local target="${!#}" destination source index last_index
    destination="$(remote_path "$target")"
    last_index=$#
    if [[ "$destination" == */ ]]; then
        mkdir -p "$destination"
        for ((index = 1; index < last_index; index++)); do
            source="${!index}"
            cp "$source" "$destination/$(basename "$source")"
        done
    else
        mkdir -p "$(dirname "$destination")"
        cp "$1" "$destination"
    fi
}
remote_ros_shell() { return 37; }
remote_map="$FAKE_HOME/ws with space/ITL_SentryNav/src/sentry_localization/maps/reality"
mkdir -p "$remote_map"
printf '%s\n' 'image: arena.pgm' 'resolution: 0.05' > "$remote_map/arena.yaml"
printf '%s' old-map > "$remote_map/arena.pgm"
set +e
cmd_deploy_map arena reality
status=$?
set -e
test "$status" = 37
test "$(cat "$remote_map/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_map/arena.pgm")" = old-map
test -z "$(find "$remote_map" -maxdepth 1 -name '.map_commit_*' -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_rollback_remote_rejects_unknown_backup_entry(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    target_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"new-map")
    backup_dir = target_dir / ".map_commit_arena_unknown"
    backup_dir.mkdir()
    (backup_dir / "manifest").write_text(
        "format=1\ntransaction_id=unknown\nstate=committed\nyaml_present=0\npgm_present=0\npcd_requested=0\npcd_present=0\n",
        encoding="ascii",
    )
    (backup_dir / "unexpected").write_bytes(b"must-preserve")

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
set +e
rollback_remote_map_pair '~/ws with space/maps' arena '' unknown
status=$?
set -e
test "$status" != 0
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.pgm")" = new-map
test -d "$remote_target/.map_commit_arena_unknown"
test -e "$remote_target/.map_commit_arena_unknown/unexpected"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_rollback_remote_rejects_backup_entry_with_newline(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    target_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"new-map")
    backup_dir = target_dir / ".map_commit_arena_newline"
    backup_dir.mkdir()
    (backup_dir / "manifest").write_text(
        "format=1\ntransaction_id=newline\nstate=committed\nyaml_present=0\npgm_present=0\npcd_requested=0\npcd_present=0\n",
        encoding="ascii",
    )
    (backup_dir / "arena.yaml\narena.pgm").write_bytes(b"must-preserve")

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
set +e
rollback_remote_map_pair '~/ws with space/maps' arena '' newline
status=$?
set -e
test "$status" != 0
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_target/arena.pgm")" = new-map
test -d "$remote_target/.map_commit_arena_newline"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_cleanup_remote_rejects_backup_entry_with_newline(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    target_dir.mkdir(parents=True)
    backup_dir = target_dir / ".map_commit_arena_newline-cleanup"
    backup_dir.mkdir()
    (backup_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (backup_dir / "arena.pgm").write_bytes(b"old-map")
    (backup_dir / "manifest").write_text(
        "format=1\ntransaction_id=newline-cleanup\nstate=committed\nyaml_present=1\npgm_present=1\npcd_requested=0\npcd_present=0\n",
        encoding="ascii",
    )
    (backup_dir / "arena.yaml\narena.pgm").write_bytes(b"must-preserve")

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
set +e
cleanup_remote_map_backup '~/ws with space/maps' arena newline-cleanup
status=$?
set -e
test "$status" != 0
backup="$FAKE_HOME/ws with space/maps/.map_commit_arena_newline-cleanup"
test -d "$backup"
test -e "$backup/manifest"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_commit_remote_signal_after_backup_uses_manifest_rollback(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    stage_dir = remote_home / "ws with space" / "stage"
    target_dir.mkdir(parents=True)
    stage_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"old-map")
    (stage_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage_dir / "arena.pgm").write_bytes(b"new-map")

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${3:-} == *'.map_commit_arena_signal/arena.yaml' ]]; then\n"
        "    /bin/mv \"$@\"\n"
        "    kill -TERM \"$PPID\"\n"
        "    exit 0\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_BIN"] = str(fake_bin)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
set +e
commit_remote_map_pair "$FAKE_HOME/ws with space/stage" "$FAKE_HOME/ws with space/maps" arena '' signal
status=$?
set -e
test "$status" = 143
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_target/arena.pgm")" = old-map
test -z "$(find "$remote_target" -maxdepth 1 -name '.map_commit_*' -print -quit)"
test -z "$(find "$FAKE_HOME/ws with space" -maxdepth 1 -name stage -print -quit)"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_commit_remote_preserves_replaced_staging_symlink_on_rollback(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    stage_dir = remote_home / "ws with space" / "stage"
    target_dir.mkdir(parents=True)
    stage_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"old-map")
    (stage_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage_dir / "arena.pgm").write_bytes(b"new-map")
    protected = remote_home / "protected-stage"
    protected.mkdir()

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${3:-} == *'.map_commit_arena_symlink-stage/arena.yaml' ]]; then\n"
        "    /bin/mv \"$@\"\n"
        "    rm -rf -- \"$STAGE_DIR\"\n"
        "    ln -s \"$PROTECTED_STAGE\" \"$STAGE_DIR\"\n"
        "    exit 0\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_BIN"] = str(fake_bin)
    env["STAGE_DIR"] = str(stage_dir)
    env["PROTECTED_STAGE"] = str(protected)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
set +e
commit_remote_map_pair "$FAKE_HOME/ws with space/stage" "$FAKE_HOME/ws with space/maps" arena '' symlink-stage
status=$?
set -e
test "$status" != 0
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_target/arena.pgm")" = old-map
test -L "$FAKE_HOME/ws with space/stage"
test -d "$FAKE_HOME/protected-stage"
test ! -e "$remote_target/.map_commit_arena_symlink-stage"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_commit_remote_keeps_replaced_staging_symlink_after_commit(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    stage_dir = remote_home / "ws with space" / "stage"
    target_dir.mkdir(parents=True)
    stage_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (target_dir / "arena.pgm").write_bytes(b"old-map")
    (stage_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage_dir / "arena.pgm").write_bytes(b"new-map")
    protected = remote_home / "protected-stage"
    protected.mkdir()

    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    fake_mv = fake_bin / "mv"
    fake_mv.write_text(
        "#!/bin/bash\n"
        "if [[ ${2:-} == *'/stage/arena.pgm' && ${3:-} == *'/maps/arena.pgm' ]]; then\n"
        "    /bin/mv \"$@\"\n"
        "    rm -rf -- \"$STAGE_DIR\"\n"
        "    ln -s \"$PROTECTED_STAGE\" \"$STAGE_DIR\"\n"
        "    exit 0\n"
        "fi\n"
        "exec /bin/mv \"$@\"\n",
        encoding="utf-8",
    )
    fake_mv.chmod(0o755)

    env = base_env(tmp_path)
    env["FAKE_BIN"] = str(fake_bin)
    env["STAGE_DIR"] = str(stage_dir)
    env["PROTECTED_STAGE"] = str(protected)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() {
    test "${2:-}" = "bash -s"
    PATH="$FAKE_BIN:${PATH}" HOME="$FAKE_HOME" /bin/bash -s
}
commit_remote_map_pair "$FAKE_HOME/ws with space/stage" "$FAKE_HOME/ws with space/maps" arena '' symlink-commit
remote_target="$FAKE_HOME/ws with space/maps"
test "$(cat "$remote_target/arena.yaml")" = $'image: arena.pgm\nresolution: 0.05'
test "$(cat "$remote_target/arena.pgm")" = new-map
test -L "$FAKE_HOME/ws with space/stage"
test -d "$FAKE_HOME/protected-stage"
backup="$remote_target/.map_commit_arena_symlink-commit"
test -f "$backup/manifest"
test "$(grep '^state=' "$backup/manifest")" = state=committed
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_cleanup_remote_map_backup_rejects_tampered_manifest_and_keeps_backup(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    target_dir.mkdir(parents=True)
    backup_dir = target_dir / ".map_commit_arena_cleanup"
    backup_dir.mkdir()
    (backup_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (backup_dir / "arena.pgm").write_bytes(b"old-map")
    (backup_dir / "manifest").write_text(
        "format=1\ntransaction_id=cleanup\nstate=committed\nyaml_present=1\npgm_present=1\npcd_requested=0\npcd_present=0\n",
        encoding="ascii",
    )
    (backup_dir / "unexpected").write_bytes(b"must-preserve")

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
set +e
cleanup_remote_map_backup '~/ws with space/maps' arena cleanup
status=$?
set -e
test "$status" != 0
backup="$FAKE_HOME/ws with space/maps/.map_commit_arena_cleanup"
test -d "$backup"
test -e "$backup/manifest"
test -e "$backup/unexpected"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_remote_backup_state_keeps_ssh_failures_as_unknown(tmp_path):
    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { return 42; }
set +e
remote_map_backup_state '~/ws with space/maps' arena ssh-failure
status=$?
set -e
test "$status" = 2
test "$REMOTE_MAP_BACKUP_STATE" = unknown
ssh_base() { printf '%s\n' malformed-output; }
set +e
remote_map_backup_state '~/ws with space/maps' arena malformed
status=$?
set -e
test "$status" = 2
test "$REMOTE_MAP_BACKUP_STATE" = unknown
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout


def test_commit_remote_rejects_target_directory_without_touching_pair(tmp_path):
    remote_home = tmp_path / "remote home"
    target_dir = remote_home / "ws with space" / "maps"
    stage_dir = remote_home / "ws with space" / "stage"
    target_dir.mkdir(parents=True)
    stage_dir.mkdir(parents=True)
    (target_dir / "arena.yaml").mkdir()
    (target_dir / "arena.pgm").write_bytes(b"old-map")
    (stage_dir / "arena.yaml").write_text(
        "image: arena.pgm\nresolution: 0.05\n", encoding="utf-8"
    )
    (stage_dir / "arena.pgm").write_bytes(b"new-map")

    env = base_env(tmp_path)
    script = r'''
set -euo pipefail
source ./nav.sh >/dev/null
ssh_base() { HOME="$FAKE_HOME" /bin/bash -s; }
set +e
commit_remote_map_pair "$FAKE_HOME/ws with space/stage" "$FAKE_HOME/ws with space/maps" arena '' target-dir
status=$?
set -e
test "$status" != 0
remote_target="$FAKE_HOME/ws with space/maps"
test -d "$remote_target/arena.yaml"
test "$(cat "$remote_target/arena.pgm")" = old-map
test ! -e "$remote_target/.map_commit_arena_target-dir"
test ! -e "$FAKE_HOME/ws with space/stage"
'''
    result = run_bash(script, env)

    assert result.returncode == 0, result.stderr or result.stdout
