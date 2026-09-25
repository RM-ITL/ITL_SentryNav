"""从真实 PGM 拉取、编辑到部署的外部行为，远端在临时目录中替代。"""

import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO/'scripts'))
from map_edit import prepare
from map_validation import validate_map_content


def write_map(directory, name='lab', pixels=b'\x00\xfe\xcd\xfe'):
    directory.mkdir(parents=True, exist_ok=True)
    (directory/(name+'.pgm')).write_bytes(b'P5\n2 2\n255\n'+pixels)
    path = directory/(name+'.yaml')
    path.write_text(yaml.safe_dump({'image': name+'.pgm', 'resolution': .05,
        'origin': [-1., -2., 0.], 'negate': 0, 'free_thresh': .196,
        'occupied_thresh': .65, 'mode': 'trinary'}))
    return path


@pytest.fixture
def remote(tmp_path):
    local = tmp_path/'local workspace'
    saved = tmp_path/'remote saved'
    workspace = tmp_path/"remote workspace ' literal $(no_execution)"
    local.mkdir(); saved.mkdir(); workspace.mkdir()
    env = os.environ.copy()
    env.update(FAKE_LOCAL=str(local), FAKE_SAVED=str(saved), FAKE_WS=str(workspace),
               FAKE_LOG=str(tmp_path/'remote_actions'), PYTHONDONTWRITEBYTECODE='1')
    prelude = r'''
set -euo pipefail
source ./nav.sh
LAPTOP_WS="$FAKE_LOCAL"
NUC_WS="$FAKE_WS"
remote_path_expr() {
    case "$1" in
        '~') shell_quote "$FAKE_SAVED" ;;
        '~/'*) shell_quote "$FAKE_SAVED/${1:2}" ;;
        *) shell_quote "$1" ;;
    esac
}
ssh_base() {
    printf '%s\n' ssh >> "$FAKE_LOG"
    /bin/bash -s
}
remote_ros_shell() {
    printf '%s\n' "$1" >> "$FAKE_LOG"
    return "${FAKE_BUILD_EXIT:-0}"
}
scp_base() {
    local first="$1" last="${!#}" expression destination index
    if [[ "$first" == *:* ]]; then
        expression="${first#*:}"
        destination="$(/bin/bash -c "printf '%s' $expression")"
        cp -- "$destination" "$2"
    else
        expression="${last#*:}"
        destination="$(/bin/bash -c "printf '%s' $expression")"
        for (( index=1; index<$#; index++ )); do
            cp -- "${!index}" "$destination"
        done
    fi
}
'''
    def run(body):
        return subprocess.run(['bash', '-c', prelude+'\n'+body], cwd=REPO, env=env,
                              text=True, capture_output=True, timeout=30)
    return local, saved, workspace, env, run


def test_saved_map_can_be_installed_under_new_name_without_moving_original(remote):
    local, saved, workspace, env, run = remote
    original = write_map(saved)
    before = {p.name:p.read_bytes() for p in saved.iterdir()}
    result = run('nav_main activate-slam lab --as trial_lab --workspace "$FAKE_WS"')
    assert result.returncode == 0, result.stdout+result.stderr
    assert {p.name:p.read_bytes() for p in saved.iterdir()} == before
    installed_source = workspace/'src/sentry_localization/maps/reality/trial_lab.yaml'
    assert yaml.safe_load(installed_source.read_text())['image'] == 'trial_lab.pgm'
    assert installed_source.with_suffix('.pgm').read_bytes() == original.with_suffix('.pgm').read_bytes()
    assert 'colcon build --symlink-install --packages-select sentry_localization' in Path(env['FAKE_LOG']).read_text()


def test_pull_edit_push_uses_edited_pixels_and_preserves_originals(remote):
    local, saved, workspace, env, run = remote
    original = write_map(saved)
    original_bytes = original.with_suffix('.pgm').read_bytes()
    edit_dir = local/"edit ' folder $(literal)"
    result = run('nav_main pull-slam lab --workspace "$FAKE_WS" --output '+shlex.quote(str(edit_dir)))
    assert result.returncode == 0, result.stdout+result.stderr
    assert (edit_dir/'.original/lab.pgm').read_bytes() == original_bytes
    write_map(edit_dir, pixels=b'\x00\x00\xcd\xfe')
    edited_yaml = edit_dir/'lab.yaml'
    edited_bytes = edited_yaml.with_suffix('.pgm').read_bytes()
    result = run('nav_main deploy-map trial_lab_edited --workspace "$FAKE_WS" --from '+shlex.quote(str(edited_yaml)))
    assert result.returncode == 0, result.stdout+result.stderr
    deployed = workspace/'src/sentry_localization/maps/reality/trial_lab_edited.yaml'
    assert deployed.with_suffix('.pgm').read_bytes() == edited_bytes != original_bytes
    expected = yaml.safe_load(original.read_text())
    expected['image'] = 'trial_lab_edited.pgm'
    assert yaml.safe_load(deployed.read_text()) == expected
    assert original.with_suffix('.pgm').read_bytes() == original_bytes
    assert (edit_dir/'.original/lab.pgm').read_bytes() == original_bytes
    assert edited_yaml.with_suffix('.pgm').read_bytes() == edited_bytes
    assert not (local/'src/sentry_localization/maps/reality/trial_lab_edited.yaml').exists()


def test_pull_deployed_map_and_refuse_to_overwrite_edit_directory(remote):
    local, saved, workspace, env, run = remote
    write_map(saved, pixels=b'\x00\xfe\xcd\xfe')
    deployed = write_map(workspace/'src/sentry_localization/maps/reality', pixels=b'\xfe\x00\xcd\xfe')
    edit_dir = local/'edit'
    command = 'nav_main pull-slam lab --source deployed --workspace "$FAKE_WS" --output '+shlex.quote(str(edit_dir))
    result = run(command)
    assert result.returncode == 0, result.stdout+result.stderr
    assert (edit_dir/'lab.pgm').read_bytes() == deployed.with_suffix('.pgm').read_bytes()
    (edit_dir/'keep-edits').write_text('user work')
    result = run(command)
    assert result.returncode != 0
    assert '未覆盖' in result.stdout+result.stderr
    assert (edit_dir/'keep-edits').read_text() == 'user work'


def test_edited_deployment_rolls_back_when_map_installation_fails(remote):
    local, saved, workspace, env, run = remote
    previous = write_map(workspace/'src/sentry_localization/maps/reality', 'trial_lab')
    before = (previous.read_bytes(), previous.with_suffix('.pgm').read_bytes())
    edited = write_map(local/'edit', pixels=b'\xfe\xfe\xcd\x00')
    env['FAKE_BUILD_EXIT'] = '37'
    result = run('nav_main deploy-map trial_lab --workspace "$FAKE_WS" --from '+shlex.quote(str(edited)))
    assert result.returncode == 37, result.stdout+result.stderr
    assert (previous.read_bytes(), previous.with_suffix('.pgm').read_bytes()) == before
    assert edited.is_file()


@pytest.mark.parametrize('failure', ['cropped', 'origin', 'resolution', 'free_thresh', 'corrupt'])
@pytest.mark.parametrize('dry_run', [False, True])
def test_bad_edits_fail_before_connecting_to_remote(remote, failure, dry_run):
    local, saved, workspace, env, run = remote
    edited = write_map(local/'edit')
    write_map(edited.parent/'.original')
    if failure == 'cropped':
        edited.with_suffix('.pgm').write_bytes(b'P5\n1 2\n255\n\x00\xfe')
    elif failure == 'corrupt':
        edited.with_suffix('.pgm').write_bytes(b'P5\n2 2\n255\n\x00')
    else:
        config = yaml.safe_load(edited.read_text())
        config[failure] = [0.,0.,0.] if failure == 'origin' else .25
        edited.write_text(yaml.safe_dump(config))
    result = run('nav_main deploy-map trial_lab --workspace "$FAKE_WS" --from '
                 +shlex.quote(str(edited))+(' --dry-run' if dry_run else ''))
    assert result.returncode != 0
    assert not Path(env['FAKE_LOG']).exists()
    if dry_run:
        assert not (local/'tmp').exists()


def test_selected_yaml_resolves_its_image_and_dry_run_is_read_only(tmp_path):
    source = write_map(tmp_path/'input', 'original')
    selected = source.with_name('selection.yaml')
    source.rename(selected)
    before = {p:p.read_bytes() for p in selected.parent.iterdir()}
    result = subprocess.run(['bash', str(REPO/'nav.sh'), 'deploy-map', 'trial_new',
                             '--from', str(selected), '--dry-run'], text=True, capture_output=True)
    assert result.returncode == 0, result.stdout+result.stderr
    assert 'original.pgm' in result.stdout
    assert {p:p.read_bytes() for p in selected.parent.iterdir()} == before
    output = tmp_path/'stage'; output.mkdir()
    prepare(selected, 'trial_new', output)
    assert validate_map_content(output/'trial_new.yaml')['width'] == 2


def test_map_listing_distinguishes_saved_source_and_installed_files(remote):
    local, saved, workspace, env, run = remote
    write_map(saved, 'lab')
    source = write_map(workspace/'src/sentry_localization/maps/reality', 'trial_lab')
    installed = workspace/'install/sentry_localization/share/sentry_localization/maps/reality'
    installed.mkdir(parents=True)
    for p in [source, source.with_suffix('.pgm')]:
        shutil.copy2(p, installed/p.name)
    (saved/'incomplete.yaml').write_text('image: missing.pgm\n')
    result = run('nav_main maps --workspace "$FAKE_WS"')
    assert result.returncode == 0, result.stdout+result.stderr
    assert 'lab\t齐全\t—\t—' in result.stdout
    assert 'trial_lab\t—\t齐全\t与源码一致' in result.stdout
    assert 'incomplete\t不完整' in result.stdout


def test_mapping_refuses_name_of_saved_but_uninstalled_map(tmp_path, monkeypatch):
    from new_sentry_trial import make_plan
    saved = tmp_path/'saved'
    original = write_map(saved, 'trial_uninstalled')
    monkeypatch.setattr(Path, 'home', classmethod(lambda cls: saved))
    with pytest.raises(ValueError, match='已有文件'):
        make_plan('mapping', 'trial_uninstalled', .12, '/dev/gimbal', root=tmp_path/'workspace')
    assert original.is_file()
