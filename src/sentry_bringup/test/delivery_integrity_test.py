"""交付归档与 Git 权限，以及实体化来源声明的证据边界。"""

import copy
import json
from pathlib import Path
import stat
import subprocess
import sys
import tarfile

import pytest

sys.path.insert(0, str(Path(__file__).parents[3]/'scripts'))
import check_source_lock as lock
import freeze_workspace as freezer


def materialized_workspace(root):
    entries = []
    for path, (repository, subdirectory) in lock.EXPECTED_SOURCES.items():
        folder = root/path
        folder.mkdir(parents=True)
        (folder/'source.cpp').write_text('// 已冻结的源码\n')
        entries.append({'path': path, 'source_repository': '../'+repository,
                        'source_subdirectory': subdirectory, 'repository_head': 'a'*40,
                        'repository_dirty': False, 'source_dirty': False,
                        **lock.content_snapshot(folder)})
    data = {'schema_version': 2, 'file_mode_policy': lock.MODE_POLICY, 'sources': entries}
    (root/'SOURCE_LOCK.json').write_text(json.dumps(data))
    return data


def test_mount_execute_bits_do_not_leak_into_archive_or_git(tmp_path):
    root = tmp_path/'source'
    data = materialized_workspace(root)
    (root/'nav.sh').write_text('#!/bin/bash\nexit 0\n')
    (root/'README.md').write_text('交付说明\n')
    (root/'assets').mkdir()
    (root/'assets/config.xml').write_text('<配置/>\n')
    (root/'assets/map.pgm').write_bytes(b'P5\n1 1\n255\n\xfe')
    (root/'assets/library.so').write_bytes(b'\x7fELF\x00')
    for path in root.rglob('*'):
        if path.is_file():
            path.chmod(0o777)
    assert lock.verify(root, data)['通过']
    out = tmp_path/'frozen'
    manifest = freezer.freeze(root, out)
    restored = tmp_path/'restored'
    restored.mkdir()
    with tarfile.open(out/'source.tar.gz') as archive:
        modes = {member.name: member.mode for member in archive.getmembers()}
        assert modes['nav.sh'] == 0o755
        assert all(mode == 0o644 for name, mode in modes.items() if name != 'nav.sh')
        archive.extractall(restored)
    assert freezer.verify_directory(restored, manifest)['通过']
    subprocess.run(['git', 'init', '-q', str(restored)], check=True)
    subprocess.run(['git', '-C', str(restored), 'add', '-A'], check=True)
    rows = subprocess.check_output(['git', '-C', str(restored), 'ls-files', '--stage'], text=True).splitlines()
    executable = [line.split('\t')[1] for line in rows if line.startswith('100755 ')]
    assert executable == ['nav.sh']
    restored_lock = json.loads((restored/'SOURCE_LOCK.json').read_text())
    assert all(entry['executable_bits'] == 0 for source in restored_lock['sources']
               for entry in source['files'].values())
    (restored/'README.md').chmod(0o755)
    checked = freezer.verify_directory(restored, manifest)
    assert not checked['通过'] and checked['执行位差异'] == ['README.md']
    (restored/'README.md').chmod(0o644)
    (restored/'nav.sh').chmod(0o644)
    assert freezer.verify_directory(restored, manifest)['执行位差异'] == ['nav.sh']
    assert stat.S_IMODE((restored/'assets/map.pgm').stat().st_mode) == 0o644


def test_materialized_head_and_dirty_are_explicitly_unverified_declarations(tmp_path):
    data = materialized_workspace(tmp_path)
    data['sources'][0].update(repository_head='b'*40, repository_dirty=True, source_dirty=True)
    result = lock.verify(tmp_path, data)
    assert result['通过'] and not result['来源声明全部核验']
    assert all(row['内容已核验'] for row in result['条目'])
    assert all(not row['来源HEAD已核验'] and not row['dirty已核验'] for row in result['条目'])


def test_delivery_snapshot_detects_changes_to_provenance_declarations(tmp_path):
    root = tmp_path/'workspace'
    data = materialized_workspace(root)
    manifest = freezer.freeze(root, tmp_path/'frozen')
    data['sources'][0]['repository_head'] = 'b'*40
    (root/'SOURCE_LOCK.json').write_text(json.dumps(data))
    assert lock.verify(root, data)['通过']
    checked = freezer.verify_directory(root, manifest)
    assert not checked['通过'] and checked['差异'] == ['SOURCE_LOCK.json']


@pytest.mark.parametrize('field,value', [('repository_head', '不是提交哈希'),
    ('repository_head', None), ('repository_dirty', 'false'), ('source_dirty', None)])
def test_materialized_provenance_still_requires_well_formed_declarations(tmp_path, field, value):
    data = materialized_workspace(tmp_path)
    data['sources'][0][field] = value
    assert not lock.verify(tmp_path, data)['通过']


def linked_workspace(root):
    root.mkdir()
    repositories = set()
    for path, (repository, subdirectory) in lock.EXPECTED_SOURCES.items():
        source = root.parent/repository/subdirectory
        source.mkdir(parents=True)
        (source/'source.cpp').write_text('// 上游源码\n')
        target = root/path
        target.parent.mkdir(parents=True, exist_ok=True)
        target.symlink_to(source, target_is_directory=True)
        repositories.add(root.parent/repository)
    for repository in repositories:
        subprocess.run(['git', 'init', '-q', str(repository)], check=True)
        subprocess.run(['git', '-C', str(repository), 'add', '-A'], check=True)
        subprocess.run(['git', '-C', str(repository), '-c', 'user.name=来源测试',
                        '-c', 'user.email=test@example.invalid', '-c', 'commit.gpgsign=false',
                        'commit', '-qm', '测试来源'], check=True)
    return lock.generate(root)


@pytest.mark.parametrize('change', ['head', 'repository_dirty', 'source_dirty', 'content'])
def test_linked_source_checks_observed_git_state_separately_from_content(tmp_path, change):
    root = tmp_path/'workspace'
    data = linked_workspace(root)
    passed = lock.verify(root, data)
    assert passed['通过'] and passed['来源声明全部核验']
    original = copy.deepcopy(data)
    if change == 'head':
        data['sources'][0]['repository_head'] = 'b'*40
    elif change in ('repository_dirty', 'source_dirty'):
        data['sources'][0][change] = True
    else:
        (root/data['sources'][0]['path']/'source.cpp').write_text('// 未登记的源码改动\n')
    result = lock.verify(root, data)
    assert not result['通过']
    if change != 'content':
        assert all(row['内容已核验'] for row in result['条目'])
        assert lock.verify(root, original)['通过']
