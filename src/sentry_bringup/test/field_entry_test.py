"""新车入口、持久 DDS 和机器可读来源锁的失败行为。"""

import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
import xml.etree.ElementTree as ET

import pytest
import yaml

REPO = Path(__file__).parents[3]
sys.path.insert(0, str(REPO/'scripts'))


def load(name):
    spec = importlib.util.spec_from_file_location(name, REPO/'scripts'/(name+'.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


trial = load('new_sentry_trial')
dds = load('fastdds_profile')
lock = load('check_source_lock')
freezer = load('freeze_workspace')


@pytest.mark.parametrize('world,radius', [('', .42), ('../escape', .42),
    ('trial_ok', 0.0), ('trial_ok', -.1), ('trial_ok', float('nan')),
    ('trial_ok', float('inf')), ('trial_ok', float('-inf'))])
def test_new_vehicle_rejects_implicit_or_invalid_configuration(tmp_path, world, radius):
    with pytest.raises(ValueError):
        trial.make_plan('mapping', world, radius, '/dev/gimbal', tmp_path)


def test_explicit_map_stem_does_not_require_historical_trial_prefix(tmp_path):
    plan = trial.make_plan('mapping', 'lab_20261024', .42, '/dev/gimbal', tmp_path)
    assert plan['配置']['world'] == 'lab_20261024'


def test_new_vehicle_requires_radius_from_yaml_or_cli():
    result = subprocess.run([sys.executable, str(REPO/'scripts/new_sentry_trial.py'),
                             'mapping', '--world', 'trial_new', '--dry-run'],
                            capture_output=True, text=True, timeout=35)
    assert result.returncode == 1 and not result.stdout
    assert 'Explicit finite positive robot_radius required' in result.stderr


@pytest.mark.parametrize('mode', ['mapping', 'navigation'])
@pytest.mark.parametrize('policy', ['legacy', 'reject_adhesion', 'strict'])
def test_trial_records_and_launches_selected_mid360_quality_rule(tmp_path, mode, policy):
    if mode == 'navigation':
        map_pair(tmp_path)
    plan = trial.make_plan(mode, 'trial_new', .42, '/dev/gimbal', tmp_path,
                           mid360_tag_filter=policy)
    assert plan['配置']['mid360_tag_filter'] == policy
    assert 'mid360_tag_filter:='+policy in plan['启动']
    assert plan['配置']['mid360_self_filter'] == 'chassis_520_near'
    assert 'mid360_self_filter:=chassis_520_near' in plan['启动']


def test_mid360_quality_cli_default_override_and_typo():
    command = [sys.executable, str(REPO/'scripts/new_sentry_trial.py'), 'mapping',
               '--world', 'trial_quality_cli_test', '--robot-radius', '.42', '--dry-run']
    for options, expected in [([], 'strict'), (['--mid360-tag-filter', 'legacy'], 'legacy')]:
        result = subprocess.run(command+options, text=True, capture_output=True)
        assert result.returncode == 0, result.stderr
        assert json.loads(result.stdout)['配置']['mid360_tag_filter'] == expected
    result = subprocess.run(command+['--mid360-tag-filter', 'strcit'], text=True, capture_output=True)
    assert result.returncode == 2
    assert 'invalid choice' in result.stderr


@pytest.mark.parametrize('mode', ['mapping', 'navigation'])
@pytest.mark.parametrize('profile', ['configured', 'off', 'chassis_520', 'chassis_520_near'])
def test_trial_records_and_launches_selected_self_filter(tmp_path, mode, profile):
    if mode == 'navigation':
        map_pair(tmp_path)
    plan = trial.make_plan(mode, 'trial_new', .22, '/dev/gimbal', tmp_path,
                          mid360_self_filter=profile)
    assert plan['配置']['mid360_self_filter'] == profile
    assert 'mid360_self_filter:='+profile in plan['启动']
    assert plan['配置']['lidar_mount'] == 'inverted_520'


def test_self_filter_cli_default_overrides_and_invalid_value():
    command = [sys.executable, str(REPO/'scripts/new_sentry_trial.py'), 'mapping',
               '--world', 'trial_self_filter_cli_test', '--robot-radius', '.22', '--dry-run']
    for options, expected in [([], 'chassis_520_near'), (['--mid360-self-filter', 'off'], 'off'),
                              (['--mid360-self-filter', 'chassis_520'], 'chassis_520'),
                              (['--mid360-self-filter', 'configured'], 'configured'),
                              (['--mid360-self-filter', 'chassis_520_near'], 'chassis_520_near')]:
        result = subprocess.run(command+options, text=True, capture_output=True)
        assert result.returncode == 0, result.stderr
        plan = json.loads(result.stdout)
        assert plan['配置']['mid360_self_filter'] == expected
        # dry-run 展示真实执行形态（planned_entry + bundle 占位），不回放 legacy launch 参数；
        # self_filter 由编译后的固定计划消费，见 plan['运行计划']。
        assert plan['启动'][3] == 'planned_entry.launch.py'
        assert 'bundle:=<dry-run未物化>' in plan['启动']
        assert plan['配置']['robot_radius'] == '0.22'
    result = subprocess.run(command+['--mid360-self-filter', 'unknown'], text=True, capture_output=True)
    assert result.returncode == 2


def map_pair(root):
    directory = root/'install/sentry_localization/share/sentry_localization/maps/reality'
    directory.mkdir(parents=True)
    (directory/'trial_new.yaml').write_text(yaml.safe_dump({
        'image': 'trial_new.pgm', 'resolution': 0.05, 'origin': [0, 0, 0],
        'negate': 0, 'free_thresh': 0.196, 'occupied_thresh': 0.65}))
    (directory/'trial_new.pgm').write_bytes(b'P5\n1 1\n255\n\xfe')
    return directory


@pytest.mark.parametrize('radius', [.10, .25, .41])
def test_new_map_and_same_radius_are_enforced(tmp_path, radius):
    with pytest.raises(ValueError):
        trial.make_plan('navigation', 'trial_new', radius, '/dev/gimbal', tmp_path)
    map_pair(tmp_path)
    with pytest.raises(ValueError):
        trial.make_plan('mapping', 'trial_new', radius, '/dev/gimbal', tmp_path)
    plan = trial.make_plan('navigation', 'trial_new', radius, '/dev/gimbal', tmp_path)
    assert plan['配置']['startup_inhibit'] == 'true'
    assert plan['配置']['lidar_mount'] == 'inverted_520'
    assert plan['配置']['legacy_nav_validation'] == 'true'
    assert plan['配置']['start_legacy_decision'] == 'false'
    assert plan['配置']['use_odin'] == 'false'
    assert plan['配置']['robot_radius'] == str(radius)
    assert plan['配置']['robot_radius'] == plan['预检'][plan['预检'].index('--required-radius')+1]
    assert '--startup-held' in plan['预检']


@pytest.mark.parametrize('broken', ['metadata', 'pixels', 'resolution', 'origin'])
def test_navigation_rejects_unusable_map_content(tmp_path, broken):
    directory = map_pair(tmp_path)
    config = yaml.safe_load((directory/'trial_new.yaml').read_text())
    if broken == 'metadata':
        del config['origin']
    elif broken == 'pixels':
        (directory/'trial_new.pgm').write_bytes(b'P5\n2 1\n255\n\xfe')
    elif broken == 'resolution':
        config['resolution'] = float('nan')
    else:
        config['origin'] = [0, 0]
    (directory/'trial_new.yaml').write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError):
        trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)


@pytest.mark.parametrize('absolute', [False, True])
def test_navigation_rejects_external_image_with_same_filename(tmp_path, absolute):
    directory = map_pair(tmp_path)
    external = tmp_path/'external/trial_new.pgm'
    external.parent.mkdir()
    external.write_bytes(b'P5\n1 1\n255\n\x00')
    config = yaml.safe_load((directory/'trial_new.yaml').read_text())
    config['image'] = str(external) if absolute else os.path.relpath(external, directory)
    (directory/'trial_new.yaml').write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match='未指向部署的 PGM|越界'):
        trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)


def test_navigation_accepts_only_same_workspace_map_install_links(tmp_path):
    directory = map_pair(tmp_path)
    source = tmp_path/'src/sentry_localization/maps/reality'
    source.mkdir(parents=True)
    for path in directory.iterdir():
        target = source/path.name
        target.write_bytes(path.read_bytes())
        path.unlink()
        path.symlink_to(target)
    plan = trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)
    assert plan['地图']['image_resolved'] == str(source/'trial_new.pgm')
    trial.verify_planned_map(plan)
    external = tmp_path/'outside.pgm'
    external.write_bytes(b'P5\n1 1\n255\n\xfe')
    (source/'trial_new.pgm').unlink()
    (source/'trial_new.pgm').symlink_to(external)
    with pytest.raises(ValueError, match='越界'):
        trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)


def test_navigation_refuses_map_replacement_during_preflight(tmp_path):
    directory = map_pair(tmp_path)
    plan = trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)
    (directory/'trial_new.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
    with pytest.raises(ValueError, match='发生变化'):
        trial.verify_planned_map(plan)


def test_navigation_rejects_ambiguous_duplicate_image_fields(tmp_path):
    directory = map_pair(tmp_path)
    external = tmp_path/'trial_new.pgm'
    external.write_bytes(b'P5\n1 1\n255\n\x00')
    path = directory/'trial_new.yaml'
    path.write_text('image: '+str(external)+'\n'+path.read_text())
    with pytest.raises(ValueError, match='YAML 字段重复'):
        trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)


def test_navigation_rejects_localization_map_from_another_overlay(tmp_path, monkeypatch):
    import ament_index_python.packages
    monkeypatch.setattr(ament_index_python.packages, 'get_package_prefix',
                        lambda package: str(REPO/'install'/package) if package == 'sentry_bringup'
                        else str(tmp_path/'other_install/sentry_localization'))
    with pytest.raises(RuntimeError, match='sentry_localization'):
        trial.ros_guard_and_release()


@pytest.mark.parametrize('case', ['failed', 'passed', 'map_changed'])
def test_navigation_never_releases_hold_before_successful_readiness(tmp_path, monkeypatch, case):
    passed = case != 'failed'
    map_pair(tmp_path)
    binary = tmp_path/'bin'
    binary.mkdir()
    (binary/'ros2').write_text('''#!/usr/bin/env python3
+import json,os,signal,sys,time
+from pathlib import Path
+if sys.argv[1]=='launch':
+    signal.signal(signal.SIGINT,lambda *_:sys.exit(0))
+    while True:time.sleep(.02)
+else:
+    value=os.environ['TRIAL_TEST_PASS']=='1'
+    if os.environ.get('TRIAL_TEST_SWAP'):
+        Path(os.environ['TRIAL_TEST_SWAP']).write_bytes(b'P5'+bytes([10])+b'1 1'+bytes([10])+b'255'+bytes([10,0]))
+    Path(sys.argv[sys.argv.index('--output')+1]).write_text(json.dumps({'软件预检通过':value,
+        '检查':[{'项目':'输入新鲜度','通过':value,'详情':{'实际':value,'要求':True}}]}))
+    sys.exit(0 if value else 1)
+'''.replace('\n+', '\n'))
    (binary/'ros2').chmod(0o755)
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setenv('TRIAL_TEST_PASS', '1' if passed else '0')
    if case == 'map_changed':
        monkeypatch.setenv('TRIAL_TEST_SWAP', str(
            tmp_path/'install/sentry_localization/share/sentry_localization/maps/reality/trial_new.pgm'))
    else:
        monkeypatch.delenv('TRIAL_TEST_SWAP', raising=False)
    calls = []
    def guard(release=False, **options):
        calls.append(release)
        if release:
            reports = list(tmp_path.glob('readiness_*.json'))
            assert any(json.loads(path.read_text())['软件预检通过'] for path in reports)
            os.kill(os.getpid(), signal.SIGINT)
    monkeypatch.setattr(trial, 'ros_guard_and_release', guard)
    plan = trial.make_plan('navigation', 'trial_new', .41, '/dev/gimbal', tmp_path)
    # A test-only frozen budget; the production API must not infer defaults.
    plan['application'] = yaml.safe_load(
        (Path(__file__).parent/'fixtures/application_test.yaml').read_text())
    code = trial.run_plan(plan, 'navigation', tmp_path, .5)
    released = case == 'passed'
    assert calls == ([False, True] if released else [False])
    assert (code == 0) is released
    report = json.loads((tmp_path/'trial.json').read_text())
    assert report['启动保持已解除'] is released
    if case == 'map_changed':
        assert report['预检通过'] and '地图文件' in report['错误']


def test_dds_profile_is_persistent_and_covers_expected_ports(tmp_path, monkeypatch):
    monkeypatch.setenv('XDG_STATE_HOME', str(tmp_path/'state'))
    path = dds.generate('192.168.8.117', 12, participants=3)
    assert path.is_relative_to(tmp_path/'state')
    tree = ET.parse(path)
    assert [int(node.text) for node in tree.findall('.//{'+dds.NAMESPACE+'}port')] == [10410, 10412, 10414]
    text = dds.describe(path)
    assert '192.168.8.117' in text and 'SHA256' in text and str(path) in text


@pytest.mark.parametrize('peer,domain', [('bad host', 0), ('239.255.0.1', 0), ('0.0.0.0', 0),
    ('127.0.0.1', -1), ('127.0.0.1', 233), ('127.0.0.1', 232)])
def test_invalid_dds_configuration_fails(peer, domain, tmp_path):
    with pytest.raises(ValueError):
        dds.generate(peer, domain, output=tmp_path/'bad.xml')
    assert not (tmp_path/'bad.xml').exists()


def test_missing_dds_profile_fails_before_rviz_launch(tmp_path, monkeypatch):
    monkeypatch.setenv('DISPLAY', ':0')
    for name in ('SENTRY_DDS_PEER', 'SENTRY_DDS_PROFILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
                 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        monkeypatch.delenv(name, raising=False)
    result = subprocess.run(['bash', str(REPO/'nav.sh'), 'local-rviz', 'true',
                             '--dds-profile', str(tmp_path/'gone.xml')], capture_output=True, text=True)
    assert result.returncode != 0
    assert 'DDS profile' in result.stdout+result.stderr


def materialized_lock(root):
    entries = []
    for path, (repository, subdirectory) in lock.EXPECTED_SOURCES.items():
        folder = root/path
        folder.mkdir(parents=True)
        (folder/'source.txt').write_text('锁定内容\n')
        entries.append({'path': path, 'source_repository': '../'+repository,
                        'source_subdirectory': subdirectory, 'repository_head': 'a'*40,
                        'repository_dirty': False, 'source_dirty': False,
                        **lock.content_snapshot(folder)})
    return {'schema_version': 2, 'file_mode_policy': lock.MODE_POLICY, 'sources': entries}


def test_empty_missing_duplicate_and_changed_source_locks_fail(tmp_path):
    data = materialized_lock(tmp_path)
    assert lock.verify(tmp_path, data)['通过']
    assert not lock.verify(tmp_path, {'schema_version': 1, 'sources': []})['通过']
    assert not lock.verify(tmp_path, dict(data, sources=data['sources'][:-1]))['通过']
    assert not lock.verify(tmp_path, dict(data, sources=data['sources']+[data['sources'][0]]))['通过']
    (tmp_path/'src/Messages/source.txt').write_text('未审查的新内容\n')
    assert not lock.verify(tmp_path, data)['通过']
    (tmp_path/'src/Messages/source.txt').unlink()
    assert not lock.verify(tmp_path, data)['通过']


def test_native_fastrtps_accepts_generated_profile(tmp_path, monkeypatch):
    path = dds.generate('127.0.0.1', 204, participants=4, output=tmp_path/'native.xml')
    monkeypatch.setenv('ROS_DOMAIN_ID', '204')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('RMW_IMPLEMENTATION', 'rmw_fastrtps_cpp')
    monkeypatch.setenv('FASTRTPS_DEFAULT_PROFILES_FILE', str(path))
    monkeypatch.setenv('FASTDDS_DEFAULT_PROFILES_FILE', str(path))
    code = 'import rclpy; rclpy.init(); n=rclpy.create_node("dds_profile_test"); n.destroy_node(); rclpy.shutdown()'
    result = subprocess.run([sys.executable, '-c', code], capture_output=True, text=True, timeout=8)
    assert result.returncode == 0, result.stderr
    assert 'XMLPARSER Error' not in result.stderr+result.stdout


def test_frozen_archive_reconstructs_source_and_detects_tampering(tmp_path):
    source = tmp_path/'workspace'
    data = materialized_lock(source)
    (source/'SOURCE_LOCK.json').write_text(json.dumps(data))
    output = tmp_path/'frozen'
    manifest = freezer.freeze(source, output)
    restored = tmp_path/'restored'
    restored.mkdir()
    with tarfile.open(output/'source.tar.gz') as archive:
        assert all(member.isfile() for member in archive.getmembers())
        archive.extractall(restored)
    assert freezer.verify_directory(restored, manifest)['通过']
    (restored/'src/Messages/source.txt').write_text('意外修改\n')
    assert not freezer.verify_directory(restored, manifest)['通过']
    with pytest.raises(FileExistsError):
        freezer.freeze(source, output)


def test_explicit_dds_option_overrides_stale_inherited_profile(tmp_path):
    script = '''
source ./nav.sh help >/dev/null
export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/old_missing_profile.xml
unset SENTRY_DDS_PEER SENTRY_DDS_PROFILE FASTDDS_DEFAULT_PROFILES_FILE
cmd_local_rviz false navigation false --dds-peer 192.168.8.117
'''
    result = subprocess.run(['bash', '-c', script], cwd=REPO, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout+result.stderr


def test_overlay_alias_accepts_same_install_but_rejects_other_tree(tmp_path, monkeypatch):
    actual = tmp_path/'real'
    installed = actual/'install/sentry_bringup'
    installed.mkdir(parents=True)
    alias = tmp_path/'alias'
    alias.symlink_to(actual, target_is_directory=True)
    monkeypatch.setattr(trial, 'REPO', actual)
    trial.verify_install_prefix('sentry_bringup', alias/'install/sentry_bringup')
    with pytest.raises(RuntimeError, match='overlay'):
        trial.verify_install_prefix('sentry_bringup', tmp_path/'other/install/sentry_bringup')
