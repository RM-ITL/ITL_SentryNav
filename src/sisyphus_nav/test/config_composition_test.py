"""Generated runtime profiles cannot drift; merge rules retain ROS parameter types."""
import importlib.util
from pathlib import Path

import pytest

PACKAGE = Path(__file__).parents[1]
spec = importlib.util.spec_from_file_location('compose_nav2', PACKAGE/'scripts/compose_nav2_params.py')
compose = importlib.util.module_from_spec(spec)
spec.loader.exec_module(compose)


@pytest.mark.parametrize('profile', list(compose.PROFILES))
def test_runtime_profile_matches_typed_sources(profile):
    expected, sources = compose.compose(profile)
    actual = compose.read(PACKAGE/'config'/compose.OUTPUTS[profile])
    assert compose.typed_equal(actual, expected)
    assert sources


def test_lists_replace_and_source_tracks_override():
    result, sources = {}, {}
    compose.merge(result, {'node': {'plugins': ['a','b'], 'rate': 5.0}}, sources, 'common')
    compose.merge(result, {'node': {'plugins': ['c']}}, sources, 'scene')
    assert result == {'node': {'plugins': ['c'], 'rate': 5.0}}
    assert sources == {'node.plugins': 'scene', 'node.rate': 'common'}
    assert not compose.typed_equal({'a': 1}, {'a': True})
    assert not compose.typed_equal({'a': 1.0}, {'a': 1})


def test_duplicate_keys_and_mapping_type_changes_rejected(tmp_path):
    path = tmp_path/'bad.yaml'
    path.write_text('node:\n  rate: 1\n  rate: 2\n')
    with pytest.raises(ValueError):compose.read(path)
    with pytest.raises(ValueError):compose.merge({'node': []}, {'node': {'rate': 1}}, {}, 'scene')
    with pytest.raises(ValueError):compose.merge({'node': {}}, {'node': []}, {}, 'scene')


def test_check_rejects_stale_runtime_and_write_restores_it(tmp_path):
    import shutil
    import subprocess
    import sys
    import yaml
    workspace = tmp_path/'workspace with spaces'
    package = workspace/'src/sisyphus_nav'
    shutil.copytree(PACKAGE.parents[1]/'config', workspace/'config')
    for directory in ('config', 'scripts'):
        shutil.copytree(PACKAGE/directory, package/directory)
    output = package/'config/nav2_params_terrain_static.yaml'
    data = yaml.safe_load(output.read_text())
    data['controller_server']['ros__parameters']['controller_frequency'] = 999.0
    output.write_text(yaml.safe_dump(data))
    command = [sys.executable, str(package/'scripts/compose_nav2_params.py')]
    import os
    env = dict(os.environ, PYTHONPATH=str(PACKAGE.parent/'sentry_config'))
    assert subprocess.run(command+['--check'], capture_output=True, env=env).returncode == 1
    assert subprocess.run(command+['--write'], capture_output=True, env=env).returncode == 0
    assert subprocess.run(command+['--check'], capture_output=True, env=env).returncode == 0
    assert compose.typed_equal(compose.read(output), compose.compose('terrain_static')[0])
