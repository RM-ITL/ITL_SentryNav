"""P3b R2: snapshot-based Nav2 generation equals factory artifacts and freezes bytes."""
from pathlib import Path
import sys

import pytest

PACKAGE = Path(__file__).parents[1]
ROOT = PACKAGE.parents[1]
sys.path.insert(0, str(PACKAGE))
from sentry_config import nav2gen
from sentry_config.core import load_yaml, typed_equal
from sentry_config.plan import InputSnapshot

SOURCES = ROOT / 'config'
ARTIFACTS = ROOT / 'src/sisyphus_nav/config'
MAPPING = ROOT / 'src/sentry_localization/config/mapping_terrain.yaml'


def frozen(source_root=SOURCES):
    snapshot = InputSnapshot()
    nav2gen.freeze_fragments(snapshot, source_root)
    return snapshot, {fragment: nav2gen.source_identifier(fragment) for fragment in nav2gen.FRAGMENTS}


@pytest.mark.parametrize('profile', list(nav2gen.PROFILES))
def test_composed_profile_matches_factory_artifact(profile):
    snapshot, sources = frozen()
    composition = nav2gen.compose(snapshot, profile, sources=sources, identity='test')
    artifact = load_yaml((ARTIFACTS / nav2gen.OUTPUTS[profile]).read_text())
    assert typed_equal(artifact, composition.parameters)
    assert sorted(composition.sources) == sorted(
        fragment + '.yaml' for fragment in nav2gen.PROFILES[profile])
    assert composition.provenance


def test_mapping_terrain_derives_from_same_composition():
    snapshot, sources = frozen()
    composition = nav2gen.compose(snapshot, 'terrain_static', sources=sources, identity='test')
    terrain, output = nav2gen.derive_mapping_terrain(composition)
    artifact = load_yaml(MAPPING.read_text())
    assert typed_equal(artifact, terrain)
    assert output.startswith(nav2gen.MAPPING_HEADER.encode())


def test_frozen_bytes_survive_edits_and_verify_rejects_changes(tmp_path):
    import shutil
    root = tmp_path / 'sources'
    shutil.copytree(SOURCES, root)
    snapshot, sources = frozen(root)
    before = nav2gen.compose(snapshot, 'terrain_static', sources=sources, identity='test')
    target = root / 'control/controller.yaml'
    target.write_text(target.read_text().replace('controller_frequency: 30.0',
                                                 'controller_frequency: 99.0'))
    after = nav2gen.compose(snapshot, 'terrain_static', sources=sources, identity='test')
    assert typed_equal(before.parameters, after.parameters)
    with pytest.raises(ValueError, match='Input changed before freeze'):
        snapshot.verify()


def test_compose_requires_frozen_sources():
    snapshot, sources = frozen()
    with pytest.raises(ValueError, match='Input not frozen'):
        nav2gen.compose(snapshot, 'terrain_static',
                        sources=dict(sources, common='nav2_source/absent.yaml'), identity='t')


def test_compose_rejects_unknown_profile():
    snapshot, sources = frozen()
    with pytest.raises(ValueError, match='Unknown Nav2 profile'):
        nav2gen.compose(snapshot, 'no_such_profile', sources=sources, identity='t')


def test_merge_rules_lists_replace_and_provenance_tracks_override():
    result, sources = {}, {}
    nav2gen.merge(result, {'node': {'plugins': ['a', 'b'], 'rate': 5.0}}, sources, 'common')
    nav2gen.merge(result, {'node': {'plugins': ['c']}}, sources, 'scene')
    assert result == {'node': {'plugins': ['c'], 'rate': 5.0}}
    assert sources == {'node.plugins': 'scene', 'node.rate': 'common'}
    with pytest.raises(ValueError, match='Mapping replaces scalar/list'):
        nav2gen.merge({'node': []}, {'node': {'rate': 1}}, {}, 'scene')
    with pytest.raises(ValueError, match='Scalar/list replaces mapping'):
        nav2gen.merge({'node': {}}, {'node': []}, {}, 'scene')


def test_duplicate_keys_and_non_mapping_documents_rejected(tmp_path):
    bad = tmp_path / 'bad.yaml'
    bad.write_text('node:\n  rate: 1\n  rate: 2\n')
    snapshot = InputSnapshot()
    snapshot.read('nav2_source/bad.yaml', bad)
    with pytest.raises(ValueError):
        nav2gen.compose(snapshot, 'terrain_static',
                        sources={'common': 'nav2_source/bad.yaml'}, identity='t')
    scalar = tmp_path / 'scalar.yaml'
    scalar.write_text('just a string\n')
    snapshot2 = InputSnapshot()
    snapshot2.read('nav2_source/scalar.yaml', scalar)
    with pytest.raises(ValueError, match='Expected a YAML mapping'):
        nav2gen.compose(snapshot2, 'terrain_static',
                        sources={'common': 'nav2_source/scalar.yaml'}, identity='t')


def test_histories_keep_overridden_values_in_order(tmp_path):
    # Factory fragments are complementary (no leaf is defined twice); build a
    # two-fragment case to pin the override-history semantics.
    for fragment in nav2gen.FRAGMENTS:
        body = {'common': 'node:\n  rate: 1.0\n',
                'scan_legacy': 'node:\n  rate: 2.0\n'}.get(fragment, 'placeholder:\n  unused: 1\n')
        (tmp_path / (fragment + '.yaml')).write_text(body)
    snapshot = InputSnapshot()
    nav2gen.freeze_fragments(snapshot, tmp_path)
    sources = {fragment: nav2gen.source_identifier(fragment) for fragment in nav2gen.FRAGMENTS}
    composition = nav2gen.compose(snapshot, 'scan_legacy', sources=sources, identity='test')
    rows = composition.histories['node.rate']
    assert [row['file'] for row in rows] == ['common.yaml', 'scan_legacy.yaml']
    assert [row['value'] for row in rows] == [1.0, 2.0]
    assert composition.parameters['node']['rate'] == 2.0
    assert all(len(row['sha256']) == 64 for row in rows)


def test_compose_identity_length_prefixes_parts():
    first = nav2gen.compose_identity([b'ab', b'c'])
    second = nav2gen.compose_identity([b'a', b'bc'])
    assert first != second
    assert first == nav2gen.compose_identity([b'ab', b'c'])
