"""Plan integrity and YAML semantic failures; no graph required."""
import copy
import json
from pathlib import Path
import sys
from concurrent.futures import ThreadPoolExecutor

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))
from sentry_config.plan import InputSnapshot, RunPlan, canonical, load_bundle, materialize, strict_json
from sentry_config.ros_yaml import parse, dump, resolve_layers


def document():
    return dict(schema_version=1, entry='test@1', scope='test', policy='none@1', mode='source_preview',
                inputs={}, unresolved=['runtime'], processes={'controller': dict(
                    package='nav2_controller', executable='controller_server', arguments=[], remappings=[],
                    nodes={'/controller_server': {'number': .35, 'flag': False, 'integer': 0, 'text': '1e-3'},
                           '/local_costmap/local_costmap': {'plugins': ['static_layer', 'inflation_layer']}}, provenance={})})


def test_immutable_roundtrip_preserves_types_and_child_nodes(tmp_path):
    source = document(); plan = RunPlan(source)
    source['processes'].clear()
    returned = plan.document; returned['processes'].clear()
    path = materialize(plan, tmp_path / 'bundle')
    loaded = load_bundle(path)
    assert loaded.document == document()
    assert loaded.semantic_sha256 == plan.semantic_sha256
    parsed = parse((path/'parameters/controller.yaml').read_text())
    assert type(parsed['/controller_server']['integer']) is int
    assert type(parsed['/controller_server']['number']) is float
    assert type(parsed['/controller_server']['flag']) is bool
    assert parsed['/controller_server']['text'] == '1e-3'
    assert '/local_costmap/local_costmap' in parsed


def test_no_overwrite_even_existing_empty_directory(tmp_path):
    target = tmp_path/'bundle'; target.mkdir()
    with pytest.raises(FileExistsError):
        materialize(RunPlan(document()), target)
    assert not list(target.iterdir())


def test_concurrent_publishers_have_exactly_one_owner(tmp_path):
    plan = RunPlan(document())
    def publish(_):
        try:
            materialize(plan, tmp_path/'bundle')
            return True
        except FileExistsError:
            return False
    with ThreadPoolExecutor(max_workers=2) as executor:
        assert sum(executor.map(publish, range(2))) == 1
    assert load_bundle(tmp_path/'bundle').document == document()


@pytest.mark.parametrize('relative', ['plan.json', 'parameters/controller.yaml', 'COMPLETE.json'])
def test_any_artifact_tampering_is_rejected(tmp_path, relative):
    target = materialize(RunPlan(document()), tmp_path/'bundle')
    p = target/relative; p.write_text(p.read_text().replace('0.35', '0.45') if relative != 'COMPLETE.json'
                                     else p.read_text().replace('"schema_version":1', '"schema_version":2'))
    with pytest.raises(ValueError): load_bundle(target)


def test_missing_extra_or_symlink_artifact_is_rejected(tmp_path):
    target = materialize(RunPlan(document()), tmp_path/'bundle')
    (target/'unrecorded').write_text('x')
    with pytest.raises(ValueError): load_bundle(target)
    (target/'unrecorded').unlink()
    path = target/'parameters/controller.yaml'; raw = path.read_bytes(); path.unlink()
    external = tmp_path/'external'; external.write_bytes(raw); path.symlink_to(external)
    with pytest.raises(ValueError): load_bundle(target)


def test_failed_commit_leaves_reason_without_completion(tmp_path, monkeypatch):
    import sentry_config.plan as module
    def fail(source, target): raise OSError('injected commit failure')
    monkeypatch.setattr(module, '_rename_noreplace', fail)
    with pytest.raises(OSError): materialize(RunPlan(document()), tmp_path/'bundle')
    assert not (tmp_path/'bundle').exists()
    staging, = tmp_path.iterdir()
    assert (staging/'FAILED.txt').exists() and not (staging/'COMPLETE.json').exists()


def test_snapshot_detects_replacement_and_never_rereads_silently(tmp_path):
    p = tmp_path/'input'; p.write_bytes(b'one'); snap = InputSnapshot()
    assert snap.read('id', p) == b'one'
    p.write_bytes(b'two')
    assert snap.read('id', p) == b'one'
    with pytest.raises(ValueError): snap.verify()
    with pytest.raises(ValueError): snap.read('id', tmp_path/'other')
    with pytest.raises(ValueError): snap.read('device', '/dev/null')


def test_source_only_change_changes_bundle_but_not_semantic_hash(tmp_path):
    a = document(); b = copy.deepcopy(a)
    b['processes']['controller']['provenance'] = {'comment': 'different source'}
    left, right = RunPlan(a), RunPlan(b)
    assert left.semantic_sha256 == right.semantic_sha256
    paths = [materialize(p, tmp_path/n) for p,n in [(left,'a'),(right,'b')]]
    assert (paths[0]/'COMPLETE.json').read_bytes() != (paths[1]/'COMPLETE.json').read_bytes()


@pytest.mark.parametrize('raw', ['{"x":1,"x":2}', '{"x":NaN}', '{"x":Infinity}'])
def test_json_duplicate_or_nonfinite_rejected(raw):
    with pytest.raises(ValueError): strict_json(raw)


@pytest.mark.parametrize('raw', [
 '/n:\n  ros__parameters:\n    x: 1\n    x: 2\n',
 '/n:\n  ros__parameters:\n    a.b: 1\n    a: {b: 2}\n',
 '/n:\n  ros__parameters:\n    x: [1, 2.0]\n',
 '/n:\n  ros__parameters:\n    x: []\n',
 '/n:\n  ros__parameters:\n    x: .nan\n',
 '/n:\n  ros__parameters:\n    x: 9223372036854775808\n',
 '/n:\n  ros__parameters:\n    x: $(eval danger)\n',
 '/n:\n  ros__parameters:\n    x: !!str 1\n',
 '/**: {ros__parameters: {x: 1}}\n/n: {ros__parameters: {x: 2}}',
 '/foo/*: {ros__parameters: {x: 1}}',
 '/n: {ros__parameters: {x: 1}}\nn: {ros__parameters: {x: 1}}',
])
def test_unsupported_or_ambiguous_yaml_fails_closed(raw):
    with pytest.raises(ValueError): parse(raw)


def test_ordered_layers_preserve_trace_array_replacement_and_namespaces():
    base = parse('/**: {ros__parameters: {x: 1, list: [1, 2]}}')
    overlay = parse('ns: {node: {ros__parameters: {x: 2.0, list: [3]}}}')
    values, traces = resolve_layers([('base',base),('overlay',overlay)], ['/ns/node', '/other'])
    assert values['/ns/node'] == {'x':2.,'list':[3]}
    assert values['/other'] == {'x':1,'list':[1,2]}
    assert [r['type'] for r in traces['/ns/node']['x']] == ['integer','double']


def test_unknown_plan_fields_and_duplicate_node_rejected():
    data=document(); data['executable']=True
    with pytest.raises(ValueError): RunPlan(data)
    data=document(); data['processes']['other']=copy.deepcopy(data['processes']['controller'])
    with pytest.raises(ValueError): RunPlan(data)
