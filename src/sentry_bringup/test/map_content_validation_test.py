"""真实地图文件校验：共享实现、完整像素、元数据与失败时旧资产保留。"""
from pathlib import Path
import subprocess
import pytest
import yaml

ROOT = Path(__file__).parents[3]
VALID = {"image": "arena.pgm", "resolution": 0.05, "origin": [0.0, 0.0, 0.0],
         "negate": 0, "free_thresh": 0.196, "occupied_thresh": 0.65, "mode": "trinary"}

def pair(directory, image, overrides=None):
    directory.mkdir(parents=True, exist_ok=True)
    config = dict(VALID)
    config.update(overrides or {})
    (directory/"arena.yaml").write_text(yaml.safe_dump(config))
    (directory/"arena.pgm").write_bytes(image)
    return directory/"arena.yaml"

def validate(path, remote=False):
    # 远端函数在本地 bash 替身执行，代码与实际 SSH 时发送的完全一致。
    script = 'source ./nav.sh help >/dev/null\n'
    if remote:
        script += 'remote_shell() { bash -s <<< "$1"; }\nvalidate_remote_map_pair "$1" arena\n'
        argument = str(path.parent)
    else:
        script += 'validate_map_pair "$1" arena.pgm\n'
        argument = str(path)
    return subprocess.run(["bash", "-c", script, "地图校验测试", argument],
                          cwd=ROOT, text=True, capture_output=True, timeout=10)

@pytest.mark.parametrize("remote", [False, True])
@pytest.mark.parametrize("image", [
    b"P5\n3 1\n255\n"+bytes([0, 205, 254]),
    b"P5\n3 1\n255\n"+bytes([10, 13, 35]),
    b"P5\r\n3 1\r\n255\r\n"+bytes([10, 13, 35]),
    b"P2\n# map\n3 1\n255\n0 205 254\n",
    b"P5\n2 1\n1023\n\x00\x0a\x03\xff",
    b"P2\n2 1\n65535\n0 65535\n",
])
def test_valid_pgm_and_metadata_are_accepted(tmp_path, remote, image):
    result = validate(pair(tmp_path, image), remote)
    assert result.returncode == 0, result.stdout+result.stderr

@pytest.mark.parametrize("remote", [False, True])
@pytest.mark.parametrize("image", [
    b"", b"not a pgm",
    b"P5\n3 1\n255\n\x00\xcd",
    b"P5\n1 1\n255\n\x00\x00",
    b"P2\n3 1\n255\n0 205\n",
    b"P2\n1 1\n255\n0 1\n",
    b"P5\n0 1\n255\n",
    b"P5\n999999999999999 1\n255\n\x00",
    b"P5\n1 1\n8\n\x09",
    b"P5\n1 1\n1023\n\x04\x00",
])
def test_broken_or_truncated_raster_is_rejected(tmp_path, remote, image):
    assert validate(pair(tmp_path, image), remote).returncode != 0

@pytest.mark.parametrize("remote", [False, True])
@pytest.mark.parametrize("overrides", [
    {"resolution": 0}, {"resolution": -0.1}, {"resolution": float("nan")},
    {"resolution": True}, {"origin": [0, 0]}, {"origin": [0, float("inf"), 0]},
    {"origin": [0, None, 0]}, {"free_thresh": 0.8}, {"free_thresh": -0.1},
    {"occupied_thresh": 1.1}, {"negate": 2}, {"negate": True}, {"mode": "invalid"},
])
def test_invalid_metadata_is_rejected(tmp_path, remote, overrides):
    assert validate(pair(tmp_path, b"P5\n1 1\n255\n\x00", overrides), remote).returncode != 0

@pytest.mark.parametrize("missing", ["origin", "resolution", "negate", "free_thresh", "occupied_thresh"])
def test_missing_required_metadata_is_rejected(tmp_path, missing):
    path = pair(tmp_path, b"P5\n1 1\n255\n\x00")
    config = yaml.safe_load(path.read_text())
    del config[missing]
    path.write_text(yaml.safe_dump(config))
    assert validate(path).returncode != 0

@pytest.mark.parametrize('remote', [False, True])
@pytest.mark.parametrize('field', ['image', 'resolution'])
def test_duplicate_fields_cannot_change_native_map_loading(tmp_path, remote, field):
    path = pair(tmp_path, b'P5\n1 1\n255\n\xfe')
    outside = tmp_path/'outside/arena.pgm'
    outside.parent.mkdir()
    outside.write_bytes(b'P5\n1 1\n255\n\x00')
    first_value = str(outside) if field == 'image' else '1.0'
    # yaml-cpp 取这个首值，旧 PyYAML 校验会接受后面的另一值。
    path.write_text(field+': '+first_value+'\n'+path.read_text())
    result = validate(path, remote)
    assert result.returncode != 0
    assert 'YAML 字段重复' in result.stdout+result.stderr

def test_bad_local_commit_preserves_old_real_map(tmp_path):
    target = pair(tmp_path/"target", b"P5\n1 1\n255\n\xfe")
    old_yaml, old_pgm = target.read_bytes(), target.with_suffix(".pgm").read_bytes()
    stage = pair(tmp_path/"stage", b"P5\n2 1\n255\n\x00")
    result = subprocess.run(["bash", "-c",
        'source ./nav.sh help >/dev/null\ncommit_local_map_pair "$1" "$2" arena',
        "地图事务测试", str(stage.parent), str(target.parent)],
        cwd=ROOT, text=True, capture_output=True, timeout=10)
    assert result.returncode != 0
    assert target.read_bytes() == old_yaml
    assert target.with_suffix(".pgm").read_bytes() == old_pgm

def test_existing_canonical_map_has_valid_content():
    path = ROOT/"src/sentry_localization/maps/reality/full_test_20260719.yaml"
    result = subprocess.run(["bash", "-c",
        'source ./nav.sh help >/dev/null\nvalidate_map_content "$1"',
        "现存地图内容测试", str(path)], cwd=ROOT, text=True, capture_output=True, timeout=10)
    assert result.returncode == 0, result.stdout+result.stderr
