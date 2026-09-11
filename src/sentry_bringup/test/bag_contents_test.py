"""最终化 bag 的清单边界：残留、缺片、非法 metadata 不能补成可信证据。"""

import json
from pathlib import Path
import sqlite3
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[3]/'scripts'))
from check_bag_contents import RAW_TYPES, inspect


def shard(path, topics):
    with sqlite3.connect(path) as db:
        db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT)')
        db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB)')
        for index, (name, kind) in enumerate(topics, 1):
            db.execute('INSERT INTO topics VALUES(?,?,?)', (index, name, kind))
            db.execute('INSERT INTO messages VALUES(?,?,?,?)', (index, index, 1, b'cdr'))


def metadata(directory):
    files, counts, types = [], {}, {}
    for path in sorted(directory.glob('*.db3')):
        with sqlite3.connect(path) as db:
            files.append({'path': path.name, 'message_count': db.execute(
                'SELECT COUNT(*) FROM messages').fetchone()[0]})
            for name, kind, count in db.execute(
                    'SELECT t.name,t.type,COUNT(m.id) FROM topics t LEFT JOIN messages m '
                    'ON m.topic_id=t.id GROUP BY t.id'):
                types[name] = kind
                counts[name] = counts.get(name, 0)+count
    data = {'rosbag2_bagfile_information': {
        'version': 5, 'storage_identifier': 'sqlite3', 'duration': {'nanoseconds': 0},
        'starting_time': {'nanoseconds_since_epoch': 1}, 'message_count': sum(counts.values()),
        'topics_with_message_count': [
            {'topic_metadata': {'name': name, 'type': types[name], 'serialization_format': 'cdr'},
             'message_count': count} for name, count in counts.items()],
        'relative_file_paths': [entry['path'] for entry in files], 'files': files}}
    (directory/'metadata.yaml').write_text(json.dumps(data))
    return data


def test_declared_shards_can_together_supply_required_topics(tmp_path):
    topics = list(RAW_TYPES.items())
    shard(tmp_path/'bag_0.db3', topics[:2])
    shard(tmp_path/'bag_1.db3', topics[2:])
    metadata(tmp_path)
    result = inspect(tmp_path)
    assert result['通过'], result['错误']
    assert result['消息数'] == dict.fromkeys(RAW_TYPES, 1)


def test_undeclared_stale_shard_cannot_supply_missing_inputs(tmp_path):
    topics = list(RAW_TYPES.items())
    shard(tmp_path/'bag_0.db3', topics[:1])
    metadata(tmp_path)
    shard(tmp_path/'stale.db3', topics[1:])
    result = inspect(tmp_path)
    assert not result['通过']
    assert result['未声明分片'] == ['stale.db3']
    assert result['消息数'] == {topics[0][0]: 1}
    assert all(name not in result['消息数'] for name, _ in topics[1:])
    assert [entry['name'] for entry in result['分片']] == ['bag_0.db3']


def test_even_complete_recording_rejects_extra_shards(tmp_path):
    shard(tmp_path/'bag_0.db3', RAW_TYPES.items())
    metadata(tmp_path)
    shard(tmp_path/'stale.db3', RAW_TYPES.items())
    assert not inspect(tmp_path)['通过']


@pytest.mark.parametrize('text', [None, '', 'null', '[]', 'rosbag2_bagfile_information: []',
                                      'rosbag2_bagfile_information: ['])
def test_missing_or_unparseable_metadata_rejects_good_databases(tmp_path, text):
    shard(tmp_path/'bag_0.db3', RAW_TYPES.items())
    if text is not None:
        (tmp_path/'metadata.yaml').write_text(text)
    result = inspect(tmp_path)
    assert not result['通过']
    assert not result['消息数']


@pytest.mark.parametrize('names', [[], ['bag_0.db3', 'bag_0.db3'], [None], [{}],
    ['/tmp/bag_0.db3'], ['../bag_0.db3'], ['./bag_0.db3'], ['sub/bag_0.db3'], ['bag_0.mcap']])
def test_invalid_declared_paths_fail_without_reading_outside_data(tmp_path, names):
    shard(tmp_path/'bag_0.db3', RAW_TYPES.items())
    data = metadata(tmp_path)
    data['rosbag2_bagfile_information']['relative_file_paths'] = names
    (tmp_path/'metadata.yaml').write_text(json.dumps(data))
    result = inspect(tmp_path)
    assert not result['通过']
    assert not result['消息数']


@pytest.mark.parametrize('field,value', [
    ('version', None), ('duration', []), ('message_count', True),
    ('topics_with_message_count', {}), ('files', []), ('storage_identifier', 'mcap')])
def test_invalid_metadata_fields_fail_cleanly(tmp_path, field, value):
    shard(tmp_path/'bag_0.db3', RAW_TYPES.items())
    data = metadata(tmp_path)
    data['rosbag2_bagfile_information'][field] = value
    (tmp_path/'metadata.yaml').write_text(json.dumps(data))
    assert not inspect(tmp_path)['通过']


def test_metadata_counts_do_not_override_database_counts(tmp_path):
    shard(tmp_path/'bag_0.db3', RAW_TYPES.items())
    data = metadata(tmp_path)
    data['rosbag2_bagfile_information']['message_count'] = 400
    (tmp_path/'metadata.yaml').write_text(json.dumps(data))
    result = inspect(tmp_path)
    assert not result['通过']
    assert sum(result['消息数'].values()) == 4


def test_duplicate_manifest_fields_cannot_select_different_native_shards(tmp_path):
    shard(tmp_path/'bag_0.db3', RAW_TYPES.items())
    metadata(tmp_path)
    path = tmp_path/'metadata.yaml'
    path.write_text(path.read_text().replace('"relative_file_paths":',
        '"relative_file_paths": ["stale.db3"], "relative_file_paths":', 1))
    result = inspect(tmp_path)
    assert not result['通过'] and not result['消息数']
    assert any('YAML 字段重复' in error for error in result['错误'])


def test_declared_symlink_cannot_import_external_shard(tmp_path):
    bag = tmp_path/'bag'
    bag.mkdir()
    path = bag/'bag_0.db3'
    shard(path, RAW_TYPES.items())
    metadata(bag)
    external = tmp_path/'outside.db3'
    path.rename(external)
    path.symlink_to(external)
    result = inspect(bag)
    assert not result['通过']
    assert not result['消息数']
