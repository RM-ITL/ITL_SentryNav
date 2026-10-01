"""用真实子进程与 SQLite 检查录制失败传播；ROS 发现另由运行测试覆盖。"""

import importlib.util
import json
import os
from pathlib import Path
import signal
import sys
import time

import pytest

SCRIPTS = Path(__file__).parents[3]/'scripts'
sys.path.insert(0, str(SCRIPTS))
spec = importlib.util.spec_from_file_location('real_evidence', SCRIPTS/'record_real_evidence.py')
recording = importlib.util.module_from_spec(spec)
spec.loader.exec_module(recording)
from check_bag_contents import RAW_TYPES, inspect


class ReadyProbe:
    def __init__(self):
        self.start = time.monotonic()

    def spin_once(self):
        time.sleep(.01)

    def snapshot(self):
        return {'就绪': True, '话题': {name: {'就绪': True} for name in RAW_TYPES}}

    def close(self):
        pass


FAKE_ROS = '''#!/usr/bin/env python3
import json,os,signal,sqlite3,sys,time
from pathlib import Path
case=os.environ.get('RECORD_TEST_CASE','normal')
args=sys.argv[1:]
if args[:2]==['bag','record']:
    bag=Path(args[args.index('-o')+1]);bag.mkdir()
    (bag.parent/'recorder_argv.json').write_text(json.dumps(args))
    database=bag/'bag_0.db3'
    with sqlite3.connect(database) as db:
        db.execute('CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT)')
        db.execute('CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB)')
        raw=json.loads(os.environ['RECORD_TEST_TYPES'])
        for i,(name,kind) in enumerate(raw.items(),1):
            db.execute('INSERT INTO topics VALUES(?,?,?)',(i,name,kind))
            if case!='empty' and not (case=='missing' and i==4):
                for n in range(3):
                    db.execute('INSERT INTO messages(topic_id,timestamp,data) VALUES(?,?,?)',(i,n+1,b'cdr'))
    with sqlite3.connect(database) as db:
        topics=[{'topic_metadata':{'name':name,'type':kind,'serialization_format':'cdr'},
                 'message_count':count} for name,kind,count in db.execute(
            'SELECT t.name,t.type,COUNT(m.id) FROM topics t LEFT JOIN messages m ON m.topic_id=t.id GROUP BY t.id')]
    count=sum(topic['message_count'] for topic in topics)
    metadata={'rosbag2_bagfile_information':{'version':5,'storage_identifier':'sqlite3',
        'duration':{'nanoseconds':2},'starting_time':{'nanoseconds_since_epoch':1},
        'message_count':count,'topics_with_message_count':topics,
        'relative_file_paths':['bag_0.db3'],'files':[{'path':'bag_0.db3','message_count':count}]}}
    if case=='corrupt':database.write_bytes(b'not a database')
    if case=='exit42':sys.exit(42)
    def finish(*_):
        if case!='metadata_missing':
            (bag/'metadata.yaml').write_text(json.dumps(metadata))
        sys.exit(0)
    signal.signal(signal.SIGINT,finish)
    while True:time.sleep(.01)
elif args[:2] in (['bag','info'],['bag','reindex']):
    sys.exit(9 if case=='infofail' else 0)
elif case=='paramhang':time.sleep(60)
'''


def execute(tmp_path, monkeypatch, case='normal', probe=ReadyProbe):
    binary = tmp_path/'bin'
    binary.mkdir()
    (binary/'ros2').write_text(FAKE_ROS)
    (binary/'ros2').chmod(0o755)
    monkeypatch.setenv('PATH', str(binary)+os.pathsep+os.environ['PATH'])
    monkeypatch.setenv('RECORD_TEST_TYPES', json.dumps(RAW_TYPES))
    monkeypatch.setenv('RECORD_TEST_CASE', case)
    args = recording.parser().parse_args([
        '--label', 'regression', '--mode', 'mapping', '--root', str(tmp_path/'runs'),
        '--min-free-mib', '1', '--duration', '.8', '--param-timeout', '.15',
        '--stop-timeout', '2', '--command-timeout', '2'])
    code = recording.run(args, probe_factory=probe)
    manifest = next(args.root.glob('*/manifest.json'))
    return code, json.loads(manifest.read_text()), manifest.parent


@pytest.mark.parametrize('case', ['exit42', 'empty', 'corrupt', 'missing', 'infofail', 'metadata_missing'])
def test_recorder_and_database_failures_never_return_success(tmp_path, monkeypatch, case):
    code, report, _ = execute(tmp_path, monkeypatch, case)
    assert code != 0
    assert report['state'] == 'FAILED'
    if case == 'exit42':
        assert report['recorder_exit_code'] == 42
    if case == 'infofail':
        assert report['bag_info_exit_code'] == 9 and report['reindex_exit_code'] == 9


def test_normal_sigint_flush_records_actual_counts(tmp_path, monkeypatch):
    class UserStopProbe(ReadyProbe):
        def spin_once(self):
            super().spin_once()
            if time.monotonic()-self.start > .4:
                os.kill(os.getpid(), signal.SIGINT)
    code, report, _ = execute(tmp_path, monkeypatch, probe=UserStopProbe)
    assert code == 0 and report['state'] == 'VERIFIED'
    assert report['recorder_exit_code'] == 0
    assert report['stop_reason'] == '人工停止 SIGINT'
    assert all(report['message_counts'][name] == 3 for name in RAW_TYPES)
    assert report['bag_shards'][0]['quick_check'] == ['ok']


def test_parameter_dump_timeout_cannot_block_or_invalidate_recording(tmp_path, monkeypatch):
    start = time.monotonic()
    code, report, _ = execute(tmp_path, monkeypatch, case='paramhang')
    assert code == 0 and time.monotonic()-start < 5
    assert all(row['超时或录制已结束'] for row in report['snapshots'].values())


def test_running_disk_drop_flushes_but_reports_failure(tmp_path, monkeypatch):
    reads = []
    def available(_):
        reads.append(True)
        return 100 if len(reads) < 3 else 0
    monkeypatch.setattr(recording, 'free_mib', available)
    code, report, _ = execute(tmp_path, monkeypatch)
    assert code != 0 and report['stop_reason'] == '磁盘水位不足'
    assert report['recorder_exit_code'] == 0
    assert report['bag_shards'][0]['quick_check'] == ['ok']


def test_no_ready_data_cannot_be_overridden_by_readable_database(tmp_path, monkeypatch):
    class NotReadyProbe(ReadyProbe):
        def snapshot(self):
            return {'就绪': False, '话题': {name: {'就绪': False} for name in RAW_TYPES}}
    code, report, _ = execute(tmp_path, monkeypatch, probe=NotReadyProbe)
    assert code != 0 and report['bag_check']['通过']
    assert not report['ready_once']


def test_missing_declared_shard_is_not_hidden_by_existing_good_shard(tmp_path, monkeypatch):
    code, _, directory = execute(tmp_path, monkeypatch)
    assert code == 0
    path = directory/'bag/metadata.yaml'
    metadata = json.loads(path.read_text())
    info = metadata['rosbag2_bagfile_information']
    info['relative_file_paths'].append('bag_1.db3')
    info['files'].append({'path': 'bag_1.db3', 'message_count': 0})
    path.write_text(json.dumps(metadata))
    result = inspect(directory/'bag')
    assert not result['通过'] and result['分片数'] == 2


def test_event_log_disk_full_still_reaps_recorder(tmp_path, monkeypatch):
    original = Path.open
    class FullLog:
        def __init__(self, stream):
            self.stream = stream
        def write(self, _):
            raise OSError(28, '磁盘空间耗尽')
        def close(self):
            self.stream.close()
    def open_path(path, *args, **kwargs):
        stream = original(path, *args, **kwargs)
        return FullLog(stream) if path.name == 'events.log' and args and args[0] == 'a' else stream
    monkeypatch.setattr(Path, 'open', open_path)
    code, report, _ = execute(tmp_path, monkeypatch)
    assert code != 0
    assert report['recorder_exit_code'] is not None
    assert report['state'] == 'FAILED'
    assert any('事件日志写入失败' in error for error in report['failures'])


def test_partial_event_line_does_not_block_monitor_or_stop(tmp_path, monkeypatch):
    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd) as source:
        monkeypatch.setattr(recording.sys, 'stdin', source)
        os.write(write_fd, '尚未换行'.encode())
        start = time.monotonic()
        try:
            code, report, _ = execute(tmp_path, monkeypatch)
            assert code == 0 and report['state'] == 'VERIFIED'
            assert time.monotonic()-start < 5
        finally:
            os.close(write_fd)


def test_hidden_action_switch_reaches_actual_recorder(tmp_path, monkeypatch):
    code, report, directory = execute(tmp_path, monkeypatch)
    assert code == 0
    argv = json.loads((directory/'recorder_argv.json').read_text())
    assert '--include-hidden-topics' in argv
    assert report['record_command'][1:] == argv


def test_snapshot_promotion_failure_retains_manifest_and_reaps_children(tmp_path, monkeypatch):
    original_write = Path.write_bytes
    original_popen = recording.subprocess.Popen
    processes = []
    def spawn(*args, **kwargs):
        process = original_popen(*args, **kwargs)
        processes.append(process)
        return process
    def full(path, data):
        if path.name == 'node_list.txt.tmp':
            raise OSError(28, 'snapshot promotion full')
        return original_write(path, data)
    monkeypatch.setattr(recording.subprocess, 'Popen', spawn)
    monkeypatch.setattr(Path, 'write_bytes', full)
    code, report, _ = execute(tmp_path, monkeypatch)
    assert code != 0 and report['state'] == 'FAILED'
    assert 'snapshot promotion full' in report['snapshots']['node_list']['错误']
    assert not report['snapshots']['node_list']['完成']
    assert report['recorder_exit_code'] is not None
    assert all(process.poll() is not None for process in processes)
