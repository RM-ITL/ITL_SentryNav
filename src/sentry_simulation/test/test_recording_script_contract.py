"""run_with_recording.sh 的失效窗口与首次运行契约。

这些测试不启动 Gazebo/ROS 图，只验证最容易造成写盘残留的 shell 状态机：
- 干净 clone 下 recording_sessions 不存在时，必须先 mkdir 再 df；
- 无 current_session.env 时，也能精确找回并 SIGINT 本仓输出目录下的 orphan rosbag；
- 完整状态无需 PID 恢复时，read_state 仍必须成功，不能被 set -e 静默中断；
- launch/bag PID 必须在等待窗口之前原子落盘，异常 trap 必须在 launch 前布置。
"""

from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time


def _repo_root() -> Path:
    return Path(__file__).parents[3]


def _script() -> Path:
    return _repo_root() / "scripts" / "run_with_recording.sh"


def _clean_script() -> Path:
    return _repo_root() / "scripts" / "clean_sim_runtime.sh"


def _run_sourced(body: str, *, timeout: float = 15.0) -> subprocess.CompletedProcess:
    command = f"source {shlex.quote(str(_script()))}\n{body}\n"
    return subprocess.run(
        ["bash", "-c", command],
        cwd=_repo_root(),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        timeout=timeout,
        check=False,
    )


def test_only_the_active_lifecycle_state_passes_start_gate():
    for state, expected in (
        ("active [3]", 0),
        ("  active [3]  ", 0),
        ("inactive [2]", 1),
        ("unconfigured [1]", 1),
        ("active [2]", 1),
        ("查询失败：无法确认 active", 1),
        ("", 1),
    ):
        result = _run_sourced(f"is_nav2_active_state {shlex.quote(state)}")
        assert result.returncode == expected, (state, result.stdout, result.stderr)


def test_ros_query_kills_a_process_that_ignores_term(tmp_path):
    """DDS/rclpy 退出卡住时，查询仍须有界返回，并释放输出管道。"""
    fake_ros2 = tmp_path / "ros2"
    fake_ros2.write_text(
        f"#!{sys.executable}\n"
        "import signal, time\n"
        "signal.signal(signal.SIGTERM, signal.SIG_IGN)\n"
        "print('query entered', flush=True)\n"
        "time.sleep(60)\n",
        encoding="utf-8",
    )
    fake_ros2.chmod(0o755)
    start = time.monotonic()
    result = _run_sourced(
        f'PATH={shlex.quote(str(tmp_path))}:"$PATH"\n'
        'ros_query 0.5 lifecycle get --no-daemon /controller_server | cat',
        timeout=8.0,
    )
    assert result.returncode == 137, (result.stdout, result.stderr)
    assert "query entered" in result.stdout
    assert time.monotonic() - start < 7.0


def test_cleaner_does_not_treat_failed_node_query_as_empty_graph(tmp_path):
    fake_ros2 = tmp_path / "ros2"
    fake_ros2.write_text("#!/bin/sh\nexit 1\n", encoding="utf-8")
    fake_ros2.chmod(0o755)
    result = _run_sourced(
        f"source {shlex.quote(str(_clean_script()))}\n"
        f'PATH={shlex.quote(str(tmp_path))}:"$PATH"\n'
        'SIM_SESSION_SCOPED=false\n'
        'matching_pids() { :; }\n'
        'check_sim_clean'
    )
    assert result.returncode != 0, (result.stdout, result.stderr)
    assert "无法确认零残留" in result.stderr
    assert "PASS" not in result.stdout


def test_first_run_creates_recording_root_before_df(tmp_path):
    root = tmp_path / "missing" / "recording_sessions"
    assert not root.exists()

    result = _run_sourced(
        f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE=\"${{SESSIONS_ROOT}}/current_session.env\"
ensure_recording_root_and_check_disk
"""
    )

    assert result.returncode == 0, result.stderr
    assert root.is_dir()


def test_complete_state_read_returns_success_without_pid_recovery(tmp_path):
    root = tmp_path / "recording_sessions"
    session = root / "sim_ready"
    state_file = root / "current_session.env"
    session.mkdir(parents=True)
    state_file.write_text(
        f"SESSION_DIR={session}\n"
        "LAUNCH_PID=12345\n"
        "BAG_PID=23456\n"
        "SESSION_STAGE=ready\n",
        encoding="utf-8",
    )

    result = _run_sourced(
        f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE={shlex.quote(str(state_file))}
read_state
printf '%s %s %s\\n' "${{SESSION_STAGE}}" "${{LAUNCH_PID}}" "${{BAG_PID}}"
"""
    )

    assert result.returncode == 0, result.stderr
    assert result.stdout.strip() == "ready 12345 23456"


def test_missing_bag_metadata_is_reindexed_before_success(tmp_path):
    root = tmp_path / "recording_sessions"
    session = root / "sim_missing_metadata"
    bag = session / "bag"
    fake_bin = tmp_path / "bin"
    bag.mkdir(parents=True)
    fake_bin.mkdir()
    (bag / "bag_0.db3").write_bytes(b"sqlite-placeholder")

    fake_ros2 = fake_bin / "ros2"
    fake_ros2.write_text(
        """#!/usr/bin/env bash
set -eu
if [[ \"$1 $2\" == \"bag reindex\" ]]; then
  touch \"$3/metadata.yaml\"
  exit 0
fi
if [[ \"$1 $2\" == \"bag info\" && -f \"$3/metadata.yaml\" ]]; then
  echo 'Messages: 1'
  exit 0
fi
exit 1
""",
        encoding="utf-8",
    )
    fake_ros2.chmod(0o755)

    result = _run_sourced(
        f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE="${{SESSIONS_ROOT}}/current_session.env"
PATH={shlex.quote(str(fake_bin))}:"${{PATH}}"
ensure_bag_readable {shlex.quote(str(session))}
"""
    )

    assert result.returncode == 0, result.stderr
    assert (bag / "metadata.yaml").is_file()
    assert "bag metadata 已由 reindex 恢复" in result.stdout


def test_no_state_path_stops_only_matching_orphan_recorder(tmp_path):
    root = tmp_path / "recording_sessions"
    bag_path = root / "sim_orphan" / "bag"
    bag_path.parent.mkdir(parents=True)

    # argv 里带真实 rosbag 命令形状；进程 cwd 在本仓，并显式处理 SIGINT，模拟 rosbag
    # 优雅 flush 后退出。stop_orphan_recorders 的筛选同时要求这三个条件。
    helper = (
        "import signal,sys,time; "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "time.sleep(120)"
    )
    orphan_log = (bag_path.parent / "bag.log").open("w", encoding="utf-8")
    orphan = subprocess.Popen(
        [
            sys.executable,
            "-c",
            helper,
            "ros2 bag record -a -o",
            str(bag_path),
        ],
        cwd=_repo_root(),
        stdout=orphan_log,
        stderr=subprocess.STDOUT,
    )
    try:
        time.sleep(0.2)
        result = _run_sourced(
            f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE=\"${{SESSIONS_ROOT}}/current_session.env\"
stop_orphan_recorders
""",
            timeout=10.0,
        )
        assert result.returncode == 0, result.stderr
        orphan.wait(timeout=5.0)
        assert orphan.returncode == 0
    finally:
        if orphan.poll() is None:
            orphan.terminate()
            orphan.wait(timeout=5.0)
        orphan_log.close()


def test_generic_cleaner_sigints_managed_session_recorder(tmp_path):
    """即使用户绕过 recording stop，通用 clean 也必须先 flush 本仓会话 bag。"""
    root = tmp_path / "recording_sessions"
    bag_path = root / "sim_generic_clean" / "bag"
    bag_path.parent.mkdir(parents=True)
    helper = (
        "import signal,sys,time; "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "time.sleep(120)"
    )
    recorder_log = (bag_path.parent / "bag.log").open("w", encoding="utf-8")
    recorder = subprocess.Popen(
        [
            sys.executable,
            "-c",
            helper,
            "ros2 bag record -a -o",
            str(bag_path),
        ],
        cwd=_repo_root(),
        stdout=recorder_log,
        stderr=subprocess.STDOUT,
    )
    try:
        time.sleep(0.2)
        command = (
            f"source {shlex.quote(str(_clean_script()))}\n"
            f"SESSIONS_ROOT={shlex.quote(str(root))}\n"
            "flush_managed_recorders\n"
        )
        result = subprocess.run(
            ["bash", "-c", command],
            cwd=_repo_root(),
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=10.0,
            check=False,
        )
        assert result.returncode == 0, result.stderr
        recorder.wait(timeout=5.0)
        assert recorder.returncode == 0
    finally:
        if recorder.poll() is None:
            recorder.terminate()
            recorder.wait(timeout=5.0)
        recorder_log.close()


def test_term_during_start_guard_flushes_bag_and_removes_active_state(tmp_path):
    root = tmp_path / "recording_sessions"
    session = root / "sim_interrupted"
    state_file = root / "current_session.env"
    session.mkdir(parents=True)

    helper = (
        "import signal,sys,time; "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "time.sleep(120)"
    )
    body = f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE={shlex.quote(str(state_file))}
START_SESSION_DIR={shlex.quote(str(session))}
# 行为测试只回收自己创建的 recorder；不得调用真实零残留脚本清用户现场。
clean_sim_runtime() {{ :; }}
python3 -c {shlex.quote(helper)} 'ros2 bag record -a -o' {shlex.quote(str(session / 'bag'))} \
  > {shlex.quote(str(session / 'bag.log'))} 2>&1 &
START_BAG_PID=$!
START_BAG_START_TIME=$(proc_start_time \"${{START_BAG_PID}}\")
echo \"${{START_BAG_PID}}\" > {shlex.quote(str(session / 'bag.pid'))}
echo \"${{START_BAG_START_TIME}}\" > {shlex.quote(str(session / 'bag.start_time'))}
write_state bag_started \"${{START_SESSION_DIR}}\" '' \"${{START_BAG_PID}}\" '' \"${{START_BAG_START_TIME}}\"
arm_start_guard
while true; do sleep 1; done
"""
    shell = subprocess.Popen(
        ["bash", "-c", f"source {shlex.quote(str(_script()))}\n{body}"],
        cwd=_repo_root(),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    try:
        deadline = time.monotonic() + 5.0
        while not state_file.exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        assert state_file.exists()
        bag_pid = int((session / "bag.pid").read_text().strip())

        shell.send_signal(signal.SIGTERM)
        stdout, stderr = shell.communicate(timeout=25.0)
        assert shell.returncode == 143, (stdout, stderr)
        assert not Path(f"/proc/{bag_pid}").exists()
        assert not state_file.exists()
    finally:
        if shell.poll() is None:
            shell.kill()
            shell.wait(timeout=5.0)


def test_same_command_with_wrong_session_log_fd_is_not_treated_as_managed(tmp_path):
    """PID/cmdline/cwd 都像本会话仍不够；launch 必须输出到本会话 sim.log。

    这锁住 stale PID/同仓另一会话误杀边界。测试只调用身份谓词，不给进程发信号。
    """
    root = tmp_path / "recording_sessions"
    session = root / "sim_expected"
    other_session = root / "sim_other"
    session.mkdir(parents=True)
    other_session.mkdir()
    helper = "import time; time.sleep(120)"
    with (other_session / "sim.log").open("w", encoding="utf-8") as wrong_log:
        decoy = subprocess.Popen(
            [
                sys.executable,
                "-c",
                helper,
                "ros2 launch sentry_simulation simulation_bringup.launch.py",
            ],
            cwd=_repo_root(),
            stdout=wrong_log,
            stderr=subprocess.STDOUT,
        )
        try:
            time.sleep(0.2)
            result = _run_sourced(
                f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE="${{SESSIONS_ROOT}}/current_session.env"
launch_start=$(proc_start_time {decoy.pid})
write_atomic_line {shlex.quote(str(session / 'launch.start_time'))} "${{launch_start}}"
if pid_matches_session_role {decoy.pid} launch {shlex.quote(str(session))}; then
  exit 98
fi
# 不只验证谓词：真实 stop 路径也必须返回拒绝且绝不发信号。
if stop_managed_pid {decoy.pid} launch {shlex.quote(str(session))} INT 1; then
  exit 99
fi
"""
            )
            assert result.returncode == 0, result.stderr
            assert "拒绝停止 PID" in result.stderr
            assert decoy.poll() is None, "身份检查不得停止不匹配进程"
        finally:
            decoy.terminate()
            decoy.wait(timeout=5.0)


def test_session_scoped_orphan_cleanup_does_not_stop_another_session(tmp_path):
    root = tmp_path / "recording_sessions"
    selected_bag = root / "sim_selected" / "bag"
    other_bag = root / "sim_other" / "bag"
    selected_bag.parent.mkdir(parents=True)
    other_bag.parent.mkdir(parents=True)
    helper = (
        "import signal,sys,time; "
        "signal.signal(signal.SIGINT, lambda *_: sys.exit(0)); "
        "time.sleep(120)"
    )

    recorder_logs = []

    def recorder_for(path: Path) -> subprocess.Popen:
        log = (path.parent / "bag.log").open("w", encoding="utf-8")
        recorder_logs.append(log)
        return subprocess.Popen(
            [sys.executable, "-c", helper, "ros2 bag record -a -o", str(path)],
            cwd=_repo_root(),
            stdout=log,
            stderr=subprocess.STDOUT,
        )

    selected = recorder_for(selected_bag)
    other = recorder_for(other_bag)
    try:
        time.sleep(0.2)
        result = _run_sourced(
            f"""
SESSIONS_ROOT={shlex.quote(str(root))}
STATE_FILE="${{SESSIONS_ROOT}}/current_session.env"
stop_orphan_recorders {shlex.quote(str(selected_bag.parent))}
""",
            timeout=10.0,
        )
        assert result.returncode == 0, result.stderr
        selected.wait(timeout=5.0)
        assert selected.returncode == 0
        assert other.poll() is None, "有状态会话的兜底扫描不得越界停止另一会话"
    finally:
        for process in (selected, other):
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=5.0)
        for log in recorder_logs:
            log.close()


def test_start_state_is_persisted_before_wait_windows_and_qos_fallback_is_real():
    source = _script().read_text(encoding="utf-8") + "\n".join(
        path.read_text(encoding="utf-8")
        for path in sorted((_script().parent / "recording").glob("*.sh")))
    start = source.index("do_start()")

    assert source.index("arm_start_guard", start) < source.index(
        "ros2 launch sentry_simulation", start
    )
    assert source.index("write_state launch_started", start) < source.index(
        "等待 Nav2 lifecycle", start
    )
    assert source.index("write_state bag_started", start) < source.index("sleep 8", start)

    qos_begin = source.index("for t in \"${KNOWN_BEST_EFFORT[@]}\"", start)
    qos_end = source.index('>"${overrides}"', qos_begin)
    qos_block = source[qos_begin:qos_end]
    assert 'override_topics+=("${t}")' in qos_block

    # 后台 shell 不能把 SIGINT=ignore 继承给 launch/bag；退出后还必须以 bag info
    # 可读作为 finalize 契约，metadata 丢失时走官方 reindex 恢复。
    assert source.count("--default-signal=INT") >= 2
    assert "ensure_bag_readable" in source
    assert "ros2 bag reindex" in source

    # 默认模式必须明确叫瘦身，不能再次声称“全话题”。
    assert "| bag（全话题 + /rosout）" not in source


def test_start_forwards_self_filter_and_rejects_invalid_combinations_before_ros():
    source = (_script().parent / "recording" / "start.sh").read_text(encoding="utf-8")
    launch_at = source.index("ros2 launch sentry_simulation simulation_bringup.launch.py")
    assert '"mid360_self_filter:=${self_filter}"' in source[launch_at:launch_at + 400]
    assert "mid360_self_filter:=${self_filter}" in source[source.index("SESSION.md"):]

    for args, message in (
        ("--mid360-self-filter chassis_520_near", "只适用于 --lidar-mount inverted_520"),
        ("--mid360-self-filter chassis_520 --lidar-mount legacy", "只适用于 --lidar-mount inverted_520"),
        ("--mid360-self-filter bogus --lidar-mount inverted_520", "只能是 configured"),
        ("--mid360-self-filter", "缺少参数"),
    ):
        # setup_ros 被替换为失败桩：若校验没有先于它执行，返回码会变成 97。
        result = _run_sourced(f"setup_ros() {{ return 97; }}\ndo_start {args}")
        assert result.returncode == 2, (args, result.returncode, result.stderr)
        assert message in result.stdout + result.stderr, (args, result.stderr)
