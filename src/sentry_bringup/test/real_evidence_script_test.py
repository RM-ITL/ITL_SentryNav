"""scripts/record_real_evidence.sh 的契约测试。

背景：2026-09-09 建图发散时没有提前录制，故障前 IMU/点云永久丢失。本脚本就是
为下一次现场保证“移动之前已在录”。这里锁住它最容易退化的部分：

- 两种模式的话题清单必须始终包含原始输入（/livox/lidar、/sensor/mid360/imu），
  否则又会出现“录了 bag 但回放不了估计器”的取证缺口；
- 磁盘门禁必须在任何创建动作之前生效；
- dry-run 不得创建带时间戳的运行目录。

真实录制路径（ros2 bag record、Ctrl-C 收尾、quick_check）属于现场行为，
不在无 ROS 设备的单测范围内。
"""

import os
import subprocess
from pathlib import Path

REPO = Path(__file__).parents[3]
SCRIPT = REPO / "scripts" / "record_real_evidence.sh"

RAW_INPUT_TOPICS = (
    "/livox/lidar",
    "/livox/lidar/pointcloud",
    "/livox/imu",
    "/sensor/mid360/imu",
)
NAV_ONLY_TOPICS = (
    "/local_costmap/costmap_raw",
    "/global_costmap/costmap_raw",
    "/plan",
    "/navigate_to_pose/_action/status",
)
MAPPING_ALWAYS_TOPICS = (
    "/aft_mapped_to_init",
    "/odom",
    "/terrain_map",
    "/terrain_map_ext",
    "/mapping/scan",
    "/map",
    "/tf",
    "/tf_static",
    "/sensor/mid360/health",
    "/localization/status",
)


def run_script(args, env=None, timeout=30):
    result = subprocess.run(
        ["bash", str(SCRIPT), *args],
        cwd=REPO,
        env=env or os.environ.copy(),
        text=True,
        capture_output=True,
        timeout=timeout,
    )
    return result


def test_bash_syntax_and_help():
    assert subprocess.run(
        ["bash", "-n", str(SCRIPT)], check=False
    ).returncode == 0
    result = run_script(["--help"])
    assert result.returncode == 0
    assert "取证" in result.stdout
    assert "--mode" in result.stdout


def test_rejects_invalid_label_mode_and_numbers():
    assert run_script(["--label", "bad label!", "--mode", "mapping", "--dry-run"]).returncode == 2
    assert run_script(["--label", "ok", "--mode", "flying", "--dry-run"]).returncode == 2
    assert run_script(["--label", "ok", "--mode", "mapping", "--min-free-mib", "abc"]).returncode == 2
    assert run_script(["--label", "ok", "--mode", "mapping", "--max-bag-gib", "1.5"]).returncode == 2
    assert run_script(["--mode", "mapping", "--dry-run"]).returncode == 2


def test_mapping_topics_always_include_raw_inputs():
    result = run_script(["--label", "t", "--mode", "mapping", "--dry-run"])
    assert result.returncode == 0
    for topic in RAW_INPUT_TOPICS + MAPPING_ALWAYS_TOPICS:
        assert topic in result.stdout, topic
    # mapping 模式不录 Nav2 专属话题
    for topic in NAV_ONLY_TOPICS:
        assert topic not in result.stdout, topic
    # /path 无界增长且可由 /aft_mapped_to_init 重建，必须排除
    lines = [line.strip() for line in result.stdout.splitlines()]
    assert not any(line == "/path" for line in lines)


def test_navigation_topics_include_full_chain():
    result = run_script(["--label", "t", "--mode", "navigation", "--dry-run"])
    assert result.returncode == 0
    for topic in RAW_INPUT_TOPICS + NAV_ONLY_TOPICS:
        assert topic in result.stdout, topic
    for topic in ("/cmd_vel_nav2_result", "/cmd_vel_gated", "/cmd_vel",
                  "/safety_gate/status", "/sentry_bridge/status"):
        assert topic in result.stdout, topic


def test_dry_run_resolves_existing_qos_file_and_creates_no_run_dir(tmp_path):
    root = tmp_path / "real_runs"
    result = run_script(
        ["--label", "t", "--mode", "mapping", "--root", str(root), "--dry-run"]
    )
    assert result.returncode == 0
    qos_line = next(line for line in result.stdout.splitlines() if line.startswith("qos_file:"))
    qos_path = Path(qos_line.split(": ", 1)[1])
    assert qos_path.is_file()
    # dry-run 只允许创建 root 容器，不允许创建带时间戳的运行目录
    assert root.exists()
    assert list(root.iterdir()) == []


def test_disk_gate_fails_before_creating_run_dir(tmp_path):
    fake_bin = tmp_path / "fakebin"
    fake_bin.mkdir()
    (fake_bin / "df").write_text(
        "#!/bin/bash\necho Avail\necho 100\n", encoding="utf-8"
    )
    (fake_bin / "df").chmod(0o755)
    env = os.environ.copy()
    env["PATH"] = f"{fake_bin}:{env['PATH']}"
    root = tmp_path / "real_runs"
    result = run_script(
        ["--label", "t", "--mode", "mapping", "--root", str(root), "--dry-run"],
        env=env,
    )
    assert result.returncode == 1
    assert "剩余空间不足" in result.stderr
    assert list(root.iterdir()) == []
