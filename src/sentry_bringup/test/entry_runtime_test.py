"""Actual installed entry emission, receipt association and bounded capture."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
import yaml


def explicit_fixture(tmp_path):
    source = Path(__file__).parents[3] / 'src/sentry_config/test/fixtures/tuning_v2.yaml'
    data = yaml.safe_load(source.read_text())
    data['profiles']['first_trial']['values']['navigation']['validation']['xy_goal_tolerance_m'] = .12
    path = tmp_path / 'explicit.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def test_standalone_entry_real_parameters_match_and_receipt_cannot_be_reused(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "219")
    bundle = tmp_path / "bundle"
    attempt = tmp_path / "attempt"
    cli = [sys.executable, "-m", "sentry_bringup.plan_cli"]
    made = subprocess.run(
        cli + ["plan", "--entry", "standalone_frame", "--installed", "--output", str(bundle)],
        capture_output=True,
        text=True,
        timeout=20,
    )
    assert made.returncode == 0, made.stderr
    child = None
    try:
        with (tmp_path / "launch.log").open("w") as log:
            child = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "sentry_bringup",
                    "planned_entry.launch.py",
                    "bundle:=" + str(bundle),
                    "attempt_dir:=" + str(attempt),
                ],
                stdout=log,
                stderr=log,
                start_new_session=True,
            )
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if (attempt / "receipt.json").exists():
                receipt = json.loads((attempt / "receipt.json").read_text())
                if len(receipt["processes"]) == 2:
                    break
            assert child.poll() is None, (tmp_path / "launch.log").read_text()
            time.sleep(0.1)
        snapshot = tmp_path / "snapshot.json"
        captured = subprocess.run(
            cli
            + [
                "capture",
                "--plan",
                str(bundle),
                "--receipt",
                str(attempt / "receipt.json"),
                "--output",
                str(snapshot),
            ],
            capture_output=True,
            text=True,
            timeout=20,
        )
        assert captured.returncode == 0, (captured.stderr, snapshot.read_text())
        compared = subprocess.run(
            cli
            + [
                "compare",
                "--plan",
                str(bundle),
                "--snapshot",
                str(snapshot),
                "--receipt",
                str(attempt / "receipt.json"),
            ],
            capture_output=True,
            text=True,
            timeout=10,
        )
        assert compared.returncode == 0, compared.stdout + compared.stderr
        report = json.loads(compared.stdout)
        assert report["status"] == "MATCH_IN_SCOPE"
        assert all(
            row["expected"] == 0.5
            for row in report["parameters"]
            if row["parameter"] == "cmd_vel_timeout_s"
        )
        assert child.poll() is None
        from sentry_bringup.record_capture import PlanSnapshotTask

        record_dir = tmp_path / "record_capture"
        record_dir.mkdir()
        task = PlanSnapshotTask(record_dir, bundle, attempt / "receipt.json")
        try:
            deadline = time.monotonic() + 15
            while not task.done and time.monotonic() < deadline:
                task.poll()
                time.sleep(0.05)
            assert task.done and task.results["plan_snapshot"]["complete"]
        finally:
            task.poll(close=True)
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=3)
    stopped = tmp_path / "stopped.json"
    result = subprocess.run(
        cli
        + [
            "capture",
            "--plan",
            str(bundle),
            "--receipt",
            str(attempt / "receipt.json"),
            "--output",
            str(stopped),
        ],
        capture_output=True,
        text=True,
        timeout=10,
    )
    assert result.returncode != 0
    assert json.loads(stopped.read_text())["errors"]


@pytest.mark.parametrize('explicit', [False, True])
def test_full_entry_compiles_from_an_isolated_install_without_source(tmp_path, monkeypatch, explicit):
    import shutil
    from ament_index_python.packages import get_package_prefix

    packages = [
        "sentry_config",
        "sentry_bringup",
        "sentry_localization",
        "sentry_description",
        "sentry_sensor_pipeline",
        "sisyphus_nav",
        "sentry_frame_adapter",
        "sentry_bridge",
        "point_lio",
        "loam_interface",
        "terrain_analysis",
        "terrain_analysis_ext",
        "pb_nav2_plugins",
        "livox_ros_driver2",
    ]
    prefixes = []
    python = []
    for package in packages:
        target = tmp_path / "install" / package
        shutil.copytree(
            get_package_prefix(package), target, ignore=shutil.ignore_patterns("__pycache__")
        )
        prefixes.append(str(target))
        if package in ("sentry_config", "sentry_bringup"):
            python.append(str(target / "local/lib/python3.10/dist-packages"))
    monkeypatch.setenv(
        "AMENT_PREFIX_PATH", os.pathsep.join(prefixes + [os.environ.get("AMENT_PREFIX_PATH", "")])
    )
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join(python + [os.environ.get("PYTHONPATH", "")]))
    (tmp_path / "trial_isolated.pgm").write_bytes(b"P5\n10 10\n255\n" + bytes([254]) * 100)
    mapfile = tmp_path / "trial_isolated.yaml"
    mapfile.write_text(
        "image: trial_isolated.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "sentry_bringup.plan_cli",
            "plan",
            "--installed",
            "--entry",
            "first_trial/navigation",
            "--world",
            "trial_isolated",
            "--robot-radius",
            ".42",
            "--map",
            str(mapfile),
            "--output",
            str(tmp_path / 'bundle'),
            *(['--config', str(explicit_fixture(tmp_path))] if explicit else []),
        ],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report["support"] == "executable"
    assert len(report["plan"]["processes"]) == 21
    for key, row in report["plan"]["inputs"].items():
        if key.startswith("module/"):
            assert Path(row["resolved_path"]).is_relative_to(tmp_path / "install")
    if explicit:
        assert report['configuration']['config_origin'] == 'explicit_file'
        assert report['plan']['processes']['controller']['nodes']['/controller_server'][
            'xy_only_goal_checker.xy_goal_tolerance'] == .12
        # Explicit data does not waive implementation/plugin identity. Only corrupt
        # these disposable copies, then restore them; never touch G or /opt binaries.
        for prefix in ('module/sentry_config.core', 'plugin/pb_nav2_plugins/'):
            identity = next(row for key, row in report['plan']['inputs'].items() if key.startswith(prefix))
            path = Path(identity['path'])
            assert path.is_relative_to(tmp_path / 'install')
            before = path.read_bytes()
            try:
                path.write_bytes(before + b'\n# identity drift\n')
                checked = subprocess.run([sys.executable, '-c',
                    'import sys; from sentry_config.plan import load_bundle; '
                    'from sentry_bringup.entry import validate_entry; '
                    'validate_entry(load_bundle(sys.argv[1]), installed=True, inspect=True)',
                    str(tmp_path / 'bundle')], capture_output=True, text=True, timeout=30)
                assert checked.returncode != 0 and 'Installed identity changed' in checked.stderr
            finally:
                path.write_bytes(before)


@pytest.mark.parametrize('explicit', [False, True])
def test_installed_plan_accepts_map_install_links_into_workspace_source(tmp_path, monkeypatch, explicit):
    """symlink-install 让安装态 Python 模块与地图都成为指向本仓源码的链接（地图另有事务工具装链接）；
    installed 计划必须接受这两类链接，并拒绝地图链接到工作区之外的文件。"""
    import shutil
    from ament_index_python.packages import get_package_prefix

    packages = [
        "sentry_config",
        "sentry_bringup",
        "sentry_localization",
        "sentry_description",
        "sentry_sensor_pipeline",
        "sisyphus_nav",
        "sentry_frame_adapter",
        "sentry_bridge",
        "point_lio",
        "loam_interface",
        "terrain_analysis",
        "terrain_analysis_ext",
        "pb_nav2_plugins",
        "livox_ros_driver2",
    ]
    prefixes, python = [], []
    for package in packages:
        target = tmp_path / "install" / package
        shutil.copytree(
            get_package_prefix(package), target, ignore=shutil.ignore_patterns("__pycache__")
        )
        prefixes.append(str(target))
        if package in ("sentry_config", "sentry_bringup"):
            python.append(str(target / "local/lib/python3.10/dist-packages"))
    monkeypatch.setenv(
        "AMENT_PREFIX_PATH", os.pathsep.join(prefixes + [os.environ.get("AMENT_PREFIX_PATH", "")])
    )
    monkeypatch.setenv("PYTHONPATH", os.pathsep.join(python + [os.environ.get("PYTHONPATH", "")]))

    # 模拟 NUC 的 symlink-install：安装态 Python 包实际是指向工作区内源码的链接。
    linked_pkg = tmp_path / "install/sentry_config/local/lib/python3.10/dist-packages/sentry_config"
    moved_pkg = tmp_path / "src/sentry_config/sentry_config"
    moved_pkg.parent.mkdir(parents=True)
    shutil.move(str(linked_pkg), str(moved_pkg))
    linked_pkg.symlink_to(moved_pkg, target_is_directory=True)

    source = tmp_path / "src/sentry_localization/maps/reality"
    source.mkdir(parents=True)
    (source / "trial_linked.pgm").write_bytes(b"P5\n10 10\n255\n" + bytes([254]) * 100)
    (source / "trial_linked.yaml").write_text(
        "image: trial_linked.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    installed = tmp_path / "install/sentry_localization/share/sentry_localization/maps/reality"
    installed.mkdir(parents=True, exist_ok=True)
    for name in ("trial_linked.yaml", "trial_linked.pgm"):
        (installed / name).symlink_to(source / name)

    def plan():
        return subprocess.run(
            [
                sys.executable,
                "-m",
                "sentry_bringup.plan_cli",
                "plan",
                "--installed",
                "--entry",
                "first_trial/navigation",
                "--world",
                "trial_linked",
                "--robot-radius",
                ".42",
                *(['--config', str(explicit_fixture(tmp_path))] if explicit else []),
            ],
            cwd=tmp_path,
            capture_output=True,
            text=True,
            timeout=30,
        )

    result = plan()
    assert result.returncode == 0, result.stderr
    report = json.loads(result.stdout)
    assert report["support"] == "executable"
    resources = report["plan"]["resources"]
    assert resources["map_yaml"]["kind"] == "reference"
    assert Path(resources["map_yaml"]["path"]) == (source / "trial_linked.yaml").resolve()
    assert Path(resources["map_image"]["path"]) == (source / "trial_linked.pgm").resolve()

    outside = tmp_path / "outside.pgm"
    outside.write_bytes(b"P5\n10 10\n255\n" + bytes([1]) * 100)
    (installed / "trial_linked.pgm").unlink()
    (installed / "trial_linked.pgm").symlink_to(outside)
    result = plan()
    assert result.returncode != 0
    assert "越界" in result.stderr
