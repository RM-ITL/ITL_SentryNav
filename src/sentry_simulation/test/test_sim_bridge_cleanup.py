"""An owned planned PTY bridge must not escape simulation cleanup after launcher loss."""
import json
import os
from pathlib import Path
import pty
import shlex
import signal
import subprocess
import time
import tty

import pytest

REPO = Path(__file__).parents[3]
CLEANER = REPO / 'scripts/clean_sim_runtime.sh'


def _start_ticks(pid):
    try:
        fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
        return None if fields[0] == 'Z' else fields[19]
    except FileNotFoundError:
        return None


def _wait_stopped(pid, ticks, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if _start_ticks(pid) != ticks:
            return True
        time.sleep(.05)
    return False


def _clean_pty(attempts=20):
    """Allocate a pty whose slave a fresh open() can actually use.

    pts numbers are reused aggressively. A number whose previous incarnation is
    still referenced elsewhere can answer EBUSY to slave opens; the bridge then
    retries and fails closed, and the assertions below would misread that as a
    cleaner defect. Probe with the bridge's own open flags and park any
    unusable pty (kept open so the next allocation lands on a new number).
    """
    spare = []
    for _ in range(attempts):
        master, slave = pty.openpty()
        try:
            probe = os.open(os.ttyname(slave), os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError:
            spare.append((master, slave))
            continue
        os.close(probe)
        tty.setraw(slave)
        return master, slave, spare
    for spare_master, spare_slave in spare:
        os.close(spare_master)
        os.close(spare_slave)
    raise AssertionError('no clean pty number available for the bridge')


@pytest.mark.parametrize('damage_receipt', [False, True])
def test_planned_pty_orphan_is_cleaned_without_touching_another_session(tmp_path, damage_receipt):
    from sentry_bringup.entry import compile_entry
    from sentry_config.plan import materialize
    from sentry_config.resources import bind_resource

    root = tmp_path / 'sessions'
    session, other_session = root / 'sim_owned', root / 'sim_other'
    session.mkdir(parents=True)
    other_session.mkdir()
    master, slave, spare_ptys = _clean_pty()
    plan = compile_entry(dict(entry='production_sim', robot_radius=.42))
    bound = bind_resource(plan, 'pty', path=os.ttyname(slave), producer='sim_production_fixture',
                          evidence={'pid': os.getpid(), 'test': 'orphan_cleanup'})
    bundle = materialize(bound, session / 'pty_bound')
    env = dict(os.environ, ROS_DOMAIN_ID='225', ROS_LOCALHOST_ONLY='1',
               ITL_SENTRYNAV_SESSION_DIR=str(session), SESSIONS_ROOT=str(root))
    other = subprocess.Popen(['sleep', '90'], cwd=REPO,
                             env=dict(env, ITL_SENTRYNAV_SESSION_DIR=str(other_session)))
    child = None
    bridge_pid = ticks = None
    try:
        with (session / 'bridge.log').open('w') as log:
            child = subprocess.Popen(['ros2', 'launch', 'sentry_bringup', 'planned_entry.launch.py',
                        'bundle:=' + str(bundle), 'stage:=bridge',
                        'attempt_dir:=' + str(session / 'bridge_attempt')],
                        env=env, cwd=REPO, stdout=log, stderr=log, start_new_session=True)
        receipt = session / 'bridge_attempt/receipt.json'
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            if receipt.exists():
                row = json.loads(receipt.read_text()).get('processes', {}).get('bridge')
                if row:
                    bridge_pid, ticks = row['pid'], row['start_ticks']
                    break
            assert child.poll() is None, (session / 'bridge.log').read_text()
            time.sleep(.1)
        assert bridge_pid is not None, 'No bridge process receipt'
        assert _start_ticks(bridge_pid) == ticks
        argv = Path(f'/proc/{bridge_pid}/cmdline').read_bytes().split(b'\0')
        assert b'--params-file' in argv
        assert not any(b'device_name:=' in arg for arg in argv)
        # Kill only our launcher, leaving its independently identified bridge orphaned.
        child.kill()
        child.wait(timeout=5)
        assert _start_ticks(bridge_pid) == ticks, 'No orphan to exercise'
        if damage_receipt:
            original_receipt = receipt.read_bytes()
            damaged = json.loads(original_receipt)
            damaged['processes']['bridge']['start_ticks'] = 'wrong'
            receipt.write_text(json.dumps(damaged))
            refused = subprocess.run([str(CLEANER), '--clean-sim-only', str(session)],
                                     cwd=REPO, env=env, capture_output=True, text=True, timeout=20)
            (session / 'refused_cleanup.log').write_text(refused.stdout + refused.stderr)
            assert refused.returncode != 0 and 'PASS' not in refused.stdout
            assert '不能确认零残留' in refused.stderr
            assert _start_ticks(bridge_pid) == ticks, 'Unverified bridge was signaled'
            receipt.write_bytes(original_receipt)
        cleaned = subprocess.run([str(CLEANER), '--clean-sim-only', str(session)],
                                  cwd=REPO, env=env, capture_output=True, text=True, timeout=20)
        (session / 'cleanup.log').write_text(cleaned.stdout + cleaned.stderr)
        assert cleaned.returncode == 0, cleaned.stdout + cleaned.stderr
        assert _wait_stopped(bridge_pid, ticks), (
            'Cleaner reported success but retained the planned PTY bridge', cleaned.stdout, cleaned.stderr)
        assert other.poll() is None, 'Cleanup crossed the session boundary'
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=3)
        if bridge_pid is not None and _start_ticks(bridge_pid) == ticks:
            os.kill(bridge_pid, signal.SIGTERM)
            if not _wait_stopped(bridge_pid, ticks):
                os.kill(bridge_pid, signal.SIGKILL)
                assert _wait_stopped(bridge_pid, ticks)
        if other.poll() is None:
            other.terminate()
            other.wait(timeout=5)
        for spare_master, spare_slave in spare_ptys:
            os.close(spare_master)
            os.close(spare_slave)
        os.close(master)
        os.close(slave)
