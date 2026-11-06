#!/usr/bin/env python3
"""Bounded CPU/uplink pressure and repeated PTY replacement with wire evidence."""
import json
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time
import tty

from publish_isolation_test import Peer, fake
from std_srvs.srv import Trigger


def pump(peer, duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        peer.step()


def test_pressure_and_repeated_reconnect(tmp_path):
    peer = Peer(tmp_path, 'sentry_bridge/status', False)
    load = None
    report = {'cycles': []}
    try:
        peer.start()
        cpu = min(os.sched_getaffinity(0))
        subprocess.run(['taskset', '-apc', str(cpu), str(peer.proc.pid)], check=True, capture_output=True)
        load = subprocess.Popen(['taskset', '-c', str(cpu), 'python3', '-c', 'while True: pass'],
                                start_new_session=True)
        peer.uplink_period = .002  # All four uplink types, up to 500 Hz per type.
        (tmp_path / 'arm').touch()
        peer.until(lambda: (tmp_path / 'entered').exists())
        start = time.monotonic()
        pump(peer, 2.)
        (tmp_path / 'release').touch()
        peer.until(lambda: (tmp_path / 'leaving').exists())
        rss = []
        for _ in range(10):
            pump(peer, 1.)
            status = Path(f'/proc/{peer.proc.pid}/status').read_text()
            rss.append(int(next(s.split()[1] for s in status.splitlines() if s.startswith('VmRSS:'))))
        end = time.monotonic()
        metrics = {}
        for header in peer.frames:
            times = [start] + [t for t,p in peer.frames[header] if start <= t <= end] + [end]
            gap = max(b-a for a,b in zip(times,times[1:]))
            metrics[hex(header)] = dict(count=len(times)-2, max_gap_s=gap)
            report.update(pressure=metrics, rss_kib=rss)
            assert len(times) > 100 and gap < fake.TIMEOUT_S[header], metrics
        assert max(rss[3:]) - min(rss[3:]) < 8192, 'RSS grew by more than 8 MiB after warmup'
        assert peer.observed_timeouts == 0
        # Stop the CPU contender before testing repeated device-loss recovery.
        os.killpg(load.pid, signal.SIGTERM)
        load.wait(timeout=3)
        report.update(pressure=metrics, rss_kib=rss)
        for cycle in range(6):
            peer.command = .3
            peer.until(lambda: abs(struct.unpack('<fff', peer.frames[0xA1][-1][1])[0]-.3)<1e-5)
            peer.injected_flags = 1
            peer.until(lambda: 'current_timeout_flags=0x01' in peer.status.diagnostic)
            peer.command = None
            peer.injected_flags = 0
            os.close(peer.master)
            os.close(peer.slave)
            peer.master, peer.slave = pty.openpty()
            tty.setraw(peer.slave)
            os.set_blocking(peer.master, False)
            peer.device.unlink()
            peer.device.symlink_to(os.ttyname(peer.slave))
            peer.parser = fake.Parser()
            peer.last_rx = {}
            peer.counts = {header: 0 for header in peer.frames}
            began = time.monotonic()
            # The replacement peer waits for host open before sending; do not
            # fill an unopened PTY input queue while the reconnect timer runs.
            peer.uplink_headers = set()
            peer.until(lambda: all(peer.counts.values()), timeout=8)
            peer.uplink_headers = {0xB1, 0xB2, 0xB3, 0xB4}
            peer.until(lambda: peer.status_received > began and peer.status.online and
                       'current_timeout_flags=0x00' in peer.status.diagnostic, timeout=8)
            pump(peer, .3)
            rows = [p for t,p in peer.frames[0xA1] if t > began]
            assert rows and all(struct.unpack('<fff', p)==(0,0,0) for p in rows), 'old command replayed'
            for header in (0xA2, 0xA3):
                rows = [p for t,p in peer.frames[header] if t > began]
                assert rows and all(p[-2:] == bytes(2) for p in rows), 'old permit replayed'
            assert peer.status.degraded and 'history_timeout_flags=0x01' in peer.status.diagnostic
            peer.until(peer.reset.service_is_ready)
            response = peer.reset.call_async(Trigger.Request())
            peer.until(response.done)
            assert response.result().success
            peer.until(lambda: not peer.status.degraded)
            report['cycles'].append(dict(index=cycle, reconnect_s=time.monotonic()-began))
        assert not (tmp_path / 'expired').exists()
        report['passed'] = True
    finally:
        if load is not None and load.poll() is None:
            os.killpg(load.pid, signal.SIGTERM)
            load.wait(timeout=3)
        (tmp_path / 'metrics.json').write_text(json.dumps(report, indent=2))
        peer.close()
