"""Recorder adapter retaining one bounded native plan capture; never retries a pending call."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


class PlanSnapshotTask:
    def __init__(self, directory, bundle, receipt, timeout=3.0):
        self.directory = Path(directory)
        import shutil
        from sentry_config.plan import load_bundle

        load_bundle(bundle)
        shutil.copytree(bundle, self.directory / "plan_bundle")
        load_bundle(self.directory / "plan_bundle", allow_relocated=True)
        shutil.copy2(receipt, self.directory / "plan_receipt.json")
        self.output = self.directory / "plan_snapshot.json"
        self.results = {}
        self.done = False
        self.log = (self.directory / "plan_snapshot.log").open("w")
        self.deadline = time.monotonic() + 65
        try:
            self.child = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "sentry_bringup.plan_cli",
                    "capture",
                    "--plan",
                    str(bundle),
                    "--receipt",
                    str(receipt),
                    "--timeout",
                    str(min(timeout, 30.0)),
                    "--output",
                    str(self.output),
                ],
                stdout=self.log,
                stderr=self.log,
                start_new_session=True,
            )
        except Exception:
            self.log.close()
            raise

    def poll(self, close=False):
        if self.done:
            return
        expired = (close or time.monotonic() >= self.deadline) and self.child.poll() is None
        if self.child.poll() is None and not expired:
            return
        if self.child.poll() is None:
            os.killpg(self.child.pid, signal.SIGTERM)
            try:
                self.child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                os.killpg(self.child.pid, signal.SIGKILL)
                self.child.wait(timeout=3)
        self.log.close()
        self.done = True
        self.results = {
            "plan_snapshot": dict(
                exit_code=self.child.returncode,
                timed_out=expired,
                file=self.output.name,
                plan="plan_bundle",
                receipt="plan_receipt.json",
                complete=self.child.returncode == 0 and self.output.is_file(),
            )
        }
