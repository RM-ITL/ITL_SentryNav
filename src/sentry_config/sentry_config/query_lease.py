"""Local ROS-domain query ownership, shared by plan capture, readiness and legacy recording."""
import fcntl
import os
from pathlib import Path
import time


def acquire(timeout=0.0):
    domain = os.environ.get("ROS_DOMAIN_ID", "0")
    if not domain.isdigit():
        raise ValueError("Invalid ROS domain")
    root = Path("/run/user") / str(os.getuid())
    if not root.is_dir():
        root = Path("/tmp")
    path = root / ("sentry_plan_capture_" + str(os.getuid()) + "_" + domain + ".lock")
    descriptor = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    deadline = time.monotonic() + timeout
    while True:
        try:
            fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return descriptor
        except BlockingIOError:
            if time.monotonic() >= deadline:
                os.close(descriptor)
                return None
            time.sleep(min(0.05, max(0.0, deadline - time.monotonic())))


def release(descriptor):
    if descriptor is not None:
        os.close(descriptor)
