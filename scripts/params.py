#!/usr/bin/env python3
"""Source-tree entry for the same pure resolver used by installed ROS launches."""
from pathlib import Path
import sys
import subprocess

WORKSPACE = Path(__file__).resolve().parents[1]
# Installed planning must load the installed compiler, not just installed YAML.
# Dispatch before importing source sentry_config; the child inherits only the
# caller's explicitly sourced ROS environment.
_PLAN_COMMAND = len(sys.argv) > 1 and (sys.argv[1] in ("plan", "compare", "capture") or
                                     (sys.argv[1] == "explain" and any(
                                         a == "--plan" or a.startswith("--plan=") for a in sys.argv)))
if __name__ == "__main__" and _PLAN_COMMAND and ("--installed" in sys.argv or sys.argv[1] == "capture"):
    raise SystemExit(subprocess.call([sys.executable, "-m", "sentry_bringup.plan_cli", *sys.argv[1:]]))
if __name__ == "__main__" and "--installed" in sys.argv and any(
        a == "--config" or a.startswith("--config=") for a in sys.argv):
    # Call main explicitly: the previous installed CLI had no __main__ block.
    # Old parsers must reject the new option, not silently exit 0 without output.
    raise SystemExit(subprocess.call([sys.executable, "-c",
        "import sys; from sentry_config.cli import main; raise SystemExit(main(sys.argv[1:]))",
        *sys.argv[1:]]))
sys.path.insert(0, str(WORKSPACE / "src/sentry_config"))

from sentry_config.cli import check, main  # noqa: E402
from sentry_config.core import ConfigRepository  # noqa: E402


if __name__ == "__main__":
    if _PLAN_COMMAND:
        sys.path.insert(0, str(WORKSPACE / "src/sentry_bringup"))
        from sentry_bringup.plan_cli import main as plan_main
        arguments = sys.argv[1:]
        if arguments[0] == "plan" and not any(a == "--workspace" or a.startswith("--workspace=") for a in arguments):
            arguments += ["--workspace", str(WORKSPACE)]
        raise SystemExit(plan_main(arguments))
    raise SystemExit(main(workspace=WORKSPACE))
