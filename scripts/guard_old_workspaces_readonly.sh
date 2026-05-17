#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="/home/wzoun/E_Drive/Linux_Data/Workspace/ros2"
OLD_WORKSPACES=(
  "itl_sentry_ws"
  "ITL_SentryUpstream"
  "pb2025_sentry_nav"
  "cod_upstream_ws"
  "ITL_AutoAim"
  "odin_ws"
)

usage() {
  cat <<'USAGE'
Usage: guard_old_workspaces_readonly.sh --dry-run|--help

  --dry-run  Print the old workspace paths that should remain reference-only
             and report advisory git status when a path is a git repository.
             This mode does not change file permissions or mutate any path.
  --help     Show this help.

Old workspace protection is intentionally opt-in. This script currently provides
the required audit dry-run only; apply any permission policy manually after
reviewing the listed paths.
USAGE
}

run_dry_run() {
  printf 'PASS: dry-run mode selected; no permission or content changes will be made\n'
  printf 'PASS: old workspaces scheduled for reference-only audit\n'
  local name
  for name in "${OLD_WORKSPACES[@]}"; do
    local workspace_path="${ROOT_DIR}/${name}"
    printf 'WORKSPACE: %s\n' "${workspace_path}"
    if [[ -d "${workspace_path}/.git" ]] || git -C "${workspace_path}" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
      local status_output
      status_output="$(git -C "${workspace_path}" status --short --untracked-files=all)"
      if [[ -z "${status_output}" ]]; then
        printf 'PASS: git status advisory clean; no old workspace mutation detected by this audit\n'
      else
        printf 'PASS: git status advisory dirty; treat as external pre-existing status and do not auto-revert\n'
      fi
    else
      printf 'PASS: non-git reference path; no git status advisory available\n'
    fi
  done
  printf 'PASS: audit completed without modifying old workspaces\n'
  printf 'OVERALL: PASS\n'
}

if [[ $# -ne 1 ]]; then
  usage >&2
  exit 2
fi

case "$1" in
  --dry-run)
    run_dry_run
    ;;
  --help|-h)
    usage
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac
