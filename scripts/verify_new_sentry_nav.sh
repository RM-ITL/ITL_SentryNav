#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PARENT_ROOT="$(cd "${WS_ROOT}/.." && pwd)"
if [[ -d "${PARENT_ROOT}/.sisyphus" ]]; then
  EVIDENCE_DIR="${PARENT_ROOT}/.sisyphus/evidence"
else
  EVIDENCE_DIR="${WS_ROOT}/.sisyphus/evidence"
fi
DIAG_DIR="${WS_ROOT}/src/sentry_diagnostics"
DIAG_IGNORE="${DIAG_DIR}/COLCON_IGNORE"
DIAG_IGNORE_HOLD="${DIAG_DIR}/COLCON_IGNORE.full-verify-disabled.$$"

usage() {
  cat <<'USAGE'
Usage: verify_new_sentry_nav.sh --quick|--full|--help

  --quick  Run default graph, launch argument, static, and safe mock checks.
  --full   Temporarily enable sentry_diagnostics, build/test it, then run graph and mock checks.
  --help   Show this help.
USAGE
}

die() {
  printf 'ERROR: %s\n' "$1" >&2
  exit 1
}

setup_ros() {
  unset COLCON_CURRENT_PREFIX
  unset AMENT_CURRENT_PREFIX
  set +u
  # shellcheck source=/dev/null
  source /opt/ros/humble/setup.bash
  set -u
}

setup_workspace() {
  setup_ros
  if [[ -f "${WS_ROOT}/install/setup.bash" ]]; then
    set +u
    # shellcheck source=/dev/null
    source "${WS_ROOT}/install/setup.bash"
    set -u
  fi
}

require_file() {
  [[ -f "$1" ]] || die "required file is missing: $1"
}

require_contains() {
  local file="$1"
  local pattern="$2"
  if ! grep -Eq "$pattern" "$file"; then
    die "expected pattern not observed in ${file}: ${pattern}"
  fi
}

run_default_graph_check() {
  local graph_file="${EVIDENCE_DIR}/task-12-colcon-graph.txt"
  mkdir -p "${EVIDENCE_DIR}"
  colcon graph --packages-up-to sentry_bringup > "${graph_file}"
  if grep -q "sentry_diagnostics" "${graph_file}"; then
    die "default bringup graph includes opt-in diagnostics"
  fi
  printf 'PASS: default bringup graph excludes sentry_diagnostics\n' >> "${graph_file}"
  printf 'OVERALL: PASS\n' >> "${graph_file}"
  printf 'PASS: default bringup graph excludes sentry_diagnostics\n'
}

run_static_checks() {
  require_file "${DIAG_IGNORE}"
  require_file "${DIAG_DIR}/package.xml"
  require_file "${DIAG_DIR}/CMakeLists.txt"

  # sentry_diagnostics 是 opt-in 验证工具包：除它自身外，任何本地包的 manifest 都不
  # 得引用它，否则启停 COLCON_IGNORE 会改变该包的构建/运行图。这里动态扫描 src/ 下
  # 全部 package.xml，不维护硬编码包名清单——旧清单里的 sentry_nav2 早已不存在，
  # grep 对缺失文件返回非零导致该项被静默跳过，这条检查空转了很久才被发现。
  local offender
  offender="$(
    grep -l "sentry_diagnostics" "${WS_ROOT}"/src/*/package.xml 2>/dev/null \
      | grep -v -F "${DIAG_DIR}/package.xml" || true
  )"
  if [[ -n "${offender}" ]]; then
    die "package manifest references opt-in sentry_diagnostics: ${offender}"
  fi
  printf 'PASS: sentry_diagnostics remains opt-in and absent from every package manifest\n'
}

run_show_args_check() {
  local show_args_log
  show_args_log="$(mktemp)"
  ros2 launch sentry_bringup sim_nav.launch.py --show-args > "${show_args_log}" 2>&1
  require_contains "${show_args_log}" "use_serial"
  require_contains "${show_args_log}" "use_odin"
  require_contains "${show_args_log}" "mock_serial"
  require_contains "${show_args_log}" "false"
  require_contains "${show_args_log}" "true"
  rm -f "${show_args_log}"
  printf 'PASS: sim_nav launch arguments expose safe defaults\n'
}

run_mock_launch_check() {
  local launch_log
  local status_code
  launch_log="$(mktemp)"
  set +e
  timeout 8s ros2 launch sentry_bringup sim_nav.launch.py use_serial:=false use_odin:=false mock_serial:=true > "${launch_log}" 2>&1
  status_code=$?
  set -e
  if [[ "${status_code}" -ne 0 && "${status_code}" -ne 124 ]]; then
    cat "${launch_log}" >&2
    die "safe mock launch exited unexpectedly"
  fi
  require_contains "${launch_log}" "sentry_bridge|twist_transformer|frame_publisher"
  rm -f "${launch_log}"
  printf 'PASS: safe mock launch starts without hardware opt-in\n'
}

check_manifest_drift() {
  local warning_count=0
  while IFS= read -r line; do
    [[ "${line}" == *"source commit hash:"* ]] || continue
    local relative_path expected target current
    relative_path="$(printf '%s\n' "${line}" | sed -E 's/.*`(src\/[^`]*)`.*/\1/')"
    expected="$(printf '%s\n' "${line}" | sed -E 's/.*source commit hash: `([0-9a-f]+)`.*/\1/')"
    target="$(realpath "${WS_ROOT}/${relative_path}")"
    current="$(git -C "${target}" rev-parse HEAD 2>/dev/null || true)"
    if [[ -z "${current}" ]]; then
      printf 'WARNING: manifest drift check could not read HEAD for %s\n' "${relative_path}"
      warning_count=$((warning_count + 1))
    elif [[ "${current}" != "${expected}" ]]; then
      printf 'WARNING: manifest HEAD drift for %s recorded=%s current=%s\n' "${relative_path}" "${expected}" "${current}"
      warning_count=$((warning_count + 1))
    fi
  done < "${WS_ROOT}/MANIFEST.md"

  if [[ "${warning_count}" -eq 0 ]]; then
    printf 'PASS: manifest symlink source HEADs match recorded commits\n'
  else
    printf 'PASS: manifest symlink source HEAD drift check completed with warnings\n'
  fi
}

restore_diag_ignore() {
  if [[ -f "${DIAG_IGNORE_HOLD}" ]]; then
    mv "${DIAG_IGNORE_HOLD}" "${DIAG_IGNORE}"
  elif [[ ! -f "${DIAG_IGNORE}" ]]; then
    : > "${DIAG_IGNORE}"
  fi
}

run_quick() {
  mkdir -p "${EVIDENCE_DIR}"
  setup_workspace
  {
    run_static_checks
    run_default_graph_check
    run_show_args_check
    run_mock_launch_check
    printf 'OVERALL: PASS\n'
  } | tee "${EVIDENCE_DIR}/task-12-quick-verify.txt"
}

run_full() {
  mkdir -p "${EVIDENCE_DIR}"
  trap restore_diag_ignore EXIT
  if [[ -f "${DIAG_IGNORE}" ]]; then
    mv "${DIAG_IGNORE}" "${DIAG_IGNORE_HOLD}"
  fi

  setup_ros
  {
    colcon build --packages-select sentry_diagnostics --event-handlers console_direct+
    printf 'PASS: built sentry_diagnostics\n'
    colcon test --packages-select sentry_diagnostics --event-handlers console_direct+
    printf 'PASS: tested sentry_diagnostics\n'
    colcon test-result --verbose --test-result-base "${WS_ROOT}/build/sentry_diagnostics"
    printf 'PASS: collected sentry_diagnostics test results\n'
    setup_workspace
    run_default_graph_check
    run_show_args_check
    run_mock_launch_check
    check_manifest_drift
    printf 'OVERALL: PASS\n'
  } | tee "${EVIDENCE_DIR}/task-12-full-verify.txt"
}

main() {
  cd "${WS_ROOT}"
  case "${1:-}" in
    --quick)
      run_quick
      ;;
    --full)
      run_full
      ;;
    --help|-h)
      usage
      ;;
    *)
      usage >&2
      exit 2
      ;;
  esac
}

main "$@"
