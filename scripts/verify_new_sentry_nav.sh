#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
DIAG_DIR="${WS_ROOT}/src/sentry_diagnostics"

usage() {
  cat <<'USAGE'
用法: verify_new_sentry_nav.sh <层次> [包名...]
  --static       来源锁、opt-in 边界、构建图、主入口与旧 mock 参数显示；不启动节点
  --packages <包...>  运行指定已构建包的测试，逐包收集结果
  --mock-smoke   旧 sim_nav 的进程存活、mock 状态与时间推进；不代表导航
  --main-smoke   competition 无雷达输入、mock 串口、启动保持下的接线与零速
  --simulation  完整仿真链的六项判据：高度、地形几何、时间戳、导航闭环、绕障、安全门
  --diagnostics 独立 staging 中构建/测试可选诊断；保留源码 COLCON_IGNORE
  --quick        兼容映射：--static + --mock-smoke
  --full         兼容映射：--diagnostics + --quick（不是完整仿真）
  -h, --help     显示帮助，不执行检查

结果写入 outputs/verification/<时间_PID>/；可用 SENTRY_VERIFY_OUTPUT_ROOT 指定父目录。
运行检查使用独立域 SENTRY_VERIFY_DOMAIN_ID（默认 223）与 localhost，不连接硬件。
各层独立报告覆盖范围；仿真六项不包含长时漂移、独立 IMU 或云台专项。
USAGE
}

die() { printf 'ERROR: %s\n' "$1" >&2; return 1; }
setup_ros() {
  unset COLCON_CURRENT_PREFIX AMENT_CURRENT_PREFIX
  set +u
  source /opt/ros/humble/setup.bash
  set -u
}
setup_workspace() {
  setup_ros
  [[ -f "${WS_ROOT}/install/local_setup.bash" ]] || { die '本工作区尚未安装，请先构建'; return 1; }
  set +u
  source "${WS_ROOT}/install/local_setup.bash"
  set -u
}

run_static_checks() {
  python3 "${WS_ROOT}/scripts/check_source_lock.py" --workspace "${WS_ROOT}"
  python3 - "${WS_ROOT}" <<'PY'
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
root=Path(sys.argv[1]); optional={'sentry_diagnostics','sentry_odin_overlay'}
for name in optional:
    assert (root/'src'/name/'COLCON_IGNORE').is_file(), name+' 必须保持 opt-in'
for manifest in (root/'src').glob('*/package.xml'):
    if manifest.parent.name in optional: continue
    tree=ET.parse(manifest)
    for element in tree.getroot():
        assert not ('depend' in element.tag and element.text in optional), str(manifest)+' 引入 opt-in 包'
print('PASS: opt-in 源码与依赖边界')
PY
  colcon graph --base-paths "${WS_ROOT}/src" --packages-up-to sentry_bringup > "${EVIDENCE_DIR}/graph.txt"
  if grep -Eq 'sentry_diagnostics|sentry_odin_overlay' "${EVIDENCE_DIR}/graph.txt"; then
    die '默认构建图含 opt-in 包'; return 1
  fi
  local launch
  for launch in competition sim_nav; do
    ros2 launch sentry_bringup "${launch}.launch.py" --show-args > "${EVIDENCE_DIR}/${launch}_args.txt" 2>&1
    grep -q 'mock_serial' "${EVIDENCE_DIR}/${launch}_args.txt" || { die '参数显示缺少串口契约'; return 1; }
  done
  printf 'PASS: 静态来源/图/主入口参数；未启动业务节点\n'
}

run_mock_launch_check() {
  python3 "${WS_ROOT}/scripts/launch_smoke.py" --scene mock --duration 10 \
    --output "${EVIDENCE_DIR}/mock_smoke.json"
}
run_main_smoke() {
  python3 "${WS_ROOT}/scripts/launch_smoke.py" --scene main --duration 15 \
    --output "${EVIDENCE_DIR}/main_smoke.json"
}
run_package_tests() {
  local package
  for package in "$@"; do
    [[ -d "${WS_ROOT}/build/${package}" ]] || { die "包未构建: ${package}"; return 1; }
  done
  colcon test --base-paths "${WS_ROOT}/src" --packages-select "$@" --return-code-on-test-failure --event-handlers console_direct+
  for package in "$@"; do
    colcon test-result --verbose --test-result-base "${WS_ROOT}/build/${package}"
    python3 - "${WS_ROOT}/build/${package}" <<'PY'
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
root=Path(sys.argv[1])/'test_results'
count=sum(len(ET.parse(path).getroot().findall('.//testcase')) for path in root.rglob('*.xml'))
if not count:
    raise SystemExit('未取得任何用例结果，不能将空测试集报告为通过：'+str(root))
print('已记录的包级用例数：',count)
PY
  done
}
run_diagnostics() {
  local staging="${EVIDENCE_DIR}/diagnostics"
  mkdir -p "${staging}/src/sentry_diagnostics"
  rsync -a --exclude=COLCON_IGNORE --exclude=build --exclude=install --exclude=log \
    "${DIAG_DIR}/" "${staging}/src/sentry_diagnostics/"
  colcon --log-base "${staging}/log" build --base-paths "${staging}/src" \
    --build-base "${staging}/build" --install-base "${staging}/install" \
    --packages-select sentry_diagnostics --event-handlers console_direct+
  colcon --log-base "${staging}/log" test --base-paths "${staging}/src" \
    --build-base "${staging}/build" --install-base "${staging}/install" \
    --packages-select sentry_diagnostics --return-code-on-test-failure --event-handlers console_direct+
  colcon test-result --verbose --test-result-base "${staging}/build/sentry_diagnostics"
  printf 'PASS: 独立诊断 staging，源码 opt-in 状态未改变\n'
}

run_layer() {
  case "$1" in
    --static) run_static_checks ;;
    --packages) shift; run_package_tests "$@" ;;
    --mock-smoke) run_mock_launch_check ;;
    --main-smoke) run_main_smoke ;;
    --simulation) python3 "${WS_ROOT}/scripts/simulation_suite.py" --output "${EVIDENCE_DIR}" ;;
    --diagnostics) run_diagnostics ;;
    --quick) run_static_checks; run_mock_launch_check ;;
    --full) run_diagnostics; run_static_checks; run_mock_launch_check ;;
  esac
}

main() {
  local mode="${1:-}" argument status
  local -a pipeline_status
  for argument in "$@"; do
    if [[ "$argument" == --help || "$argument" == -h ]]; then usage; return 0; fi
  done
  case "$mode" in
    --packages)
      (( $# >= 2 )) || { usage >&2; return 2; }
      for argument in "${@:2}"; do
        [[ "$argument" =~ ^[A-Za-z][A-Za-z0-9_]*$ ]] || { usage >&2; return 2; }
      done ;;
    --static|--mock-smoke|--main-smoke|--simulation|--diagnostics|--quick|--full)
      (( $# == 1 )) || { usage >&2; return 2; } ;;
    *) usage >&2; return 2 ;;
  esac
  cd "${WS_ROOT}"
  EVIDENCE_DIR="${SENTRY_VERIFY_OUTPUT_ROOT:-${WS_ROOT}/outputs/verification}/$(date +%Y%m%d_%H%M%S)_$$"
  mkdir -p "${EVIDENCE_DIR}"
  printf '验证层次: %s\n证据: %s\n' "$mode" "$EVIDENCE_DIR"
  export ROS_DOMAIN_ID="${SENTRY_VERIFY_DOMAIN_ID:-223}" ROS_LOCALHOST_ONLY=1
  export ROS_LOG_DIR="${EVIDENCE_DIR}/ros_logs"
  if [[ "$mode" == --diagnostics ]]; then setup_ros; else setup_workspace; fi
  # 用子 shell 的 errexit 保留每一步的失败，不让 tee 或复合命令掩盖退出码。
  set +e
  (set -e; run_layer "$@") 2>&1 | tee "${EVIDENCE_DIR}/result.log"
  pipeline_status=("${PIPESTATUS[@]}")
  status=${pipeline_status[0]}
  (( status != 0 || pipeline_status[1] == 0 )) || status=${pipeline_status[1]}
  set -e
  python3 - "${WS_ROOT}" "${EVIDENCE_DIR}" "$mode" "$status" <<'PY'
from pathlib import Path
from datetime import datetime
import json,subprocess,sys
root,output,layer,status=sys.argv[1:]
report={'layer':layer,'status':int(status),'passed':int(status)==0,
        'finished_at':datetime.now().astimezone().isoformat(),
        'git_head':subprocess.check_output(['git','-C',root,'rev-parse','HEAD'],text=True).strip(),
        'git_dirty':bool(subprocess.check_output(['git','-C',root,'status','--porcelain'],text=True).strip())}
(Path(output)/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
print(('PASS' if report['passed'] else 'FAIL')+': '+layer+'；仅覆盖该层列明的检查。')
PY
  return "$status"
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then main "$@"; fi
