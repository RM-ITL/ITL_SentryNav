#!/usr/bin/env bash
# verify_params.sh — sisyphus_nav deployment verification script
# Checks that all required packages, configs, and plugins are in place.
# Exit 0 if all checks pass, 1 if any fail.

set -euo pipefail

PASS_COUNT=0
FAIL_COUNT=0

pass() {
    echo "[PASS] $1"
    PASS_COUNT=$((PASS_COUNT + 1))
}

fail() {
    echo "[FAIL] $1"
    FAIL_COUNT=$((FAIL_COUNT + 1))
}

# ── Workspace resolution ──────────────────────────────────────────────
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="${SCRIPT_DIR}"
while [ "${WS_ROOT}" != "/" ] && [ ! -f "${WS_ROOT}/install/setup.bash" ]; do
    WS_ROOT="$(dirname "${WS_ROOT}")"
done
if [ "${WS_ROOT}" = "/" ]; then
    echo "[FAIL] Cannot find workspace root (install/setup.bash not found in any parent)"
    exit 1
fi

# ── Source ROS 2 Humble ──────────────────────────────────────────────
set +eu
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash 2>/dev/null
elif [ -f /opt/ros/humble/setup.zsh ]; then
    source /opt/ros/humble/setup.zsh 2>/dev/null
else
    fail "ROS 2 Humble setup not found at /opt/ros/humble/"
fi
set -eu

# ── Source workspace ──────────────────────────────────────────────────
set +eu
if [ -f "${WS_ROOT}/install/setup.bash" ]; then
    source "${WS_ROOT}/install/setup.bash" 2>/dev/null
elif [ -f "${WS_ROOT}/install/setup.zsh" ]; then
    source "${WS_ROOT}/install/setup.zsh" 2>/dev/null
else
    fail "Workspace install/setup not found at ${WS_ROOT}/install/"
fi
set -eu

echo "========================================"
echo " sisyphus_nav — Deployment Verification"
echo "========================================"
echo ""

# ── Check 1: sisyphus_nav package exists ─────────────────────────────
PKG_SHARE=""
if ros2 pkg prefix sisyphus_nav >/dev/null 2>&1; then
    PKG_SHARE="$(ros2 pkg prefix sisyphus_nav)/share/sisyphus_nav"
    pass "sisyphus_nav package found at $(ros2 pkg prefix sisyphus_nav)"
else
    fail "sisyphus_nav package not found. Did you build and source?"
fi

# ── Check 2: nav2_params.yaml accessible and valid YAML ───────────────
PARAMS_FILE="${PKG_SHARE}/config/nav2_params.yaml"
if [ -f "${PARAMS_FILE}" ]; then
    if python3 -c "import yaml; yaml.safe_load(open('${PARAMS_FILE}'))" 2>/dev/null; then
        pass "nav2_params.yaml is valid YAML"
    else
        fail "nav2_params.yaml exists but is not valid YAML"
    fi
else
    fail "nav2_params.yaml not found at ${PARAMS_FILE}"
fi

# ── Check 3: Behavior tree XML well-formed ───────────────────────────
BT_DIR="${PKG_SHARE}/behavior_trees"
BT_FOUND=false
if [ -d "${BT_DIR}" ]; then
    for xml_file in "${BT_DIR}"/*.xml; do
        [ -f "${xml_file}" ] || continue
        BT_FOUND=true
        if command -v xmllint >/dev/null 2>&1; then
            if xmllint --noout "${xml_file}" 2>/dev/null; then
                pass "Behavior tree XML well-formed: $(basename "${xml_file}")"
            else
                fail "Behavior tree XML malformed: $(basename "${xml_file}")"
            fi
        else
            # Fallback: basic well-formedness check with python
            if python3 -c "
import xml.etree.ElementTree as ET
ET.parse('${xml_file}')
" 2>/dev/null; then
                pass "Behavior tree XML well-formed (python check): $(basename "${xml_file}")"
            else
                fail "Behavior tree XML malformed: $(basename "${xml_file}")"
            fi
        fi
    done
    if [ "${BT_FOUND}" = false ]; then
        fail "No .xml files found in behavior_trees/"
    fi
else
    fail "behavior_trees directory not found at ${BT_DIR}"
fi

# ── Check 4: Required Nav2 packages installed ────────────────────────
NAV2_PKGS=(
    nav2_controller
    nav2_planner
    nav2_behaviors
    nav2_bt_navigator
    nav2_costmap_2d
    nav2_amcl
    nav2_smoother
    nav2_waypoint_follower
    nav2_lifecycle_manager
)

for pkg in "${NAV2_PKGS[@]}"; do
    if ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
        pass "Required package installed: ${pkg}"
    else
        fail "Required package missing: ${pkg}"
    fi
done

# ── Check 5: pb_nav2_plugins available ───────────────────────────────
if ros2 pkg prefix pb_nav2_plugins >/dev/null 2>&1; then
    pass "pb_nav2_plugins package found"
else
    fail "pb_nav2_plugins package not found"
fi

# ── Check 6: MPPI controller configured ──────────────────────────────
if [ -f "${PARAMS_FILE}" ]; then
    if grep -q 'mppi::critics::MPPIController\|mppi::MPPIController\|nav2_mppi_controller::MPPIController\|plugin.*[Mm]ppi' "${PARAMS_FILE}" 2>/dev/null; then
        pass "MPPI controller configured in nav2_params.yaml"
    else
        fail "MPPI controller not found in nav2_params.yaml"
    fi
else
    fail "Cannot check MPPI configuration — nav2_params.yaml missing"
fi

# ── Check 7: SmacPlanner2D configured ────────────────────────────────
if [ -f "${PARAMS_FILE}" ]; then
    if grep -q 'SmacPlanner2D' "${PARAMS_FILE}" 2>/dev/null; then
        pass "SmacPlanner2D configured in nav2_params.yaml"
    else
        fail "SmacPlanner2D not found in nav2_params.yaml"
    fi
else
    fail "Cannot check SmacPlanner2D configuration — nav2_params.yaml missing"
fi

# ── Check 8: BackUpFreeSpace configured ──────────────────────────────
if [ -f "${PARAMS_FILE}" ]; then
    if grep -q 'BackUpFreeSpace' "${PARAMS_FILE}" 2>/dev/null; then
        pass "BackUpFreeSpace behavior configured in nav2_params.yaml"
    else
        fail "BackUpFreeSpace behavior not found in nav2_params.yaml"
    fi
else
    fail "Cannot check BackUpFreeSpace configuration — nav2_params.yaml missing"
fi

# ── Check 9: odom_bridge executable installed ─────────────────────────
if ros2 pkg executables sisyphus_nav 2>/dev/null | grep -q odom_bridge; then
    pass "odom_bridge executable installed"
else
    fail "odom_bridge executable not found in sisyphus_nav"
fi

# ── Summary ───────────────────────────────────────────────────────────
echo ""
echo "========================================"
echo " Results: ${PASS_COUNT} passed, ${FAIL_COUNT} failed"
echo "========================================"

if [ "${FAIL_COUNT}" -eq 0 ]; then
    echo "ALL CHECKS PASSED"
    exit 0
else
    echo "SOME CHECKS FAILED"
    exit 1
fi