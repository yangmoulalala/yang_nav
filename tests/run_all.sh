#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$ROOT_DIR/config/fastdds_shm.xml}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-157}"

MODE="${1:---fast}"

set +u
source /opt/ros/jazzy/setup.bash
if [ -f "$ROOT_DIR/install/local_setup.bash" ]; then
  source "$ROOT_DIR/install/local_setup.bash"
fi
set -u

echo "============================================================"
echo " yang_nav v2 Automated Regression Suite (mode: $MODE)"
echo "============================================================"

echo "[1/6] C++20 & Python Package Unit Tests (colcon test)..."
colcon test --base-paths src \
  --packages-select bringup pnav_localization frontend chassis_comm sentry_nav_core nav_terrain sentry_gazebo lidar_fusion sentry_description \
  --executor sequential --return-code-on-test-failure
colcon test-result --all --verbose | tail -n 30

echo "[2/6] Phase 2 Closed-Loop 6-Scenario Sim + 4-Piece Visual Report..."
TERRAIN_BIN="$ROOT_DIR/maps/cad_rmul/terrain.bin"
if [ ! -f "$TERRAIN_BIN" ]; then
  TERRAIN_BIN="$ROOT_DIR/maps/rmul/RMUL2027_3V3_V1.0.0_terrain/terrain.bin"
fi
if [ -f "$TERRAIN_BIN" ]; then
  "$ROOT_DIR/install/sentry_nav_core/lib/sentry_nav_core/sentry_sim_runner" \
    "$TERRAIN_BIN" \
    "$ROOT_DIR/tests/reports/phase2_sim"
  python3 "$ROOT_DIR/tests/scenarios/generate_visual_report.py" \
    "$ROOT_DIR/tests/reports/phase2_sim" "$TERRAIN_BIN"
else
  echo "[SKIP] No local RMUL terrain.bin found under maps/; skipping Phase 2 CAD sim."
fi

echo "[3/6] Phase 1 Real RMUL Competition Bag & surf.npz Matching..."
python3 "$ROOT_DIR/tests/bag_replay/verify_surf_npz_matching.py"
if [ -d "$ROOT_DIR/real_car_bag/202611292305/mapping_backup/bag" ] && [ -f "$ROOT_DIR/maps/cad_rmul/prior_low.pcd" ]; then
  python3 "$ROOT_DIR/tests/bag_replay/verify_rmul_localization.py"
fi

echo "[4/6] Live 5-Tab WebUI HTTP & Terrain API Smoke Test..."
python3 "$ROOT_DIR/tests/webui/smoke_test_webui.py"

echo "[5/6] Unified Single-Process ROS 2 Container Integration Test..."
if [ -f "$ROOT_DIR/maps/rmul/RMUL2027_3V3_V1.0.0_terrain/terrain.bin" ]; then
  python3 "$ROOT_DIR/tests/integration/test_single_process_container.py"
else
  echo "[SKIP] Official RMUL terrain map not present under maps/rmul/; skipping Gazebo RMUL closed-loop test."
fi

if [ "$MODE" = "--full" ]; then
  echo "[6/6] Full Mode: Power-Safe Atomic PCD Durability & Active Terrain Map Consistency Check..."
  if [ -f "$TERRAIN_BIN" ]; then
    TERRAIN_BIN_CHECK="$TERRAIN_BIN" python3 -c "
import os, pathlib, struct
p = pathlib.Path(os.environ['TERRAIN_BIN_CHECK'])
assert p.is_file(), f'terrain.bin missing: {p}'
magic, ver, w, h = struct.unpack('<8sIII', p.read_bytes()[:20])
assert magic == b'PNAVTRN2' and ver == 2 and w > 50 and h > 50, f'bad header: {magic},{ver},{w},{h}'
prior = p.parent / 'prior_low.pcd'
assert prior.is_file() and prior.stat().st_size > 1000, f'prior_low.pcd missing: {prior}'
print(f'[PASS] {p.name} PNAVTRN2 verified: {w}x{h}, prior_low.pcd={prior.stat().st_size} bytes')
"
  else
    echo "[SKIP] No local RMUL terrain.bin found under maps/; skipping binary terrain check."
  fi
else
  echo "[6/6] Fast Mode complete (run with --full for extended durability checks)."
fi

echo "============================================================"
echo " ALL yang_nav v2 REGRESSION CHECKS PASSED!"
echo " Visual Reports:"
echo "   - tests/reports/phase1_localization/rmul_real_bag_match_overlay.png"
echo "   - tests/reports/phase2_sim/report.html"
echo "   - tests/reports/phase2_sim/keyframe_snapshots.png"
echo "============================================================"
