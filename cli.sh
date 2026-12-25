#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$ROOT_DIR"

unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$ROOT_DIR/config/fastdds_shm.xml}"

ensure_configs() {
  for tpl in "$ROOT_DIR"/config/*.default.yaml; do
    [ -e "$tpl" ] || continue
    dst="${tpl%.default.yaml}.yaml"
    if [ ! -f "$dst" ]; then
      cp "$tpl" "$dst"
      echo "[cli] Created local config: ${dst#$ROOT_DIR/}"
    fi
  done
}

source_ros() {
  set +u
  source /opt/ros/jazzy/setup.bash
  if [ -f "$ROOT_DIR/install/setup.bash" ]; then
    source "$ROOT_DIR/install/setup.bash"
  fi
  set -u
}

cmd="${1:-help}"
shift || true

case "$cmd" in
  init-config)
    ensure_configs
    ;;
  build)
    ensure_configs
    source_ros
    MAKEFLAGS="${MAKEFLAGS:--j4}" CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}" \
      colcon build --base-paths src \
      --symlink-install --parallel-workers 2 \
      --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "$@"
    ;;
  test)
    ensure_configs
    source_ros
    mode="${1:---fast}"
    if [ -x "$ROOT_DIR/tests/run_all.sh" ]; then
      bash "$ROOT_DIR/tests/run_all.sh" "$mode"
    else
      ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-157}" colcon test --base-paths src --executor sequential --return-code-on-test-failure
      colcon test-result --verbose
    fi
    ;;
  run-web)
    ensure_configs
    source_ros
    exec bash "$ROOT_DIR/tools/start_web_ui.sh" "$@"
    ;;
  run-nav)
    ensure_configs
    source_ros
    exec ros2 launch nav_bringup navigation.launch.py "$@"
    ;;
  run-gazebo)
    ensure_configs
    source_ros
    exec ros2 launch nav_bringup navigation.launch.py mode:=gazebo launch_gazebo:=true gui:=true "$@"
    ;;
  run-replay)
    ensure_configs
    source_ros
    bag_arg="${1:-}"
    if [ -z "$bag_arg" ]; then
      echo "Usage: bash cli.sh run-replay <bag_or_session_dir> [replay_rate:=1.0 ...]" >&2
      exit 2
    fi
    shift || true
    exec ros2 launch nav_bringup navigation.launch.py mode:=replay "bag:=$bag_arg" "$@"
    ;;
  status)
    echo "=== yang_nav v2 status ==="
    echo "Branch: $(git rev-parse --abbrev-ref HEAD)"
    echo "ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
    echo "FASTRTPS_DEFAULT_PROFILES_FILE=$FASTRTPS_DEFAULT_PROFILES_FILE"
    ls -la config/*.yaml 2>/dev/null || echo "No local config/*.yaml yet (run ./cli.sh init-config)"
    pgrep -af "component_container|web_ui|sentry_nav_core|zlio_node" || echo "No running processes."
    ;;
  help|*)
    cat <<USAGE
Usage: bash cli.sh <command> [args...]
  init-config           Copy missing config/*.default.yaml -> config/*.yaml
  build                 Build workspace (colcon, ROS_LOCALHOST_ONLY=1)
  test [--fast|--full]  Run regression suite & unit tests
  run-web               Start 7-tab responsive WebUI workbench
  run-nav               Start unified single-process ROS 2 navigation stack
  run-gazebo            Start Gazebo 3D physics simulation (arena:=rmul|rmuc|custom_room)
  run-replay <bag_dir>  Replay recorded MCAP bag through live ZLIO + localizer + nav core
  status                Show branch, configs, and running processes
USAGE
    ;;
esac
