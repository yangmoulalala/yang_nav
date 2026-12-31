#!/usr/bin/env bash
# Start yang_nav v2 unified single-process navigation stack (Gazebo / Real / Replay).
set -e -o pipefail

usage() {
  cat <<'HELP'
Usage: bash tools/start_navigation.sh [--dry-run] [launch arguments...]

Launch the unified yang_nav v2 stack via nav_bringup/navigation.launch.py
(single-process component_container_mt: ZLIO + pnav_localizer + sentry_nav_core [+ chassis_comm]).

Examples:
  bash tools/start_navigation.sh mode:=gazebo arena:=rmul gui:=true
  bash tools/start_navigation.sh mode:=gazebo arena:=rmuc gui:=false dynamic_obstacles:=true
  bash tools/start_navigation.sh mode:=real lidar:=single
  bash tools/start_navigation.sh mode:=replay bag:=logs/20261230_120000/bag replay_rate:=1.0
  bash tools/start_navigation.sh --dry-run mode:=real

Options:
  --help       Show this help without loading ROS.
  --dry-run    Load the environment and print the command without launching nodes.

Key launch arguments (nav_bringup/navigation.launch.py):
  mode:=gazebo|real|replay       Default: auto (gazebo unless transport:=serial)
  arena:=rmul|rmuc|custom_room   Gazebo world (auto-detected from navigation.yaml if empty)
  launch_gazebo:=true|false      Start Gazebo Harmonic in gazebo mode (default: true)
  launch_lidar:=true|false       Start livox_ros_driver2 in real mode (default: true)
  gui:=true|false                Show Gazebo 3D GUI (default: true)
  dynamic_obstacles:=auto|true|false  Patrolling opponent models in Gazebo
  lidar:=auto|single|dual        LiDAR configuration (default: auto from hardware.yaml)
  bag:=PATH                      MCAP bag/session directory for mode:=replay
  replay_rate:=FLOAT             Bag replay speed multiplier (default: 1.0)
  replay_loop:=true|false        Loop bag playback (default: false)
  auto_record:=auto|true|false   10s-segmented MCAP auto-recording (default: auto)
  default_control_locked:=auto|true|false  Start with emergency lock engaged (default: false; real-car unlock handled by MCU)
  navigation_config:=PATH        Path to navigation.yaml
  hardware_config:=PATH          Path to hardware.yaml
  session_dir:=PATH              Session output directory under logs/
HELP
}

nav_dry_run=false
nav_args=()
for nav_arg in "$@"; do
  case "$nav_arg" in
    --help|-h) usage; exit 0 ;;
    --dry-run) nav_dry_run=true ;;
    *) nav_args+=("$nav_arg") ;;
  esac
done

NAV_WORKSPACE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"
export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTRTPS_DEFAULT_PROFILES_FILE:-$NAV_WORKSPACE/config/fastdds_shm.xml}"

for nav_setup in /opt/ros/jazzy/setup.bash "$NAV_WORKSPACE/install/setup.bash"; do
  if [[ ! -f "$nav_setup" ]]; then
    printf 'Missing setup file: %s. Install ROS Jazzy and build the workspace first.\n' "$nav_setup" >&2
    exit 2
  fi
  source "$nav_setup"
done
set -u
cd -- "$NAV_WORKSPACE"
nav_command=(ros2 launch nav_bringup navigation.launch.py "${nav_args[@]}")
printf 'Workspace: %s\nROS_DOMAIN_ID: %s\nCommand:' "$NAV_WORKSPACE" "${ROS_DOMAIN_ID:-0}"
printf ' %q' "${nav_command[@]}"
printf '\n'
if [[ "$nav_dry_run" == true ]]; then
  exit 0
fi
exec "${nav_command[@]}"
