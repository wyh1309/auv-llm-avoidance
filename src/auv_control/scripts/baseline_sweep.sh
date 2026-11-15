#!/usr/bin/env bash

set -u

topic="/cmd_wrench"
rate="10"
hold_seconds="5"
positive_torque="0.3"
negative_torque="-0.3"

usage() {
  cat <<'EOF'
Usage: baseline_sweep.sh [options]

Publish the open-loop yaw torque sweep used by T0. Start the simulation
separately with world_name:=auv_underwater and enable_controller:=false.

Options:
  --topic TOPIC       Wrench topic (default: /cmd_wrench)
  --rate HZ           Publish rate (default: 10)
  --duration SECONDS  Hold time for each torque step (default: 5)
  --positive VALUE    Positive yaw torque (default: 0.3)
  --negative VALUE    Negative yaw torque (default: -0.3)
  -h, --help          Show this help
EOF
}

while (($# > 0)); do
  case "$1" in
    --topic)
      topic="$2"
      shift 2
      ;;
    --rate)
      rate="$2"
      shift 2
      ;;
    --duration)
      hold_seconds="$2"
      shift 2
      ;;
    --positive)
      positive_torque="$2"
      shift 2
      ;;
    --negative)
      negative_torque="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      printf 'Unknown argument: %s\n\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  printf 'AMENT_PREFIX_PATH is not set. Source ROS 2 and the workspace first.\n' >&2
  printf '  source /opt/ros/humble/setup.bash\n' >&2
  printf '  source install/setup.bash\n' >&2
  exit 1
fi

publish_step() {
  local torque="$1"
  printf 'Publishing yaw torque %s N*m for %s s at %s Hz\n' \
    "$torque" "$hold_seconds" "$rate"
  timeout --foreground "${hold_seconds}s" ros2 topic pub \
    --rate "$rate" "$topic" geometry_msgs/msg/Wrench \
    "{torque: {z: $torque}}"
  local status=$?
  if [[ $status -ne 0 && $status -ne 124 ]]; then
    return "$status"
  fi
}

stop_output() {
  printf 'Publishing zero wrench to stop the sweep\n'
  ros2 topic pub --once "$topic" geometry_msgs/msg/Wrench \
    '{force: {x: 0.0, y: 0.0, z: 0.0}, torque: {x: 0.0, y: 0.0, z: 0.0}}'
}

trap stop_output EXIT
publish_step "$positive_torque"
publish_step "$negative_torque"
