#!/usr/bin/env bash
# Build this catkin_tools workspace inside the ROS container.
set -euo pipefail

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"

packages=(
  c620_bench_msgs
  virtual_c620
  bench_dashboard
  rm_hw_bench_bringup
  hero_chassis_controller
  rm_hw
)

exec "$WS/scripts/in_container.sh" catkin build --no-status --summarize \
  "${packages[@]}" "$@"
