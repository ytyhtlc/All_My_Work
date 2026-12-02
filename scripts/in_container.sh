#!/usr/bin/env bash
# Run a command inside the ROS container with this workspace sourced.
set -euo pipefail

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CONTAINER="${ROS_CONTAINER:-ros-noetic}"
TTY_ARGS=()
[[ -t 0 && -t 1 ]] && TTY_ARGS=(-it)

if [[ -f /.dockerenv ]]; then
  unset ROS_PACKAGE_PATH
  source /opt/ros/noetic/setup.bash
  [[ -f "$WS/devel/setup.bash" ]] && source "$WS/devel/setup.bash"
  cd "$WS"
  exec "$@"
fi

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
  docker start "$CONTAINER" >/dev/null
fi

HOST_TZ="${TZ:-$(readlink /etc/localtime 2>/dev/null | sed 's#.*/zoneinfo/##')}"

exec docker exec "${TTY_ARGS[@]}" \
  -e HOME="$HOME" \
  -e TZ="${HOST_TZ:-UTC}" \
  -e DISPLAY="${DISPLAY:-:0}" \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}" \
  -e ROS_HOME="$WS/.ros" \
  -e PYTHONUNBUFFERED=1 \
  -w "$WS" "$CONTAINER" \
  bash -c '
    unset ROS_PACKAGE_PATH
    source /opt/ros/noetic/setup.bash
    [[ -f devel/setup.bash ]] && source devel/setup.bash
    exec "$@"
  ' bash "$@"
