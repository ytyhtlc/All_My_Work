#!/usr/bin/env bash
set -euo pipefail

workspace="${1:?missing workspace}"
package="${2:?missing package}"
launch_file="${3:?missing launch file}"
shift 3

if [[ "$(id -u)" -eq 0 ]]; then
  target_uid="${ROS_SIM_CONTAINER_UID:-1000}"
  target_gid="${ROS_SIM_CONTAINER_GID:-1000}"
  gpu_groups="${ROS_SIM_GPU_GROUPS:-}"
  exec setpriv \
    --reuid="$target_uid" \
    --regid="$target_gid" \
    --groups="${target_gid}${gpu_groups:+,$gpu_groups}" \
    bash --noprofile --norc "$0" "$workspace" "$package" "$launch_file" "$@"
fi

source /opt/ros/noetic/setup.bash
source "$workspace/devel/setup.bash"
cd "$workspace"

if [[ ! -d "${XDG_RUNTIME_DIR:-}" ]]; then
  export XDG_RUNTIME_DIR="/tmp/runtime-ros-sim-$(id -u)"
  install -d -m 700 "$XDG_RUNTIME_DIR"
fi

exec nice -n 10 taskset -c "${ROS_SIM_CPUS:-0-5}" \
  /opt/ros/noetic/bin/roslaunch "$package" "$launch_file" "$@"
