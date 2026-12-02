#!/usr/bin/env bash
set -euo pipefail

# Run the normal launch inside the Noetic container using either:
#   isolated (default): software-rendered Xvfb on :2, viewed through noVNC
#   desktop:            the existing software-rendered desktop Xwayland on :0
#   hardware:           a separate hardware-accelerated Xwayland on :3
#
# Hardware mode uses a dedicated Mesa shader cache because the pre-Mesa-26
# cache has been observed to trigger a SIGBUS in Xwayland's GLAMOR path.

if [[ -f /.dockerenv ]]; then
  echo "请在宿主机终端运行此脚本，不要从 ros-noetic 容器内运行。" >&2
  exit 1
fi

container="${ROS_SIM_CONTAINER:-ros-noetic}"
launch_package="${ROS_SIM_LAUNCH_PACKAGE:-hero_chassis_controller}"
launch_file="${ROS_SIM_LAUNCH_FILE:-run_simulation_and_controller.launch}"
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
display_mode="${ROS_SIM_DISPLAY_MODE:-isolated}"
xwayland_pid=""
openbox_pid=""
hardware_cache_dir=""

cleanup_hardware_display() {
  if [[ -n "$openbox_pid" ]] && kill -0 "$openbox_pid" 2>/dev/null; then
    kill -TERM "$openbox_pid" 2>/dev/null || true
  fi
  if [[ -n "$xwayland_pid" ]] && kill -0 "$xwayland_pid" 2>/dev/null; then
    kill -TERM "$xwayland_pid" 2>/dev/null || true
  fi
}

case "$display_mode" in
  isolated)
    display="${ROS_SIM_DISPLAY:-:2}"
    systemctl --user start \
      ros-xvfb.service \
      ros-x11wm.service \
      ros-x11vnc.service \
      ros-novnc.service
    ;;
  desktop)
    display="${ROS_SIM_DESKTOP_DISPLAY:-:0}"
    ;;
  hardware)
    display="${ROS_SIM_GPU_DISPLAY:-:3}"
    ;;
  *)
    echo "未知的 ROS_SIM_DISPLAY_MODE：$display_mode（可选：isolated、desktop、hardware）" >&2
    exit 2
    ;;
esac

if [[ "$display_mode" == "hardware" ]]; then
  xdg_runtime_dir="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
  wayland_display="${WAYLAND_DISPLAY:-wayland-0}"
  if [[ -e "/tmp/.X11-unix/X${display#:}" ]]; then
    echo "复用已存在的硬件显示 $display。"
    xdg_runtime_dir="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
    wayland_display="${WAYLAND_DISPLAY:-wayland-0}"
  else
    if [[ ! -S "$xdg_runtime_dir/$wayland_display" ]]; then
      echo "找不到 Wayland socket：$xdg_runtime_dir/$wayland_display" >&2
      exit 1
    fi
  fi
  if [[ ! -c /dev/dri/renderD128 ]]; then
    echo "找不到 /dev/dri/renderD128，无法启用硬件渲染。" >&2
    exit 1
  fi
  if ! command -v Xwayland >/dev/null || ! command -v openbox >/dev/null; then
    echo "hardware 模式需要 Xwayland 和 openbox。" >&2
    exit 1
  fi

  hardware_cache_dir="${ROS_SIM_MESA_SHADER_CACHE_DIR:-$HOME/.cache/mesa_shader_cache_ros-sim}"
  mkdir -p "$hardware_cache_dir"
  xwayland_log="${TMPDIR:-/tmp}/ros-sim-xwayland-${display#:}.log"
  openbox_log="${TMPDIR:-/tmp}/ros-sim-openbox-${display#:}.log"

  if [[ ! -S "/tmp/.X11-unix/X${display#:}" ]]; then
    trap cleanup_hardware_display EXIT INT TERM
    env -u XWAYLAND_NO_GLAMOR \
      -u LIBGL_ALWAYS_SOFTWARE \
      -u MESA_LOADER_DRIVER_OVERRIDE \
      -u GALLIUM_DRIVER \
      -u MESA_SHADER_CACHE_DISABLE \
      -u MESA_GLSL_CACHE_DISABLE \
      XWAYLAND_NO_GLAMOR=0 \
      MESA_SHADER_CACHE_DIR="$hardware_cache_dir" \
      XDG_RUNTIME_DIR="$xdg_runtime_dir" \
      WAYLAND_DISPLAY="$wayland_display" \
      DISPLAY="$display" \
      Xwayland "$display" -rootless -noreset -ac \
      >"$xwayland_log" 2>&1 &
    xwayland_pid=$!

    for _ in $(seq 1 50); do
      [[ -S "/tmp/.X11-unix/X${display#:}" ]] && break
      if ! kill -0 "$xwayland_pid" 2>/dev/null; then
        break
      fi
      sleep 0.1
    done
    if [[ ! -S "/tmp/.X11-unix/X${display#:}" ]]; then
      echo "硬件显示 $display 启动失败：" >&2
      tail -n 30 "$xwayland_log" >&2 || true
      exit 1
    fi

    env -u XWAYLAND_NO_GLAMOR \
      XWAYLAND_NO_GLAMOR=0 \
      DISPLAY="$display" \
      openbox --sm-disable \
      >"$openbox_log" 2>&1 &
    openbox_pid=$!
  fi
fi

for _ in $(seq 1 50); do
  [[ -S "/tmp/.X11-unix/X${display#:}" ]] && break
  sleep 0.1
done
if [[ ! -S "/tmp/.X11-unix/X${display#:}" ]]; then
  if [[ "$display_mode" == "isolated" ]]; then
    echo "隔离显示 $display 启动失败，请查看：" >&2
    echo "  systemctl --user status ros-xvfb.service ros-x11vnc.service ros-novnc.service" >&2
  else
    echo "桌面显示 $display 不存在；请确认当前桌面会话仍在运行。" >&2
  fi
  exit 1
fi

if ! docker inspect "$container" >/dev/null 2>&1; then
  echo "找不到 Docker 容器 $container。" >&2
  exit 1
fi

if [[ "$(docker inspect -f '{{.State.Running}}' "$container")" != "true" ]]; then
  docker start "$container" >/dev/null
fi

gpu_groups=""
docker_user_args=()
if [[ "$display_mode" == "hardware" ]]; then
  mapfile -t gpu_group_ids < <(
    docker exec "$container" stat -c '%g' /dev/dri/renderD128 /dev/dri/card1 2>/dev/null |
      sort -nu
  )
  if [[ "${#gpu_group_ids[@]}" -eq 0 ]]; then
    echo "容器无法访问 /dev/dri，hardware 模式无法启动。" >&2
    exit 1
  fi
  gpu_groups="$(IFS=,; echo "${gpu_group_ids[*]}")"
  docker_user_args=(--user root)
fi

extra_args=("$@")
has_paused_arg=false
for arg in "$@"; do
  if [[ "$arg" == paused:=* ]]; then
    has_paused_arg=true
    break
  fi
done
if [[ "$has_paused_arg" == false ]]; then
  extra_args+=("paused:=false")
fi

docker_command=(
  docker exec -it
  "${docker_user_args[@]}"
  -e DISPLAY="$display"
  -e ROS_SIM_DISPLAY="$display"
  -e HOME=/home/lichen
  -e QT_X11_NO_MITSHM=1
  -e ROS_SIM_CPUS="${ROS_SIM_CPUS:-0-5}"
  -e ROS_SIM_GPU_GROUPS="$gpu_groups"
  -e ROS_MASTER_URI="${ROS_MASTER_URI:-http://localhost:11311}"
  -e GAZEBO_MASTER_URI="${GAZEBO_MASTER_URI:-http://localhost:11345}"
)
if [[ "$display_mode" == "hardware" ]]; then
  docker_command+=(
    -e LIBGL_ALWAYS_SOFTWARE=0
    -e MESA_LOADER_DRIVER_OVERRIDE=iris
  )
else
  docker_command+=(
    -e LIBGL_ALWAYS_SOFTWARE=1
    -e MESA_LOADER_DRIVER_OVERRIDE=llvmpipe
    -e GALLIUM_DRIVER=llvmpipe
    -e LP_NUM_THREADS=2
  )
fi
docker_command+=(
  -w "$workspace"
  "$container"
  "$workspace/ros_sim_container_launch.sh"
  "$workspace" "$launch_package" "$launch_file" "${extra_args[@]}"
)

"${docker_command[@]}"
