#!/usr/bin/env bash
# One-command launcher for the current rm_hw/Hero workspace.
#
# Examples:
#   scripts/run_bench.sh
#   scripts/run_bench.sh mode:=virtual controller:=hero
#   scripts/run_bench.sh mode:=virtual controller:=position motor_id:=4
#   scripts/run_bench.sh mode:=real bus:=can0 controller:=position motor_id:=4
set -euo pipefail

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS"

mode="virtual"
bus=""
controller="hero"
motor_id="4"
teleop="true"
dashboard="true"
rviz="false"
record="false"
bitrate="1000000"
mechanical_reduction="19.2032"
position_step="0.2"
build_first=true
launch_args=()

for arg in "$@"; do
  case "$arg" in
    --build) build_first=true ;;
    --no-build) build_first=false ;;
    mode:=*) mode="${arg#mode:=}" ;;
    can_source:=*) mode="${arg#can_source:=}" ;;
    bus:=*) bus="${arg#bus:=}" ;;
    can_interface:=*) bus="${arg#can_interface:=}" ;;
    controller:=*) controller="${arg#controller:=}" ;;
    motor_id:=*) motor_id="${arg#motor_id:=}" ;;
    teleop:=*) teleop="${arg#teleop:=}" ;;
    dashboard:=*) dashboard="${arg#dashboard:=}" ;;
    rviz:=*) rviz="${arg#rviz:=}" ;;
    record:=*) record="${arg#record:=}" ;;
    bitrate:=*) bitrate="${arg#bitrate:=}" ;;
    mechanical_reduction:=*) mechanical_reduction="${arg#mechanical_reduction:=}" ;;
    position_step:=*) position_step="${arg#position_step:=}" ;;
    *) launch_args+=("$arg") ;;
  esac
done

case "$mode" in
  virtual|simulation) mode=virtual ;;
  real) mode=real ;;
  *) echo "mode must be virtual or real, got: $mode" >&2; exit 2 ;;
esac
case "$controller" in
  hero|position) ;;
  single)
    controller=position
    ;;
  *)
    echo "controller must be hero or position, got: $controller" >&2
    exit 2
    ;;
esac
if [[ ! "$motor_id" =~ ^[1-8]$ ]]; then
  echo "motor_id must be 1..8, got: $motor_id" >&2
  exit 2
fi

[[ -n "$bus" ]] || { [[ "$mode" == virtual ]] && bus=vcan0 || bus=can0; }

if [[ "$mode" == virtual ]]; then
  if [[ "$bus" != vcan* ]]; then
    echo "virtual mode requires a vcan interface, got: $bus" >&2
    exit 2
  fi
  scripts/vcan.sh add "$bus"
else
  if [[ "$bus" == vcan* ]]; then
    echo "real mode requires a physical SocketCAN interface, got: $bus" >&2
    exit 2
  fi
  if ! ip link show "$bus" >/dev/null 2>&1; then
    echo "$bus does not exist. Load the USB2CAN driver first." >&2
    exit 1
  fi
  echo "REAL CAN: ensure $bus is UP and configured for ${bitrate} bit/s."
fi

if $build_first; then
  scripts/build_bench.sh
elif [[ ! -f devel/setup.bash ]] ||
     ! scripts/in_container.sh bash -c 'rospack find rm_hw_bench_bringup >/dev/null 2>&1'; then
  echo "Bench packages are not built; run scripts/build_bench.sh first." >&2
  exit 1
fi

expected_root="$WS/src"
for package in hero_chassis_controller rm_hw rm_description rm_hw_bench_bringup virtual_c620 bench_dashboard; do
  package_path="$(scripts/in_container.sh rospack find "$package")"
  if [[ "$package_path" != "$expected_root"/* ]]; then
    echo "Package $package resolved outside this workspace: $package_path" >&2
    echo "Do not source the old workspace in the same environment." >&2
    exit 1
  fi
done

mkdir -p artifacts/recordings

echo "Bench: mode=$mode bus=$bus controller=$controller motor_id=$motor_id teleop=$teleop dashboard=$dashboard"
echo "Dashboard: http://127.0.0.1:8620/"

exec scripts/in_container.sh roslaunch rm_hw_bench_bringup bench.launch \
  "mode:=$mode" \
  "bus:=$bus" \
  "controller:=$controller" \
  "motor_id:=$motor_id" \
  "mechanical_reduction:=$mechanical_reduction" \
  "position_step:=$position_step" \
  "teleop:=$teleop" \
  "dashboard:=$dashboard" \
  "rviz:=$rviz" \
  "record:=$record" \
  "record_dir:=$WS/artifacts/recordings" \
  "${launch_args[@]}"
