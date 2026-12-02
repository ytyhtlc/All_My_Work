#!/usr/bin/env bash
# Manage a virtual SocketCAN interface in the host network namespace.
set -euo pipefail

WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
action="${1:-show}"
iface="${2:-vcan0}"
CONTAINER="${ROS_CONTAINER:-ros-noetic}"

if [[ "$action" == "show" ]]; then
  exec python3 "$WS/tools/vcan_ctl.py" show "$iface"
fi

if [[ -f /.dockerenv ]]; then
  exec python3 "$WS/tools/vcan_ctl.py" "$action" "$iface"
fi

if sudo -n true 2>/dev/null && command -v ip >/dev/null; then
  case "$action" in
    add)
      sudo modprobe vcan || true
      ip link show "$iface" >/dev/null 2>&1 || sudo ip link add dev "$iface" type vcan
      sudo ip link set "$iface" up
      ;;
    up) sudo ip link set "$iface" up ;;
    down) sudo ip link set "$iface" down ;;
    del) sudo ip link delete "$iface" ;;
    *) echo "unknown action: $action" >&2; exit 2 ;;
  esac
  exec python3 "$WS/tools/vcan_ctl.py" show "$iface"
fi

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
  docker start "$CONTAINER" >/dev/null
fi
exec docker exec --privileged -u root "$CONTAINER" \
  python3 "$WS/tools/vcan_ctl.py" "$action" "$iface"
