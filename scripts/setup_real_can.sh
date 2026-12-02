#!/usr/bin/env bash
# Configure an existing SocketCAN adapter. Run as root:
#   sudo scripts/setup_real_can.sh can0 1000000
set -euo pipefail

iface="${1:-can0}"
bitrate="${2:-1000000}"

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Run as root: sudo $0 $iface $bitrate" >&2
  exit 1
fi
if ! ip link show "$iface" >/dev/null 2>&1; then
  echo "$iface does not exist; check the USB2CAN driver first." >&2
  exit 1
fi

ip link set "$iface" down || true
ip link set "$iface" type can bitrate "$bitrate" restart-ms 100
ip link set "$iface" up
ip -details -statistics link show "$iface"
