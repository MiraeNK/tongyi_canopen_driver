#!/usr/bin/env bash
# setup_can0_500k.sh — Bring up a SocketCAN interface at 500 kbit/s.
#
# Usage:
#   ros2 run tongyi_canopen_driver setup_can0_500k.sh [INTERFACE] [BITRATE]
#   ./setup_can0_500k.sh can0 500000        (direct invocation)
#
# Arguments:
#   INTERFACE  CAN interface name  (default: can0)
#   BITRATE    Bus bitrate in bps  (default: 500000)
#
# Requires: iproute2 (ip command) and a kernel with SocketCAN support.
# The script uses sudo for ip link commands; ensure your user has sudo rights.

set -euo pipefail

IFACE="${1:-can0}"
BITRATE="${2:-500000}"

echo "[setup_can] Configuring ${IFACE} at ${BITRATE} bps ..."

sudo ip link set "${IFACE}" down 2>/dev/null || true
sudo ip link set "${IFACE}" type can bitrate "${BITRATE}"
sudo ip link set "${IFACE}" up

ip -details link show "${IFACE}"
echo "[setup_can] ${IFACE} is UP at ${BITRATE} bps. Ready."
