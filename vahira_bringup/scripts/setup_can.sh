#!/usr/bin/env bash
# Bring up the CAN interface for the Vahira-S1 drive.
#   setup_can.sh [iface] [bitrate]        e.g. setup_can.sh can0 500000
#   setup_can.sh vcan0                    virtual bus for tests with fake_cia402_drive.py
set -euo pipefail
IFACE=${1:-can0}
BITRATE=${2:-500000}   # TODO match the drive's CAN bitrate

if [[ "$IFACE" == vcan* ]]; then
  sudo modprobe vcan
  ip link show "$IFACE" &>/dev/null || sudo ip link add dev "$IFACE" type vcan
  sudo ip link set up "$IFACE"
else
  sudo ip link set "$IFACE" down 2>/dev/null || true
  sudo ip link set "$IFACE" type can bitrate "$BITRATE" restart-ms 100
  sudo ip link set "$IFACE" txqueuelen 1000
  sudo ip link set up "$IFACE"
fi
ip -details link show "$IFACE" | head -3
