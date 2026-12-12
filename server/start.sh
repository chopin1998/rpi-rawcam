#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAM_HELPER="${CAM_HELPER:-$SCRIPT_DIR/camera-driver.sh}"

# Ensure camera driver & device tree overlay are loaded
if grep -Fxq 'imx585 11-001a' /sys/class/video4linux/v4l-subdev*/name 2>/dev/null; then
    : # The RP1 media graph is configured by rawcamd.
elif grep -azFq 'raspberrypi,5-model-b' /proc/device-tree/compatible 2>/dev/null &&
     ! ls /sys/bus/i2c/devices/*-003b/veye_mvcam >/dev/null 2>&1; then
    echo "No camera detected. For TC-IMX585 on CAM1 run ./deploy.sh --imx585 --no-service." >&2
    exit 1
elif ! ls /sys/bus/i2c/devices/*-003b/veye_mvcam >/dev/null 2>&1; then
    if [[ -x "$CAM_HELPER" ]]; then
        echo "[start.sh] Camera not detected; loading driver via $CAM_HELPER..."
        if (( EUID == 0 )); then
            "$CAM_HELPER" start
        else
            sudo "$CAM_HELPER" start
        fi
    else
        echo "[start.sh] Camera not detected and CAM_HELPER ($CAM_HELPER) not found." >&2
        exit 1
    fi
fi

# Build if binary is missing
if [[ ! -x "$SCRIPT_DIR/bin/rawcamd" ]]; then
    make -C "$SCRIPT_DIR"
fi

exec "$SCRIPT_DIR/bin/rawcamd" "$@"
