#!/usr/bin/env bash
# Verify the calibrated base-camera extrinsics with the depth camera alone.
#
# Reads /base/depth/image_raw, fits dominant planes in the point cloud and
# checks that table/floor surfaces are horizontal in base_link (tilt check).
# If the base camera has moved since calibration the planes tilt by degrees.
#
# Only the Orbbec base camera is started (if not already running); EtherCAT and
# the arm are NOT touched. Exit code 0 = PASS, 1 = FAIL (stale extrinsics),
# 2 = couldn't capture depth.
#
# Usage:
#   bash scripts/verify_base_camera_extrinsics.sh
#   bash scripts/verify_base_camera_extrinsics.sh --tilt-warn-deg 1.5
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$SCRIPT_DIR/verify_base_camera_extrinsics.py"

source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/orbbec_v1_ws/install/setup.bash" ]; then
    source "$HOME/orbbec_v1_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

LOG_DIR="$(cd "$SCRIPT_DIR/.." && pwd)/logs"
mkdir -p "$LOG_DIR"
STARTED=()
cleanup() {
    for pid in "${STARTED[@]}"; do
        kill -INT -- "-$pid" >/dev/null 2>&1 || true
    done
    sleep 2
    for pid in "${STARTED[@]}"; do
        kill -TERM -- "-$pid" >/dev/null 2>&1 || true
    done
    sleep 1
    for pid in "${STARTED[@]}"; do
        kill -KILL -- "-$pid" >/dev/null 2>&1 || true
    done
}
trap cleanup EXIT

if ! pgrep -f "dabai_dcw.launch.py" >/dev/null 2>&1 && \
   ! pgrep -f "component_container" >/dev/null 2>&1; then
    if [ -e /dev/shm/orbbec_device_lock ]; then
        rm -f /dev/shm/orbbec_device_lock 2>/dev/null || true
    fi
    echo "[1/2] 启动 Orbbec 底座相机..."
    setsid ros2 launch orbbec_camera dabai_dcw.launch.py \
        camera_name:=base \
        depth_registration:=true \
        align_mode:=HW \
        publish_tf:=false \
        enable_point_cloud:=false \
        enable_colored_point_cloud:=false \
        enable_ir:=false \
        color_width:=640 color_height:=480 color_fps:=15 color_format:=MJPG \
        depth_width:=640 depth_height:=480 depth_fps:=15 depth_format:=Y12 \
        >"$LOG_DIR/verify_base_orbbec.log" 2>&1 &
    STARTED+=($!)
    sleep 8
else
    echo "[1/2] 底座相机已在运行，直接复用。"
fi

echo "[2/2] 采集深度并检查外参..."
/usr/bin/python3 "$PY" "$@"
