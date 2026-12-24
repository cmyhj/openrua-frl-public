#!/usr/bin/env bash
# Calibrate the Orbbec DaBai DCW color intrinsics with the official ROS 2
# camera_calibration cameracalibrator (GUI).
#
# Board: 8x11 inner corners (9x12 squares), 30 mm per square.
# Run in a desktop session (X/Wayland). Start the camera first:
#   bash scripts/start_orbbec_camera.sh
# Move the board slowly across corners/edges/center, different distances and
# tilts until X / Y / Size / Skew are all green, then CALIBRATE -> SAVE.
# Result is written to /tmp/calibrationdata.tar.gz; then run
#   bash scripts/install_orbbec_calibration.sh
set -eo pipefail

# The camera driver runs in the standard ROS environment. Keep this tool in the
# same domain by default; override CAMERA_ROS_DOMAIN_ID if the driver uses one.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${CAMERA_ROS_DOMAIN_ID:-0}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}"

CALIBRATOR="${CAMERACALIBRATOR_BIN:-/opt/ros/jazzy/lib/camera_calibration/cameracalibrator}"
if [ ! -x "$CALIBRATOR" ]; then
    echo "找不到 cameracalibrator: $CALIBRATOR" >&2
    echo "请安装 ros-jazzy-camera-calibration，或用 CAMERACALIBRATOR_BIN 指定可执行文件。" >&2
    exit 1
fi

exec "$CALIBRATOR" \
    --size 8x11 \
    --square 0.03 \
    --camera_name base \
    --no-service-check \
    --ros-args -r image:=/base/color/image_raw
