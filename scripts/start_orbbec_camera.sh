#!/usr/bin/env bash
# Start the Orbbec DaBai DCW camera (RGB + HW-aligned depth) with the
# OrbbecSDK_ROS2 v1 driver in ~/orbbec_v1_ws.
# Usage: bash scripts/start_orbbec_camera.sh
set -eo pipefail

# Remove the stale device lock only when no camera container is running.
if [ -e /dev/shm/orbbec_device_lock ] && ! pgrep -f "component_container" >/dev/null 2>&1; then
    rm -f /dev/shm/orbbec_device_lock 2>/dev/null || true
fi

source /opt/ros/jazzy/setup.bash
source "$HOME/orbbec_v1_ws/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

exec ros2 launch orbbec_camera dabai_dcw.launch.py \
    camera_name:=base \
    depth_registration:=true \
    align_mode:=HW \
    publish_tf:=false \
    enable_point_cloud:=false \
    enable_colored_point_cloud:=false \
    enable_ir:=false \
    color_width:=640 color_height:=480 color_fps:=15 color_format:=MJPG \
    depth_width:=640 depth_height:=480 depth_fps:=15 depth_format:=Y12
