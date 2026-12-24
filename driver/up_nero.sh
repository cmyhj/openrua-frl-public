#!/usr/bin/env bash
# =============================================================================
# Start the NERO ROS 2 graph on the host (foreground; OpenRUA owns this process
# and sends SIGINT/SIGTERM to stop it, which stops the probe and releases the
# EtherCAT port).
#
#   bash driver/up_nero.sh            # normal run (arm is enabled)
#   NERO_AUTO_ENABLE=false bash driver/up_nero.sh   # observation only
#
# Environment:
#   NERO_AUTO_ENABLE   default true  (pass --enable-j before teleop starts)
#   NERO_USE_MOVEIT    default true
#   NERO_USE_CAMERAS   default true
#   NERO_TELEOP_SPEED  default 10.0  (deg/s limiter in ethercat_probe)
#   NERO_SPEED_PERCENT default 30
#   ROS_DOMAIN_ID      inherited from OpenRUA (default 0)
# =============================================================================
set -eo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Optional motion speed profile from the reference setup. Explicit environment
# variables still override the file.
_motion_env="$HERE/../config/motion.env"
if [ -f "$_motion_env" ]; then
    _env_speed="${NERO_TELEOP_SPEED-}"
    _env_percent="${NERO_SPEED_PERCENT-}"
    # shellcheck disable=SC1090
    . "$_motion_env"
    [ -n "$_env_speed" ] && NERO_TELEOP_SPEED="$_env_speed"
    [ -n "$_env_percent" ] && NERO_SPEED_PERCENT="$_env_percent"
    unset _env_speed _env_percent
fi
unset _motion_env

# ROS setup scripts reference unset variables: source before enabling nounset.
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$HOME/nero_ros_ws/install/setup.bash"
# Optional Orbbec v1 driver overlay (DaBai DCW depth; SDK v1 supports 0x0659)
if [ -f "$HOME/orbbec_v1_ws/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "$HOME/orbbec_v1_ws/install/setup.bash"
fi
set -u

# Fast DDS: UDPv4 only so the OpenRUA sandbox (host network, separate IPC
# namespace) discovers the host nodes.
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export FASTRTPS_DEFAULT_PROFILES_FILE="$HERE/fastdds-udp.xml"

# Wrist camera intrinsics: use the last measured JR0002 calibration if present.
NERO_WRIST_INFO_URL="${NERO_WRIST_INFO_URL:-}"
if [ -z "$NERO_WRIST_INFO_URL" ]; then
    _jr_yaml="$HOME/nero_ros_ws/calibration/jr0002/20261216-043024/jr0002.yaml"
    if [ -f "$_jr_yaml" ]; then
        NERO_WRIST_INFO_URL="file://$_jr_yaml"
    fi
fi
# Orbbec color/IR intrinsics: use the measured DaBai DCW calibration if present.
# The driver's CameraInfoManager expects camera_name = "<name>_color" / "<name>_ir",
# so these YAMLs are the official ost.yaml with camera_name rewritten.
NERO_ORBBEC_COLOR_INFO_URL="${NERO_ORBBEC_COLOR_INFO_URL:-}"
NERO_ORBBEC_IR_INFO_URL="${NERO_ORBBEC_IR_INFO_URL:-}"
if [ -z "$NERO_ORBBEC_COLOR_INFO_URL" ]; then
    _ob_color="$HOME/nero_ros_ws/calibration/orbbec_base/orbbec_base_color.yaml"
    _ob_ir="$HOME/nero_ros_ws/calibration/orbbec_base/orbbec_base_ir.yaml"
    if [ -f "$_ob_color" ]; then
        NERO_ORBBEC_COLOR_INFO_URL="file://$_ob_color"
    fi
    if [ -f "$_ob_ir" ]; then
        NERO_ORBBEC_IR_INFO_URL="file://$_ob_ir"
    fi
fi

# Clear a stale Orbbec device lock left by a previously SIGKILLed camera node
# (the v1 driver keeps a shared-memory pthread mutex in /dev/shm).
if [ -e /dev/shm/orbbec_device_lock ] && ! pgrep -f "component_container" >/dev/null 2>&1; then
    rm -f /dev/shm/orbbec_device_lock 2>/dev/null || true
fi

exec ros2 launch "$HERE/stereo.launch.py" \
    slave:="${NERO_SLAVE:-0}" \
    bus:="${NERO_BUS:-1}" \
    auto_enable:="${NERO_AUTO_ENABLE:-true}" \
    use_moveit:="${NERO_USE_MOVEIT:-true}" \
    use_cameras:="${NERO_USE_CAMERAS:-true}" \
    teleop_speed:="${NERO_TELEOP_SPEED:-10.0}" \
    speed_percent:="${NERO_SPEED_PERCENT:-30}" \
    wrist_info_url:="$NERO_WRIST_INFO_URL" \
    orbbec_color_info_url:="$NERO_ORBBEC_COLOR_INFO_URL" \
    orbbec_ir_info_url:="$NERO_ORBBEC_IR_INFO_URL"
