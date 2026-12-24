#!/usr/bin/env bash
# 标定固定底座相机（Orbbec DaBai DCW）外参：world/base_link -> base_color_optical_frame
#
# 原理（方案 A）：
#   棋盘同时出现在底座相机和腕部相机中，利用腕部已标定的手眼外参 + 当前关节
#   FK 得到棋盘在 base 系下的位姿，再与底座相机 PnP 的棋盘位姿联立求底座外参。
#
# 用法：
#   bash scripts/calibrate_base_camera_extrinsics.sh
#   bash scripts/calibrate_base_camera_extrinsics.sh --no-apply
#   bash scripts/calibrate_base_camera_extrinsics.sh --samples 7
#
# 默认会把标定结果写入 nero.launch.py 的 base_cam_tf / wrist_cam_tf 并保留
# 时间戳备份；加 --no-apply 则只保存 JSON 不改 launch。
# 结果与预览图：
#   ~/nero_ros_ws/calibration/orbbec_base/base_camera_extrinsics.json
#   ~/nero_ros_ws/calibration/orbbec_base/base_extrinsics_preview.png
# 运行日志：仓库根目录的 logs/
#
# 要求：
#   - 8x11 内角点棋盘（9x12 方格，30mm）同时出现在两台相机画面中
#   - 机械臂保持静止/抱闸（标定过程只读读取关节角，不使能、不运动）
#   - EtherCAT 没有被 teleop / nero_ethercat_node / 其他 probe 占用
#
# 额外参数会原样传给 calibrate_base_camera_extrinsics.py。
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$SCRIPT_DIR/calibrate_base_camera_extrinsics.py"

source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/orbbec_v1_ws/install/setup.bash" ]; then
    source "$HOME/orbbec_v1_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4

# 解析 --no-apply（仅本脚本使用，不传给 Python）
APPLY=1
PASS_ARGS=()
for arg in "$@"; do
    if [ "$arg" = "--no-apply" ]; then
        APPLY=0
    else
        PASS_ARGS+=("$arg")
    fi
done
if [ "$APPLY" -eq 1 ]; then
    PASS_ARGS=(--apply-launch "${PASS_ARGS[@]}")
fi

# EtherCAT 独占检查（--check-j 也会短暂占用 EtherCAT）
if pgrep -f "ethercat_probe" >/dev/null 2>&1 || \
   pgrep -f "nero_ethercat_node" >/dev/null 2>&1; then
    echo "ERROR: 检测到其他进程正在占用 EtherCAT："
    pgrep -af "ethercat_probe|nero_ethercat_node" || true
    echo "请先停止 teleop / nero_ethercat_node 后重试。"
    exit 1
fi

WRIST_DEV="/dev/v4l/by-id/usb-JR0002_JR0002_JR0002-video-index0"
if [ ! -e "$WRIST_DEV" ]; then
    echo "ERROR: 找不到腕部相机设备 $WRIST_DEV"
    exit 1
fi
if fuser "$WRIST_DEV" >/dev/null 2>&1 && ! pgrep -f "v4l2_camera_node" >/dev/null 2>&1; then
    echo "ERROR: 腕部相机设备被占用，请先停止占用 $WRIST_DEV 的进程："
    fuser -v "$WRIST_DEV" || true
    exit 1
fi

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

# 1) 底座 Orbbec 相机（OrbbecSDK_ROS2 v1，HW 深度对齐；仅用彩色流标定）
if ! pgrep -f "dabai_dcw.launch.py" >/dev/null 2>&1 && \
   ! pgrep -f "component_container" >/dev/null 2>&1; then
    if [ -e /dev/shm/orbbec_device_lock ]; then
        rm -f /dev/shm/orbbec_device_lock 2>/dev/null || true
    fi
    echo "[1/3] 启动 Orbbec DaBai DCW 底座相机..."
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
        >"$LOG_DIR/calibrate_base_orbbec.log" 2>&1 &
    STARTED+=($!)
else
    echo "[1/3] 底座相机已在运行，直接复用。"
fi

# 2) 腕部 JR0002 相机（v4l2_camera）
if ! pgrep -f "v4l2_camera_node" >/dev/null 2>&1; then
    echo "[2/3] 启动 JR0002 腕部相机..."
    setsid ros2 run v4l2_camera v4l2_camera_node \
        --ros-args -r __node:=wrist_camera -r __ns:=/wrist \
        -p video_device:="$WRIST_DEV" \
        -p camera_frame_id:=wrist_camera_optical_frame \
        >"$LOG_DIR/calibrate_base_wrist.log" 2>&1 &
    STARTED+=($!)
else
    echo "[2/3] 腕部相机已在运行，直接复用。"
fi

# 3) 等待相机初始化后运行标定程序
echo "[3/3] 等待相机出图并识别棋盘..."
sleep 8
/usr/bin/python3 "$PY" --max-wait 120 --samples 5 "${PASS_ARGS[@]}"
