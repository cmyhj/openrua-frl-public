#!/usr/bin/env bash
# =============================================================================
# P0 host dependencies for OpenRUA + NERO on Ubuntu 24.04 (noble)
#
# Run as root (needs apt):
#     sudo bash scripts/install_host_deps.sh
#
# Installs:
#   - git, cmake, build tools, python3-venv, iproute2, ethtool, can-utils
#   - Docker Engine (for OpenRUA sandboxes), adds the invoking user to docker
#   - ROS 2 Jazzy from a configurable mirror (default: TUNA; override ROS_MIRROR)
#   - ROS 2 packages: ros-base, MoveIt, robot_state_publisher, xacro,
#     control_msgs, v4l2_camera, camera_calibration, colcon
# =============================================================================
set -euo pipefail

if [[ "$(id -u)" != "0" ]]; then
    echo "请用 sudo 运行: sudo bash $0" >&2
    exit 1
fi

TARGET_USER="${SUDO_USER:-}"
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
ROS_MIRROR="${ROS_MIRROR:-https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu}"
. /etc/os-release
CODENAME="${VERSION_CODENAME:-noble}"
ARCH="$(dpkg --print-architecture)"

echo "=== [1/5] base tools ==="
apt-get update
apt-get install -y --no-install-recommends \
    ca-certificates curl gnupg lsb-release software-properties-common \
    git cmake build-essential pkg-config \
    iproute2 ethtool can-utils \
    python3 python3-pip python3-venv

echo "=== [2/5] Docker Engine ==="
if ! command -v docker >/dev/null 2>&1; then
    apt-get install -y docker.io
fi
systemctl enable --now docker || true
if [[ -n "$TARGET_USER" ]] && id "$TARGET_USER" >/dev/null 2>&1; then
    usermod -aG docker "$TARGET_USER"
    echo "已把 $TARGET_USER 加入 docker 组（重新登录后生效）"
fi

echo "=== [3/5] ROS 2 $ROS_DISTRO apt source (mirror $ROS_MIRROR) ==="
install -m 0755 -d /usr/share/keyrings
curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=${ARCH} signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] ${ROS_MIRROR} ${CODENAME} main" \
    > /etc/apt/sources.list.d/ros2.list
apt-get update

echo "=== [4/5] ROS 2 $ROS_DISTRO packages ==="
apt-get install -y --no-install-recommends \
    "ros-${ROS_DISTRO}-ros-base" \
    "ros-${ROS_DISTRO}-robot-state-publisher" \
    "ros-${ROS_DISTRO}-joint-state-publisher" \
    "ros-${ROS_DISTRO}-xacro" \
    "ros-${ROS_DISTRO}-control-msgs" \
    "ros-${ROS_DISTRO}-trajectory-msgs" \
    "ros-${ROS_DISTRO}-sensor-msgs" \
    "ros-${ROS_DISTRO}-std-srvs" \
    "ros-${ROS_DISTRO}-tf2-ros" \
    "ros-${ROS_DISTRO}-tf2-tools" \
    "ros-${ROS_DISTRO}-moveit" \
    "ros-${ROS_DISTRO}-v4l2-camera" \
    "ros-${ROS_DISTRO}-camera-info-manager" \
    "ros-${ROS_DISTRO}-camera-calibration" \
    "ros-${ROS_DISTRO}-orbbec-camera" \
    "ros-${ROS_DISTRO}-rmw-fastrtps-cpp" \
    python3-colcon-common-extensions

echo "=== [4b/5] Orbbec udev rules ==="
RULES="/opt/ros/${ROS_DISTRO}/share/orbbec_camera/udev/99-obsensor-libusb.rules"
if [[ -f "$RULES" ]]; then
    install -m 0644 "$RULES" /etc/udev/rules.d/99-obsensor-libusb.rules
    udevadm control --reload-rules
    udevadm trigger
fi

echo "=== [5/5] done ==="
cat <<EOF

已安装完成。接下来的步骤（登录用户 ${TARGET_USER:-<当前用户>}）：
  1) 重新登录（或 newgrp docker）使 docker 组生效，验证：
       docker info | head
  2) 验证 ROS 2：
       source /opt/ros/${ROS_DISTRO}/setup.bash && ros2 --help | head -3
  3) 放入外部 NERO ROS 2 桥接源码后，在仓库根目录编译工作区：
       bash scripts/build_ros_ws.sh
  4) 按外部 OpenRUA 的安装说明准备 CLI 后校验配置：
       openrua doctor ./robot.yaml
EOF
