#!/usr/bin/env bash
# Install only the Orbbec depth-camera driver (ros-jazzy-orbbec-camera) and its
# udev rules. Does NOT wait for apt-daily/unattended-upgrades: it stops those
# units and their timers, ends any process still holding the apt lock, then
# installs.
#
#   sudo bash scripts/install_orbbec.sh
#   sudo bash scripts/install_orbbec.sh --restore-updates
#       (re-enable the apt-daily timers afterwards; default leaves them stopped)
set -eo pipefail

if [[ "$(id -u)" != "0" ]]; then
    echo "请用 sudo 运行: sudo bash $0" >&2
    exit 1
fi

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
RESTORE=0
[[ "${1:-}" == "--restore-updates" ]] && RESTORE=1

echo "=== 停止系统自动更新，释放 apt 锁 ==="
systemctl stop apt-daily.service apt-daily-upgrade.service \
    unattended-upgrades.service 2>/dev/null || true
systemctl stop apt-daily.timer apt-daily-upgrade.timer 2>/dev/null || true
# 仅结束仍持有 apt 锁的进程（不会碰 unattended-upgrade-shutdown --wait-for-signal）
fuser -k /var/lib/apt/lists/lock /var/lib/dpkg/lock-frontend \
    /var/lib/dpkg/lock 2>/dev/null || true
sleep 1

echo "=== apt update ==="
apt-get update

echo "=== 安装 ros-${ROS_DISTRO}-orbbec-camera ==="
apt-get install -y --no-install-recommends "ros-${ROS_DISTRO}-orbbec-camera"

RULES="/opt/ros/${ROS_DISTRO}/share/orbbec_camera/udev/99-obsensor-libusb.rules"
if [[ -f "$RULES" ]]; then
    install -m 0644 "$RULES" /etc/udev/rules.d/99-obsensor-libusb.rules
    udevadm control --reload-rules
    udevadm trigger
    echo "✅ 已安装 Orbbec udev 规则（重新插拔相机后生效）"
else
    echo "⚠️ 未找到 $RULES" >&2
fi

if [[ "$RESTORE" == "1" ]]; then
    systemctl start apt-daily.timer apt-daily-upgrade.timer 2>/dev/null || true
    echo "已恢复 apt-daily 定时器"
fi

echo
echo "✅ Orbbec 驱动安装完成："
dpkg -l "ros-${ROS_DISTRO}-orbbec-camera" | tail -1
ls "/opt/ros/${ROS_DISTRO}/share/orbbec_camera/launch/dabai_dcw.launch.py" 2>/dev/null || true
