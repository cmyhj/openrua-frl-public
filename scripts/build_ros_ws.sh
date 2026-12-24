#!/usr/bin/env bash
# Build ~/nero_ros_ws (nero_ethercat_ros + URDF/MoveIt assets).
set -eo pipefail
# NOTE: ROS setup.bash references unset vars; source before enabling nounset.
source /opt/ros/jazzy/setup.bash
set -u

WS="$HOME/nero_ros_ws"
cd "$WS"
colcon build --symlink-install --packages-select nero_ethercat_ros "$@"
echo
echo "✅ 编译完成。验证入口："
echo "   source /opt/ros/jazzy/setup.bash && source $WS/install/setup.bash"
echo "   ros2 launch nero_ethercat_ros nero.launch.py auto_enable:=false"
