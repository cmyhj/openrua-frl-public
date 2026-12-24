#!/usr/bin/env bash
# Install the official intrinsics archive (/tmp/calibrationdata.tar.gz) into
# the ROS calibration directory and generate the camera_name aliases required
# by orbbec_camera's CameraInfoManager.
# Usage: bash scripts/install_orbbec_calibration.sh
set -eo pipefail

OUT="$HOME/nero_ros_ws/calibration/orbbec_base"
TAR="/tmp/calibrationdata.tar.gz"

if [ ! -f "$TAR" ]; then
    echo "找不到 $TAR；请先运行 calibrate_orbbec_intrinsics.sh 并在标定界面点 SAVE。" >&2
    exit 1
fi

mkdir -p "$OUT"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
tar -xzf "$TAR" -C "$TMP"

# The official archive contains ost.yaml with camera_name = base.
if [ -f "$TMP/ost.yaml" ]; then
    cp "$TMP/ost.yaml" "$OUT/ost.yaml"
    cp "$TMP/ost.yaml" "$OUT/orbbec_base.yaml"
    # orbbec_camera's CameraInfoManager requires camera_name to equal
    # "<camera_name>_color" / "<camera_name>_ir". Depth is HW D2C-aligned to
    # the color grid, so both share the color intrinsics.
    sed 's/^camera_name: base$/camera_name: base_color/' "$TMP/ost.yaml" > "$OUT/orbbec_base_color.yaml"
    sed 's/^camera_name: base$/camera_name: base_ir/' "$TMP/ost.yaml" > "$OUT/orbbec_base_ir.yaml"
    echo "✅ 已安装标定结果（仅保留 YAML，不保留中间棋盘图）："
    echo "   $OUT/ost.yaml              官方原始输出 (camera_name: base)"
    echo "   $OUT/orbbec_base_color.yaml  camera_name: base_color（彩色内参）"
    echo "   $OUT/orbbec_base_ir.yaml     camera_name: base_ir（对齐深度内参）"
    echo
    echo "内参 K："
    grep -A5 "camera_matrix" "$OUT/ost.yaml"
    echo
    echo "up_nero.sh 会自动加载这两个 YAML；直接启动即可："
    echo "  bash driver/up_nero.sh"
else
    echo "⚠️ tar 包内没有 ost.yaml，内容如下："
    ls -l "$TMP"
    exit 1
fi
