#!/usr/bin/env python3
"""Calibrate the fixed Orbbec base camera extrinsics (plan A).

Assumes:
  - The wrist JR0002 intrinsics and hand-eye transform are already calibrated
    (~/nero_ros_ws/calibration/jr0002/.../jr0002.yaml and
     ~/nero_ros_ws/pick_place/calibration.json "handeye" translation/rotation).
  - The Orbbec DaBai DCW color intrinsics are calibrated
    (~/nero_ros_ws/calibration/orbbec_base/orbbec_base_color.yaml).
  - A chessboard with 8x11 inner corners (9x12 squares), 30 mm per square, is
    visible in BOTH the fixed base camera and the wrist camera at the same
    time; the arm is stationary.

Method:
  1. Read current joints from ethercat_probe --check-j (read-only).
  2. Compute T_base_gripper via URDF FK (NERO-arm nero_kinematics).
  3. Wrist camera PnP -> T_wristcam_board; assemble
       T_base_board = T_base_gripper @ T_gripper_wristcam @ T_wristcam_board.
  4. Base camera PnP -> T_basecam_board.
  5. T_base_basecam = T_base_board @ inv(T_basecam_board).

The 180-degree chessboard in-plane ambiguity is resolved with the printed
black/white pattern: for each camera the two candidate corner orderings imply
opposite color polarities; the pair with matching polarity uses the same
physical board frame and yields the same T_base_basecam.

Output:
  ~/nero_ros_ws/calibration/orbbec_base/base_camera_extrinsics_<ts>.json
  ~/nero_ros_ws/calibration/orbbec_base/base_camera_extrinsics.json  (latest)
  debug images next to it: base_extrinsics_debug.png / wrist_extrinsics_debug.png
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.node import Node
from sensor_msgs.msg import Image

def env_path(name: str, default: Path) -> Path:
    """Use an explicit environment override or expand the conventional home path."""
    return Path(os.environ.get(name, str(default))).expanduser()


HOME = Path.home()
NERO_ARM_ROOT = env_path("NERO_ARM_ROOT", HOME / "NERO-arm")
NERO_ROS_WS = env_path("NERO_ROS_WS", HOME / "nero_ros_ws")
PROBE = env_path("NERO_PROBE", NERO_ARM_ROOT / ".build/ethercat/ethercat_probe")
INTERFACE = os.environ.get("NERO_INTERFACE", "enp86s0")
SLAVE = 0
BUS = 1  # NERO CAN bus index on the Encos gateway (was 0 before the 2026-12-18 power cycle)
NERO_CORE = env_path("NERO_CORE", NERO_ARM_ROOT / "core")
WRIST_INTRINSICS = env_path(
    "NERO_WRIST_INTRINSICS",
    NERO_ROS_WS / "calibration/jr0002/20261216-043024/jr0002.yaml")
BASE_INTRINSICS = env_path(
    "NERO_BASE_INTRINSICS",
    NERO_ROS_WS / "calibration/orbbec_base/orbbec_base_color.yaml")
CALIBRATION_JSON = env_path(
    "NERO_CALIBRATION_JSON", NERO_ROS_WS / "pick_place/calibration.json")
OUT_DIR = env_path(
    "NERO_BASE_OUT_DIR", NERO_ROS_WS / "calibration/orbbec_base")
LAUNCH_FILE = env_path(
    "NERO_LAUNCH_FILE",
    NERO_ROS_WS / "src/nero_ethercat_ros/launch/nero.launch.py")

SQUARE_M = 0.030
BOARD_SIZES = [(11, 8), (8, 11)]   # (cols, rows) inner corners; 8x11 or 11x8
BASE_TOPIC = "/base/color/image_raw"
WRIST_TOPIC = "/wrist/image_raw"


# ---------------------------------------------------------------- utilities

def load_intrinsics(path: Path):
    data = yaml.safe_load(path.read_text())
    K = np.asarray(data["camera_matrix"]["data"], dtype=float).reshape(3, 3)
    D = np.asarray(data["distortion_coefficients"]["data"], dtype=float).ravel()
    return K, D


def read_joints_deg():
    """Read joint angles (deg) with the read-only probe check (no motion)."""
    cmd = [str(PROBE), INTERFACE, str(SLAVE), str(BUS), "--check-j"]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=15)
    out = res.stdout + res.stderr
    m = re.search(r"NERO_CONTROL_READY \(deg\)\s+([-\d.]+)\s+([-\d.]+)\s+"
                  r"([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)\s+([-\d.]+)",
                  out)
    if not m:
        raise RuntimeError(
            "Cannot read joints from ethercat_probe --check-j; is another "
            "process holding EtherCAT?\n" + out[-600:])
    return [float(m.group(i)) for i in range(1, 8)]


def forward_kinematics_base_gripper(q_deg):
    """4x4 T_base_link_from_gripper_base (meters) via NERO-arm nero_kinematics."""
    if str(NERO_CORE) not in sys.path:
        sys.path.insert(0, str(NERO_CORE))
    import nero_kinematics as nk  # noqa: E402
    q_rad = [math.radians(v) for v in q_deg]
    m = nk.forward_kinematics(q_rad, include_flange=True)
    T = np.eye(4)
    for i in range(3):
        for j in range(3):
            T[i, j] = float(m[i][j])
        T[i, 3] = float(m[i][3])
    return T


def load_handeye_gripper_wristcam(path: Path):
    """T_gripper_base_from_wrist_camera_optical (meters) from calibration.json."""
    data = json.loads(path.read_text())
    h = data["handeye"]
    R = np.asarray(h["rotation"], dtype=float).reshape(3, 3)
    t_mm = np.asarray(h["translation"], dtype=float).reshape(3)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t_mm / 1000.0
    return T, h


def rotation_to_quaternion(R):
    """Rotation matrix -> quaternion (x, y, z, w)."""
    R = np.asarray(R, dtype=float)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        w = 0.25 * S
        x = (R[2, 1] - R[1, 2]) / S
        y = (R[0, 2] - R[2, 0]) / S
        z = (R[1, 0] - R[0, 1]) / S
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        S = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / S
        x = 0.25 * S
        y = (R[0, 1] + R[1, 0]) / S
        z = (R[0, 2] + R[2, 0]) / S
    elif R[1, 1] > R[2, 2]:
        S = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / S
        x = (R[0, 1] + R[1, 0]) / S
        y = 0.25 * S
        z = (R[1, 2] + R[2, 1]) / S
    else:
        S = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / S
        x = (R[0, 2] + R[2, 0]) / S
        y = (R[1, 2] + R[2, 1]) / S
        z = 0.25 * S
    return [float(x), float(y), float(z), float(w)]


def save_preview_image(bgr_base, bgr_wrist, out_path):
    """Save a side-by-side base/wrist preview image."""
    h = max(bgr_base.shape[0], bgr_wrist.shape[0])
    def pad(img):
        if img.shape[0] < h:
            return cv2.copyMakeBorder(img, 0, h - img.shape[0], 0, 0,
                                      cv2.BORDER_CONSTANT, value=(30, 30, 30))
        return img
    left = pad(bgr_base.copy())
    right = pad(bgr_wrist.copy())
    cv2.putText(left, "BASE camera (fixed)", (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.putText(right, "WRIST camera (on arm)", (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    comb = np.hstack([left, right])
    cv2.imwrite(str(out_path), comb)
    return out_path


def _tf_arguments(frame_id, child_frame_id, T):
    x, y, z = T[:3, 3]
    qx, qy, qz, qw = rotation_to_quaternion(T[:3, :3])
    return (
        f'arguments=["--frame-id", "{frame_id}", '
        f'"--child-frame-id", "{child_frame_id}",\n'
        f'                   "--x", "{x:.6f}", "--y", "{y:.6f}", '
        f'"--z", "{z:.6f}",\n'
        f'                   "--qx", "{qx:.6f}", "--qy", "{qy:.6f}", '
        f'"--qz", "{qz:.6f}", "--qw", "{qw:.6f}"],'
    )


def update_launch_file(launch_path, T_base_cam, T_gripper_wristcam):
    """Update base_cam_tf and wrist_cam_tf blocks in nero.launch.py.

    nero_ros_ws is built with --symlink-install, so editing the source launch
    file takes effect immediately without rebuilding.
    """
    if not launch_path.exists():
        raise FileNotFoundError(launch_path)
    original = launch_path.read_text()
    pattern_tpl = r"    {name} = Node\(\n.*?\n    \)\n"

    def replace_block(text, name, new_block):
        pattern = re.compile(pattern_tpl.format(name=re.escape(name)), re.S)
        if not pattern.search(text):
            raise RuntimeError(f"launch block {name} not found in {launch_path}")
        return pattern.sub(lambda _m: new_block, text, count=1)

    base_block = (
        "    base_cam_tf = Node(\n"
        "        package=\"tf2_ros\",\n"
        "        executable=\"static_transform_publisher\",\n"
        "        name=\"base_camera_tf\",\n"
        "        condition=IfCondition(use_cameras),\n"
        f"        {_tf_arguments('world', 'base_color_optical_frame', T_base_cam)}\n"
        "    )\n"
    )
    wrist_block = (
        "    wrist_cam_tf = Node(\n"
        "        package=\"tf2_ros\",\n"
        "        executable=\"static_transform_publisher\",\n"
        "        name=\"wrist_camera_tf\",\n"
        "        condition=IfCondition(use_cameras),\n"
        f"        {_tf_arguments('gripper_base', 'wrist_camera_optical_frame', T_gripper_wristcam)}\n"
        "    )\n"
    )
    new_text = replace_block(original, "base_cam_tf", base_block)
    new_text = replace_block(new_text, "wrist_cam_tf", wrist_block)
    try:
        compile(new_text, str(launch_path), "exec")
    except SyntaxError as exc:
        raise RuntimeError(
            f"refusing to write invalid launch file: {exc}") from exc
    backup = launch_path.with_name(
        launch_path.name + ".bak-" + time.strftime("%Y%m%d-%H%M%S"))
    shutil.copy2(launch_path, backup)
    launch_path.write_text(new_text)
    return backup


def make_object_points(cols, rows, square):
    """Object points in a CANONICAL board frame (long inner side = +X).

    OpenCV returns corners row-major (j outer, i inner) for patternSize
    (cols, rows). If the board appears transposed in the image (8,11 vs 11,8),
    map the long axis to canonical +X so both cameras share the same physical
    board frame up to a 180-degree in-plane rotation (resolved by polarity).
    """
    long_c, short_c = max(cols, rows), min(cols, rows)
    if cols >= rows:  # long axis along cols (i)
        xs = (np.arange(cols) - (cols - 1) / 2.0) * square
        ys = (np.arange(rows) - (rows - 1) / 2.0) * square
        X, Y = np.meshgrid(xs, ys)      # rows j outer, cols i inner
        X, Y = X, Y
    else:             # long axis along rows (j)
        ix = (np.arange(cols) - (cols - 1) / 2.0) * square
        jy = (np.arange(rows) - (rows - 1) / 2.0) * square
        I, J = np.meshgrid(ix, jy)      # rows j outer, cols i inner
        X, Y = J, I
    return np.column_stack([X.reshape(-1), Y.reshape(-1),
                            np.zeros(X.size)]).astype(np.float64)


def image_to_gray(msg: Image):
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.encoding == "rgb8":
        arr = buf.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(arr, cv2.COLOR_RGB2GRAY)
    if msg.encoding == "bgr8":
        arr = buf.reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(arr, cv2.COLOR_BGR2GRAY)
    if msg.encoding in ("mono8", "8UC1"):
        return buf.reshape(msg.height, msg.width)
    raise ValueError(f"unsupported image encoding {msg.encoding}")


def image_to_bgr(msg: Image):
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(buf.reshape(msg.height, msg.width, 3),
                            cv2.COLOR_RGB2BGR)
    if msg.encoding == "bgr8":
        return buf.reshape(msg.height, msg.width, 3).copy()
    if msg.encoding in ("mono8", "8UC1"):
        return cv2.cvtColor(buf.reshape(msg.height, msg.width),
                            cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported image encoding {msg.encoding}")


class ImageNode(Node):
    def __init__(self, base_topic, wrist_topic):
        super().__init__("calibrate_base_extrinsics")
        self.lock = threading.Lock()
        self.base = None
        self.wrist = None
        self.base_count = 0
        self.wrist_count = 0
        self.base_shape = None
        self.wrist_shape = None
        self.create_subscription(Image, base_topic, self._base_cb, 2)
        self.create_subscription(Image, wrist_topic, self._wrist_cb, 2)

    def _base_cb(self, msg):
        with self.lock:
            self.base_count += 1
            self.base_shape = (msg.width, msg.height, msg.encoding)
            self.base = (msg, time.monotonic())

    def _wrist_cb(self, msg):
        with self.lock:
            self.wrist_count += 1
            self.wrist_shape = (msg.width, msg.height, msg.encoding)
            self.wrist = (msg, time.monotonic())

    def latest(self):
        with self.lock:
            return self.base, self.wrist

    def stats(self):
        with self.lock:
            return (self.base_count, self.wrist_count,
                    self.base_shape, self.wrist_shape)


# ---------------------------------------------------------------- board

def detect_board(gray):
    for cols, rows in BOARD_SIZES:
        flags = cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows), flags)
        if ok:
            return (cols, rows), corners.reshape(-1, 2).astype(np.float64)
        ok, corners = cv2.findChessboardCorners(
            gray, (cols, rows),
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
            corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
            return (cols, rows), corners.reshape(-1, 2).astype(np.float64)
    return None, None


def color_polarity(gray, cols, rows, rvec, tvec, K, D, square, margin=8):
    """Sample interior square centers and return mean(brightness * parity)."""
    xs = (np.arange(cols - 1) + 0.5 - (cols - 1) / 2.0) * square
    ys = (np.arange(rows - 1) + 0.5 - (rows - 1) / 2.0) * square
    X, Y = np.meshgrid(xs, ys)
    pts = np.column_stack([X.reshape(-1), Y.reshape(-1),
                           np.zeros(X.size)]).astype(np.float64)
    uv, _ = cv2.projectPoints(pts, rvec, tvec, K, D)
    uv = uv.reshape(-1, 2)
    h, w = gray.shape[:2]
    values, parities = [], []
    for idx, (u, v) in enumerate(uv):
        if u < margin or v < margin or u >= w - margin or v >= h - margin:
            continue
        # bilinear sample of a 3x3 average
        x0, y0 = int(round(u)), int(round(v))
        patch = gray[max(0, y0 - 1):y0 + 2, max(0, x0 - 1):x0 + 2]
        if patch.size == 0:
            continue
        values.append(float(patch.mean()))
        # index in meshgrid: row = idx // (cols-1), col = idx % (cols-1)
        r = idx // (cols - 1)
        c = idx % (cols - 1)
        parities.append(1.0 if ((r + c) % 2 == 0) else -1.0)
    if len(values) < 8:
        return 0.0, len(values)
    vals = np.asarray(values)
    par = np.asarray(parities)
    score = float(np.mean((vals - vals.mean()) * par))
    return score, len(values)


def solve_candidate(gray, corners, cols, rows, K, D, square, flip):
    pts = corners[::-1].copy() if flip else corners.copy()
    obj = make_object_points(cols, rows, square)
    ok, rvec, tvec = cv2.solvePnP(obj, pts, K, D, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        raise RuntimeError("solvePnP failed")
    try:
        rvec, tvec = cv2.solvePnPRefineLM(obj, pts, K, D, rvec, tvec)
    except cv2.error:
        pass
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, D)
    proj = proj.reshape(-1, 2)
    rms = float(np.sqrt(np.mean(np.sum((proj - pts) ** 2, axis=1))))
    score, n = color_polarity(gray, cols, rows, rvec, tvec, K, D, square)
    R = cv2.Rodrigues(rvec)[0]
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tvec.reshape(3)
    return dict(T=T, rvec=rvec, tvec=tvec, rms=rms, polarity_score=score,
                polarity_n=n, corners=pts)


def pnp_with_polarity(gray, corners, cols, rows, K, D, square):
    """Return both flip candidates and choose a canonical one by polarity sign.

    The returned T maps board coords to camera optical frame. The sign of
    `polarity_score` is the inferred physical coloring polarity; two cameras
    must use candidates with the SAME sign.
    """
    c0 = solve_candidate(gray, corners, cols, rows, K, D, square, False)
    c1 = solve_candidate(gray, corners, cols, rows, K, D, square, True)
    return c0, c1


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--base-topic", default=BASE_TOPIC)
    ap.add_argument("--wrist-topic", default=WRIST_TOPIC)
    ap.add_argument("--max-wait", type=float, default=20.0)
    ap.add_argument("--samples", type=int, default=3)
    ap.add_argument("--no-write", action="store_true")
    ap.add_argument("--max-joint-drift", type=float, default=0.2,
                    help="max allowed joint change (deg) during capture; "
                         "the arm must be stationary/braked for FK to be valid")
    ap.add_argument("--apply-launch", action="store_true",
                    help="write calibrated base/wrist camera extrinsics into "
                         "nero.launch.py (creates a timestamped backup)")
    ap.add_argument("--launch-path", default=str(LAUNCH_FILE),
                    help="path to nero.launch.py for --apply-launch")
    args = ap.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    K_base, D_base = load_intrinsics(BASE_INTRINSICS)
    K_wrist, D_wrist = load_intrinsics(WRIST_INTRINSICS)
    T_gripper_wristcam, handeye = load_handeye_gripper_wristcam(CALIBRATION_JSON)
    print(f"wrist intrinsics: fx={K_wrist[0,0]:.2f} fy={K_wrist[1,1]:.2f} "
          f"cx={K_wrist[0,2]:.2f} cy={K_wrist[1,2]:.2f}")
    print(f"base  intrinsics: fx={K_base[0,0]:.2f} fy={K_base[1,1]:.2f} "
          f"cx={K_base[0,2]:.2f} cy={K_base[1,2]:.2f}")
    print("hand-eye T_gripper_base_from_wristcam translation (mm):",
          handeye["translation"])

    q0_deg = read_joints_deg()
    print("joints (deg):", [round(v, 2) for v in q0_deg])
    T_base_gripper = forward_kinematics_base_gripper(q0_deg)
    T_base_wristcam = T_base_gripper @ T_gripper_wristcam

    rclpy.init()
    node = ImageNode(args.base_topic, args.wrist_topic)
    results = []
    saved_debug = False
    last_status_t = 0.0
    last_det_state = None
    last_err_print_t = 0.0
    try:
        deadline = time.monotonic() + args.max_wait
        while len(results) < args.samples and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            base, wrist = node.latest()
            if now - last_status_t >= 1.0:
                last_status_t = now
                bc, wc, bs, ws = node.stats()
                age_b = None if base is None else round(now - base[1], 1)
                age_w = None if wrist is None else round(now - wrist[1], 1)
                print(f"[rt] 收到帧 base={bc} wrist={wc} "
                      f"分辨率 base={bs} wrist={ws} "
                      f"最新帧延迟 base={age_b}s wrist={age_w}s "
                      f"已采样本={len(results)}/{args.samples}", flush=True)
            if base is None or wrist is None:
                continue
            bmsg, bt = base
            wmsg, wt = wrist
            if abs(bt - wt) > 1.0:
                continue
            if (now - bt > 1.0) or (now - wt > 1.0):
                continue
            gray_b = image_to_gray(bmsg)
            gray_w = image_to_gray(wmsg)
            size_b, corners_b = detect_board(gray_b)
            size_w, corners_w = detect_board(gray_w)
            det_state = (size_b, size_w)
            if det_state != last_det_state:
                last_det_state = det_state
                # Always save what the cameras currently see so the user can
                # inspect the raw images.
                cv2.imwrite(str(OUT_DIR / "base_latest_raw.png"),
                            image_to_bgr(bmsg))
                cv2.imwrite(str(OUT_DIR / "wrist_latest_raw.png"),
                            image_to_bgr(wmsg))
                print(f"[检测] 棋盘识别结果: base={size_b} wrist={size_w}; "
                      f"已保存最新原图 "
                      f"{OUT_DIR}/base_latest_raw.png 和 "
                      f"{OUT_DIR}/wrist_latest_raw.png", flush=True)
            if size_b is None or size_w is None:
                time.sleep(0.2)
                continue
            cols_b, rows_b = size_b
            cols_w, rows_w = size_w
            cb0, cb1 = pnp_with_polarity(gray_b, corners_b, cols_b, rows_b,
                                          K_base, D_base, SQUARE_M)
            cw0, cw1 = pnp_with_polarity(gray_w, corners_w, cols_w, rows_w,
                                          K_wrist, D_wrist, SQUARE_M)
            sb0, sb1 = (1 if cb0["polarity_score"] > 0 else -1,
                        1 if cb1["polarity_score"] > 0 else -1)
            sw0, sw1 = (1 if cw0["polarity_score"] > 0 else -1,
                        1 if cw1["polarity_score"] > 0 else -1)
            if sb0 == 0 or sb1 == 0 or sw0 == 0 or sw1 == 0:
                if now - last_err_print_t > 1.0:
                    last_err_print_t = now
                    print("  polarity scores unavailable; check image "
                          "contrast/exposure", flush=True)
                time.sleep(0.2)
                continue
            if sb0 == sb1 or sw0 == sw1:
                if now - last_err_print_t > 1.0:
                    last_err_print_t = now
                    print("  polarity ambiguity not resolvable (scores same "
                          f"sign): base={sb0}/{sb1} wrist={sw0}/{sw1}; "
                          "check board contrast", flush=True)
                time.sleep(0.2)
                continue
            # Keep wrist candidate cw0 and pick the base candidate whose
            # coloring polarity sign equals cw0's. Since each pair's two
            # candidates have opposite signs, this always yields a match and
            # both cameras share the same physical board frame.
            wrist_cand = cw0
            if sb0 == sw0:
                base_cand = cb0
            elif sb1 == sw0:
                base_cand = cb1
            else:
                if now - last_err_print_t > 1.0:
                    last_err_print_t = now
                    print(f"  no polarity match between cameras "
                          f"(base={sb0}/{sb1} wrist={sw0}/{sw1}); skip",
                          flush=True)
                time.sleep(0.2)
                continue

            # Save annotated debug images immediately, even if the joint
            # consistency check below fails.
            dbg_b = image_to_bgr(bmsg)
            for (u, v) in base_cand["corners"]:
                cv2.circle(dbg_b, (int(round(u)), int(round(v))), 3,
                           (0, 255, 0), -1)
            cv2.imwrite(str(OUT_DIR / "base_extrinsics_debug.png"), dbg_b)
            dbg_w = image_to_bgr(wmsg)
            for (u, v) in wrist_cand["corners"]:
                cv2.circle(dbg_w, (int(round(u)), int(round(v))), 3,
                           (0, 255, 0), -1)
            cv2.imwrite(str(OUT_DIR / "wrist_extrinsics_debug.png"), dbg_w)
            save_preview_image(dbg_b, dbg_w,
                               OUT_DIR / "base_extrinsics_preview.png")
            saved_debug = True
            print(f"  已保存标注图: {OUT_DIR}/base_extrinsics_debug.png "
                  f"{OUT_DIR}/wrist_extrinsics_debug.png; 预览图: "
                  f"{OUT_DIR}/base_extrinsics_preview.png "
                  f"(底座与腕部并排)"
                  f" (base_rms={base_cand['rms']:.3f}px "
                  f"wrist_rms={wrist_cand['rms']:.3f}px)", flush=True)

            T_base_board = T_base_wristcam @ wrist_cand["T"]
            T_base_basecam = T_base_board @ np.linalg.inv(base_cand["T"])
            q_now = read_joints_deg()
            dq = max(abs(a - b) for a, b in zip(q_now, q0_deg))
            if dq > args.max_joint_drift:
                print(f"ERROR: 采图期间机械臂发生了 {dq:.2f} deg 的关节变化"
                      f" (允许 {args.max_joint_drift} deg)。"
                      "腕相机外参依赖当前 FK，机械臂必须保持静止/抱闸，"
                      "当前机械臂处于急停/未使能状态时可能会因重力下沉。"
                      "请固定机械臂后再试；本次结果不保存。", flush=True)
                return 2
            results.append(dict(
                T_base_basecam=T_base_basecam,
                T_base_board=T_base_board,
                header_b=base_cand,
                header_w=wrist_cand,
                polarity=dict(base=[sb0, sb1], wrist=[sw0, sw1]),
                size_base=list(size_b), size_wrist=list(size_w),
                q_deg=q_now,
            ))
            print(f"  sample {len(results)}/{args.samples}: "
                  f"base_rms={base_cand['rms']:.3f}px "
                  f"wrist_rms={wrist_cand['rms']:.3f}px "
                  f"base_t={np.round(T_base_basecam[:3,3],4).tolist()}"
                  f" -> {OUT_DIR}/base_extrinsics_debug.png", flush=True)
            # Save a partial result after every accepted sample so an
            # interrupted run still leaves inspectable data.
            try:
                partial = {
                    "partial": True,
                    "samples": len(results),
                    "T_world_from_base_camera_optical":
                        T_base_basecam.tolist(),
                    "translation_m": T_base_basecam[:3, 3].tolist(),
                    "rotation_matrix": T_base_basecam[:3, :3].tolist(),
                    "joints_deg": q_now,
                    "base_rms_px": base_cand["rms"],
                    "wrist_rms_px": wrist_cand["rms"],
                }
                (OUT_DIR / "base_camera_extrinsics_partial.json").write_text(
                    json.dumps(partial, indent=2))
            except OSError:
                pass
            time.sleep(0.15)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    if not results:
        print("ERROR: no valid paired board detection from base and wrist "
              "cameras.", file=sys.stderr)
        return 1

    Ts = np.array([r["T_base_basecam"] for r in results])
    t_med = np.median(Ts[:, :3, 3], axis=0)
    # Rotation: use the sample closest to the translation median.
    idx = int(np.argmin(np.linalg.norm(Ts[:, :3, 3] - t_med, axis=1)))
    R_med = Ts[idx, :3, :3]
    T_final = np.eye(4)
    T_final[:3, :3] = R_med
    T_final[:3, 3] = t_med
    spread_t = float(np.max(np.linalg.norm(Ts[:, :3, 3] - t_med, axis=1)))
    print("\n=== BASE CAMERA EXTRINSICS (world/base_link -> base camera optical) ===")
    print("T =\n", np.array2string(T_final, precision=5, suppress_small=True))
    print("translation (m):", np.round(T_final[:3, 3], 6).tolist())
    q_xyzw = rotation_to_quaternion(R_med)
    print("quaternion (x y z w):", [round(v, 6) for v in q_xyzw])
    print(f"samples={len(results)}  max translation spread={spread_t*1000:.3f} mm")
    print("board center in base frame (m):",
          np.round(results[idx]["T_base_board"][:3, 3], 4).tolist())

    # Sanity: project current gripper_base position into base camera image.
    base_cam_T = np.linalg.inv(T_final)
    p_g = (T_base_gripper @ np.array([0.0, 0.0, 0.0, 1.0]))[:3]
    cam_pt = (base_cam_T @ np.r_[p_g, 1.0])[:3]
    if cam_pt[2] > 0:
        uv, _ = cv2.projectPoints(p_g.reshape(1, 3),
                                  cv2.Rodrigues(base_cam_T[:3, :3])[0],
                                  base_cam_T[:3, 3], K_base, D_base)
        print("projected current gripper_base in base image (u,v):",
              np.round(uv.reshape(2), 1).tolist())

    # Warn if board plane is not roughly horizontal.
    zb = results[idx]["T_base_board"][2, 2]
    print(f"board normal z-component in base frame: {zb:.4f} "
          f"(abs should be near 1 if the board lies flat)")

    if args.no_write:
        return 0
    ts = time.strftime("%Y%m%d-%H%M%S")
    payload = {
        "calibrated_at": ts,
        "method": "plan_A_wrist_handeye_plus_base_pnp",
        "board": {"inner_corners_base": results[idx]["size_base"],
                  "inner_corners_wrist": results[idx]["size_wrist"],
                  "square_m": SQUARE_M},
        "joints_deg": q0_deg,
        "T_base_link_from_gripper_base": T_base_gripper.tolist(),
        "T_gripper_base_from_wristcam": T_gripper_wristcam.tolist(),
        "T_wristcam_from_board_latest":
            results[idx]["header_w"]["T"].tolist(),
        "T_basecam_from_board_latest":
            results[idx]["header_b"]["T"].tolist(),
        "T_base_link_from_board": results[idx]["T_base_board"].tolist(),
        "T_world_from_base_camera_optical": T_final.tolist(),
        "translation_m": T_final[:3, 3].tolist(),
        "rotation_matrix": R_med.tolist(),
        "quaternion_xyzw": q_xyzw,
        "reprojection_rms_px": {
            "base": [round(r["header_b"]["rms"], 4) for r in results],
            "wrist": [round(r["header_w"]["rms"], 4) for r in results],
        },
        "polarity_scores": [r["polarity"] for r in results],
        "translation_spread_mm": spread_t * 1000.0,
        "camera_center_distance_m": float(np.linalg.norm(
            T_final[:3, 3] - T_base_wristcam[:3, 3])),
        "base_camera_frame": "base_color_optical_frame",
        "parent_frame": "world",
    }
    out = OUT_DIR / f"base_camera_extrinsics_{ts}.json"
    out.write_text(json.dumps(payload, indent=2))
    (OUT_DIR / "base_camera_extrinsics.json").write_text(
        json.dumps(payload, indent=2))
    print("saved:", out)
    print("saved:", OUT_DIR / "base_camera_extrinsics.json")
    print("\nlaunch args snippet:")
    x, y, z = T_final[:3, 3]
    qx, qy, qz, qw = q_xyzw
    print(f"  --x {x:.6f} --y {y:.6f} --z {z:.6f} "
          f"--qx {qx:.6f} --qy {qy:.6f} --qz {qz:.6f} --qw {qw:.6f}")
    print("base<->wrist camera center distance (m):",
          round(payload["camera_center_distance_m"], 6))
    if args.apply_launch:
        launch_path = Path(args.launch_path)
        backup = update_launch_file(launch_path, T_final,
                                    T_gripper_wristcam)
        print("updated launch file:", launch_path)
        print("backup:", backup)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
