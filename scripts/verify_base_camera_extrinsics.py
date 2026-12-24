#!/usr/bin/env python3
"""Verify the calibrated base-camera extrinsics independently of the board.

Reads the depth stream of the fixed Orbbec camera, extracts dominant planes
from the point cloud (RANSAC), transforms them into the robot base frame with
the saved extrinsics, and reports how horizontal the scene's big flat surfaces
(table/floor) are.

If the extrinsics are correct, the table/floor planes have a normal along
base_link +/-z (tilt ~ 0 deg) and sit near the calibrated table height. When the
base camera has moved since calibration, the same planes appear tilted by
several degrees. This check only uses the base camera and saved calibration
files; it never touches EtherCAT or the arm.
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

NERO_ROS_WS = Path(os.environ.get("NERO_ROS_WS", "~/nero_ros_ws")).expanduser()
BASE_INTRINSICS = Path(os.environ.get(
    "NERO_BASE_INTRINSICS",
    str(NERO_ROS_WS / "calibration/orbbec_base/orbbec_base_color.yaml"))).expanduser()
EXTRINSICS_JSON = Path(os.environ.get(
    "NERO_BASE_EXTRINSICS",
    str(NERO_ROS_WS / "calibration/orbbec_base/base_camera_extrinsics.json"))).expanduser()
OUT_DIR = Path(os.environ.get(
    "NERO_BASE_OUT_DIR",
    str(NERO_ROS_WS / "calibration/orbbec_base"))).expanduser()
DEPTH_COLOR_ALIGNMENT = OUT_DIR / "depth_color_alignment.json"
DEPTH_TOPIC = "/base/depth/image_raw"
COLOR_TOPIC = "/base/color/image_raw"


def load_intrinsics(path: Path):
    import yaml
    data = yaml.safe_load(path.read_text())
    K = np.asarray(data["camera_matrix"]["data"], dtype=float).reshape(3, 3)
    D = np.asarray(data["distortion_coefficients"]["data"], dtype=float).ravel()
    return K, D


def load_extrinsics(path: Path):
    data = json.loads(path.read_text())
    T = np.asarray(data["T_world_from_base_camera_optical"], dtype=float)
    return T, data


def depth_msg_to_meters(msg) -> np.ndarray:
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.encoding in ("16UC1", "mono16"):
        arr = raw.view(np.uint16).reshape(msg.height, msg.width).astype(np.float32)
        return arr / 1000.0
    if msg.encoding == "32FC1":
        return raw.view(np.float32).reshape(msg.height, msg.width)
    raise ValueError(f"unsupported depth encoding {msg.encoding}")


def color_msg_to_bgr(msg) -> np.ndarray:
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(raw.reshape(msg.height, msg.width, 3),
                            cv2.COLOR_RGB2BGR)
    if msg.encoding == "bgr8":
        return raw.reshape(msg.height, msg.width, 3).copy()
    if msg.encoding in ("mono8", "8UC1"):
        return cv2.cvtColor(raw.reshape(msg.height, msg.width),
                            cv2.COLOR_GRAY2BGR)
    raise ValueError(f"unsupported color encoding {msg.encoding}")


def extract_planes(points: np.ndarray, rng, *, max_planes: int,
                   iterations: int, threshold: float,
                   min_inliers: int):
    """Iterative RANSAC plane extraction; returns list of dicts."""
    planes = []
    remaining = points
    for _ in range(max_planes):
        if len(remaining) < min_inliers:
            break
        best = None
        n_pts = len(remaining)
        sample_idx = rng.integers(0, n_pts, size=(iterations, 3))
        for tri in sample_idx:
            p = remaining[tri]
            normal = np.cross(p[1] - p[0], p[2] - p[0])
            norm = np.linalg.norm(normal)
            if norm < 1e-9:
                continue
            normal /= norm
            dist = -float(normal @ p[0])
            d_vals = remaining @ normal + dist
            count = int(np.sum(np.abs(d_vals) < threshold))
            if best is None or count > best[0]:
                best = (count, normal, dist)
        if best is None or best[0] < min_inliers:
            break
        _, normal, dist = best
        d_vals = remaining @ normal + dist
        inliers = np.abs(d_vals) < threshold
        inlier_pts = remaining[inliers]
        center = inlier_pts.mean(axis=0)
        _, _, vt = np.linalg.svd(inlier_pts - center, full_matrices=False)
        normal = vt[2]
        if normal @ center + dist > 0:
            normal = -normal
        dist = -float(normal @ center)
        rms = float(np.sqrt(np.mean(((inlier_pts - center) @ normal) ** 2)))
        # Keep the median depth of the plane for a stability sanity check.
        planes.append(dict(
            n=int(inliers.sum()),
            normal_cam=normal.tolist(),
            center_cam=center.tolist(),
            distance=float(-dist),
            rms=float(rms),
        ))
        remaining = remaining[~inliers]
    return planes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--intrinsics", default=str(BASE_INTRINSICS))
    ap.add_argument("--extrinsics", default=str(EXTRINSICS_JSON))
    ap.add_argument("--depth-topic", default=DEPTH_TOPIC)
    ap.add_argument("--color-topic", default=COLOR_TOPIC)
    ap.add_argument("--max-wait", type=float, default=15.0)
    ap.add_argument("--step", type=int, default=2)
    ap.add_argument("--planes", type=int, default=4)
    ap.add_argument("--iterations", type=int, default=350)
    ap.add_argument("--threshold-m", type=float, default=0.008)
    ap.add_argument("--min-inliers", type=int, default=1500)
    ap.add_argument("--tilt-warn-deg", type=float, default=2.0,
                    help="max acceptable tilt of a dominant flat surface "
                         "relative to base_link horizontal")
    ap.add_argument("--check-tf", action="store_true",
                    help="also compare the live world->base_color_optical_frame "
                         "TF against the JSON (needs a running ROS graph)")
    ap.add_argument("--depth-color-alignment",
                    default=str(DEPTH_COLOR_ALIGNMENT),
                    help="optional JSON mapping depth-cloud vectors into the "
                         "color optical frame (fixes the ~6.5 deg Orbbec "
                         "DaBai DCW depth/color frame mismatch)")
    ap.add_argument("--no-write", action="store_true")
    args = ap.parse_args()

    K, D = load_intrinsics(Path(args.intrinsics))
    T, extr = load_extrinsics(Path(args.extrinsics))
    R = T[:3, :3]
    t = T[:3, 3]
    R_dc = np.eye(3)
    align_path = Path(args.depth_color_alignment)
    if align_path.is_file():
        try:
            align = json.loads(align_path.read_text())
            R_dc = np.asarray(align["depth_to_color_rotation"],
                              dtype=float).reshape(3, 3)
            print(f"applying depth->color rotation from {align_path} "
                  f"({align.get('angle_deg', 0):.2f} deg)")
        except Exception as exc:  # noqa: BLE001
            print(f"warning: could not load {align_path}: {exc}")
    else:
        print(f"no depth->color alignment file at {align_path}; "
              "using raw depth point cloud (tilt may be biased)")
    print(f"extrinsics: {args.extrinsics}")
    print(f"  translation (m): {np.round(t, 6).tolist()}")
    print(f"  calibrated_at:   {extr.get('calibrated_at')}")

    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    class Node_(Node):
        def __init__(self):
            super().__init__("verify_base_extrinsics")
            self.depth = None
            self.color = None
            self.create_subscription(Image, args.depth_topic,
                                     lambda m: setattr(self, "depth", m), 2)
            self.create_subscription(Image, args.color_topic,
                                     lambda m: setattr(self, "color", m), 2)

    rclpy.init()
    node = Node_()
    deadline = time.monotonic() + args.max_wait
    while time.monotonic() < deadline and (node.depth is None
                                           or node.color is None):
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.depth is None:
        node.destroy_node()
        rclpy.shutdown()
        print(f"ERROR: no depth frame received on {args.depth_topic}",
              file=sys.stderr)
        return 2
    depth_msg = node.depth
    color_msg = node.color
    node.destroy_node()
    rclpy.shutdown()

    depth = depth_msg_to_meters(depth_msg)
    color = color_msg_to_bgr(color_msg) if color_msg is not None else None
    H, W = depth.shape
    step = max(1, args.step)
    u, v = np.meshgrid(np.arange(0, W, step), np.arange(0, H, step))
    d = depth[::step, ::step]
    valid = (d > 0.15) & (d < 4.0)
    uu = u[valid].astype(np.float32)
    vv = v[valid].astype(np.float32)
    zz = d[valid].astype(np.float32)
    X = (uu - K[0, 2]) * zz / K[0, 0]
    Y = (vv - K[1, 2]) * zz / K[1, 1]
    P = np.column_stack([X, Y, zz]).astype(np.float64)
    if len(P) > 60000:
        rng = np.random.default_rng(0)
        P = P[rng.choice(len(P), 60000, replace=False)]
    print(f"depth: {depth_msg.width}x{depth_msg.height} {depth_msg.encoding}, "
          f"{len(P)} valid 3D points (step={step})")
    if len(P) < args.min_inliers:
        print("ERROR: too few valid depth points", file=sys.stderr)
        return 2

    rng = np.random.default_rng(1)
    planes = extract_planes(
        P, rng, max_planes=args.planes, iterations=args.iterations,
        threshold=args.threshold_m, min_inliers=args.min_inliers)

    results = []
    for i, pl in enumerate(planes):
        n_cam = R_dc @ np.asarray(pl["normal_cam"])
        c_cam = R_dc @ np.asarray(pl["center_cam"])
        n_base = R @ n_cam
        c_base = R @ c_cam + t
        tilt = float(np.degrees(np.arccos(np.clip(abs(n_base[2]), 0.0, 1.0))))
        # Height of plane along base_link z at the robot origin's xy.
        # Plane equation: n_base.(p - c_base) = 0 -> z at x=y=0.
        if abs(n_base[2]) > 1e-6:
            z_at_origin = float(c_base[2]
                                - (n_base[0] * (0 - c_base[0])
                                   + n_base[1] * (0 - c_base[1])) / n_base[2])
        else:
            z_at_origin = None
        pl.update(normal_base=n_base.tolist(), center_base=c_base.tolist(),
                  tilt_deg=tilt, z_at_origin_m=z_at_origin)
        print(f"plane {i}: inliers={pl['n']:6d} rms={pl['rms']*1000:5.2f} mm "
              f"normal_base={np.round(n_base, 3).tolist()} "
              f"center_base={np.round(c_base, 3).tolist()} "
              f"tilt={tilt:6.2f} deg z_at_origin={z_at_origin}")
        results.append(pl)

    horizontal = [p for p in results
                  if p["n"] >= args.min_inliers
                  and p["tilt_deg"] <= args.tilt_warn_deg]
    verdict = "PASS" if horizontal else "FAIL"
    best = min(results, key=lambda p: p["tilt_deg"]) if results else None
    print()
    if best is not None:
        print(f"most horizontal dominant plane: tilt={best['tilt_deg']:.2f} deg "
              f"(limit {args.tilt_warn_deg:.1f} deg)")
    print(f"tilt check: {verdict}"
          + (f" ({len(horizontal)} horizontal plane(s))" if horizontal else
             " — scene planes are tilted in base_link; the base camera has "
             "probably moved since calibration"))

    tf_check = None
    if args.check_tf:
        tf_check = check_tf_live(T)

    payload = {
        "verified_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "extrinsics_file": str(args.extrinsics),
        "calibrated_at": extr.get("calibrated_at"),
        "tilt_limit_deg": args.tilt_warn_deg,
        "depth_color_alignment_applied": bool(
            np.allclose(R_dc, np.eye(3)) is False),
        "verdict": verdict,
        "planes": results,
        "tf_check": tf_check,
    }
    if not args.no_write:
        OUT_DIR.mkdir(parents=True, exist_ok=True)
        (OUT_DIR / "base_extrinsics_verify.json").write_text(
            json.dumps(payload, indent=2))
        print("saved:", OUT_DIR / "base_extrinsics_verify.json")
        if color is not None:
            cv2.imwrite(str(OUT_DIR / "base_extrinsics_verify_color.png"), color)
        vis = np.clip(depth / 4.0 * 255.0, 0, 255).astype(np.uint8)
        cv2.imwrite(str(OUT_DIR / "base_extrinsics_verify_depth.png"), vis)
    return 0 if verdict == "PASS" else 1


def check_tf_live(T: np.ndarray):
    """Compare live TF world->base_color_optical_frame with JSON (optional)."""
    try:
        import rclpy
        from rclpy.node import Node
        from tf2_ros import Buffer, TransformListener
        import math

        rclpy.init()
        node = Node("verify_tf")
        buf = Buffer()
        TransformListener(buf, node)
        transform = None
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
            try:
                transform = buf.lookup_transform(
                    "world", "base_color_optical_frame", rclpy.time.Time())
                break
            except Exception:
                pass
        node.destroy_node()
        rclpy.shutdown()
        if transform is None:
            print("TF check: world->base_color_optical_frame not found")
            return {"available": False}
        tr = transform.transform.translation
        q = transform.transform.rotation
        t_tf = np.array([tr.x, tr.y, tr.z])
        dt = float(np.linalg.norm(t_tf - T[:3, 3]))
        # quaternion -> rotation matrix
        x, y, z, w = q.x, q.y, q.z, q.w
        R_tf = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        dR = np.trace(R_tf.T @ T[:3, :3])
        dangle = float(np.degrees(np.arccos(np.clip((dR - 1) / 2, -1, 1))))
        print(f"TF world->base_color_optical_frame: "
              f"t={np.round(t_tf, 6).tolist()} diff vs JSON "
              f"{dt*1000:.2f} mm, {dangle:.3f} deg")
        return {"available": True, "translation_m": t_tf.tolist(),
                "translation_diff_mm": dt * 1000.0,
                "rotation_diff_deg": dangle}
    except Exception as exc:  # noqa: BLE001
        print(f"TF check failed: {exc}")
        return {"available": False, "error": str(exc)}


if __name__ == "__main__":
    raise SystemExit(main())
