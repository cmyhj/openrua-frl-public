#!/usr/bin/env python3
"""Record one OpenRUA task trajectory in the teleop `nero-joint-raw/1` format.

The reference teleop recorder samples the NERO SDK probe directly. Inside a
running OpenRUA session the probe and cameras are
owned by the ROS 2 graph, so this recorder reads the same information from ROS
topics instead:

* base RGB  : /base/color/image_raw/compressed (fallback raw image)
* wrist RGB : /wrist/image_raw/compressed (fallback /wrist/image_raw)
* state     : /joint_states (7 joints in rad + gripper width in m)
* action    : /nero_record/target (JointState published by scripts/nero_practice.py
              before each trajectory/gripper command; fallback measured state)

Images are fitted to 224x224 letterbox JPEGs (same as teleop's `fit=letterbox`,
`image_size=224`) and written as:

    <out_root>/<batch>/meta.json                    {"format": "nero-joint-raw/1"}
    <out_root>/<batch>/episodes/episode_000000/
        meta.json
        frames.jsonl
        images/base/000000.jpg
        images/wrist/000000.jpg

Unlike the teleop recorder, `action_source` is honestly marked
`"ros_joint_target"` (not `sdk_commit`) because OpenRUA sends joint targets via
the ROS FollowJointTrajectory action rather than the SDK probe's commit path.
All other layout/field names follow `vla_dataset/nero_raw.py`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sys
import threading
import time
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image, JointState
except Exception as exc:  # pragma: no cover - import error is shown to the user
    rclpy = None
    _IMPORT_ERROR = exc
else:
    _IMPORT_ERROR = None

# Image topics are published RELIABLE (base compressed, v4l2 raw, wrist relay).
# Matching RELIABLE lets DDS recover occasional UDP drops across the OpenRUA
# sandbox boundary instead of silently losing frames.
CAMERA_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


FORMAT = "nero-joint-raw/1"
CAMERA_ROLES = ("base", "wrist")
DEFAULT_OUT = "observations/records"
DEFAULT_FPS = 10.0
DEFAULT_IMAGE_SIZE = 224
DEFAULT_FIT = "letterbox"
DEFAULT_SOURCE = (640, 480)
DEFAULT_MAX_CAMERA_SKEW_MS = 100.0
DEFAULT_MAX_ALIGNMENT_MS = 200.0
DEFAULT_MAX_FEEDBACK_AGE_MS = 250.0
DEFAULT_MIN_FRAMES = 10
TARGET_TOPIC = "/nero_record/target"
BASE_TOPICS = ("/base/color/image_raw/compressed", "/base/color/image_raw")
WRIST_TOPICS = ("/wrist/image_raw/compressed", "/wrist/image_raw")


# ---------------------------------------------------------------------------
# teleop-compatible dataset writer (mirrors vla_dataset/nero_raw.py)
# ---------------------------------------------------------------------------

def create_json(path: Path, value: dict) -> None:
    from tempfile import NamedTemporaryFile

    with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent) as handle:
        json.dump(value, handle, indent=2, ensure_ascii=False, allow_nan=False)
        handle.write("\n")
        handle.flush()
        os.fsync(handle.fileno())
        os.link(handle.name, path)


def next_index(root: Path) -> int:
    episodes = root / "episodes"
    if not episodes.is_dir():
        return 0
    indices = []
    for path in episodes.iterdir():
        if path.is_dir() and path.name.startswith("episode_"):
            try:
                indices.append(int(path.name.removeprefix("episode_")))
            except ValueError:
                continue
    return max(indices, default=-1) + 1


@dataclass
class TimedImage:
    jpeg: bytes
    sequence: int
    written_at_ns: int
    monotonic_ns: int


class JointEpisodeWriter:
    def __init__(self, root: Path, index: int, metadata: dict) -> None:
        root.mkdir(parents=True, exist_ok=True)
        try:
            create_json(root / "meta.json", {"format": FORMAT})
        except FileExistsError:
            if json.loads((root / "meta.json").read_text()).get("format") != FORMAT:
                raise ValueError(f"批次已包含其他格式，需使用新批次: {root}") from None
        self.directory = root / "episodes" / f"episode_{index:06d}"
        self.directory.mkdir(parents=True, exist_ok=False)
        for role in CAMERA_ROLES:
            (self.directory / "images" / role).mkdir(parents=True)
        self._frames = (self.directory / "frames.jsonl").open("x", encoding="utf-8")
        self._metadata = metadata
        self.count = 0

    def append(self, row: dict, images: dict) -> None:
        row["index"] = self.count
        row["images"] = {}
        for role in CAMERA_ROLES:
            image = images[role]
            rel = Path("images") / role / f"{self.count:06d}.jpg"
            with (self.directory / rel).open("xb") as handle:
                handle.write(image.jpeg)
            row["images"][role] = {
                "path": rel.as_posix(),
                "sequence": image.sequence,
                "written_at_ns": image.written_at_ns,
                "monotonic_ns": image.monotonic_ns,
            }
        self._frames.write(json.dumps(row, allow_nan=False) + "\n")
        self._frames.flush()
        self.count += 1

    def finish(self, *, complete: bool, dropped: dict, ticks: int, error: str = "") -> None:
        if self._frames.closed:
            return
        with self._frames:
            self._frames.flush()
            os.fsync(self._frames.fileno())
        create_json(self.directory / "meta.json", {
            **self._metadata, "format": FORMAT, "complete": complete,
            "frames": self.count, "ticks": ticks, "dropped": dropped,
            "error": error or None, "success": None,
        })

    def abort(self) -> None:
        if not self._frames.closed:
            self._frames.close()


# ---------------------------------------------------------------------------
# image preprocessing (the same letterbox policy as the reference recorder)
# ---------------------------------------------------------------------------

def _even(value: float) -> int:
    rounded = int(round(value))
    if rounded % 2:
        rounded += 1
    return max(2, rounded)


def fit_image(img: np.ndarray, size: int = DEFAULT_IMAGE_SIZE,
              fit: str = DEFAULT_FIT) -> np.ndarray:
    """Fit a BGR frame to size x size using the teleop convention."""
    h, w = img.shape[:2]
    if fit == "squash":
        return cv2.resize(img, (size, size), interpolation=cv2.INTER_AREA)
    if fit == "crop":
        side = min(w, h)
        side -= side % 2
        x0 = (w - side) // 2
        y0 = (h - side) // 2
        return cv2.resize(img[y0:y0 + side, x0:x0 + side], (size, size),
                          interpolation=cv2.INTER_AREA)
    # letterbox: aspect-preserving resize + zero padding (RGB 0)
    ratio = max(w / size, h / size)
    content_w = min(size, _even(w / ratio))
    content_h = min(size, _even(h / ratio))
    resized = cv2.resize(img, (content_w, content_h), interpolation=cv2.INTER_AREA)
    canvas = np.zeros((size, size, 3), dtype=np.uint8)
    x0 = (size - content_w) // 2
    y0 = (size - content_h) // 2
    canvas[y0:y0 + content_h, x0:x0 + content_w] = resized
    return canvas


def _decode_message_to_bgr(kind: str, msg: Any) -> np.ndarray | None:
    """Decode a ROS Image/CompressedImage message into an OpenCV BGR array."""
    if kind == "compressed":
        data = np.frombuffer(bytes(msg.data), dtype=np.uint8)
        if data.size == 0:
            return None
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    if msg.encoding not in ("rgb8", "bgr8"):
        return None
    channels = 3
    arr = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if arr.size < msg.height * msg.step:
        return None
    arr = arr.reshape(msg.height, msg.step)[:, :msg.width * channels]
    arr = arr.reshape(msg.height, msg.width, channels)
    if msg.encoding == "rgb8":
        return arr[:, :, ::-1].copy()
    return arr.copy()


def _encode_jpeg(image: np.ndarray, quality: int = 85) -> bytes:
    ok, buf = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ValueError("JPEG encode failed")
    return buf.tobytes()


# ---------------------------------------------------------------------------
# recorder
# ---------------------------------------------------------------------------

class Recorder:
    """Subscribe to live ROS topics and write one `nero-joint-raw/1` episode."""

    def __init__(self, *, task: str = "", out_root: str | Path = DEFAULT_OUT,
                 batch: str | None = None, fps: float = DEFAULT_FPS,
                 image_size: int = DEFAULT_IMAGE_SIZE, fit: str = DEFAULT_FIT,
                 source: tuple[int, int] = DEFAULT_SOURCE,
                 max_camera_skew_ms: float = DEFAULT_MAX_CAMERA_SKEW_MS,
                 max_alignment_ms: float = DEFAULT_MAX_ALIGNMENT_MS,
                 max_feedback_age_ms: float = DEFAULT_MAX_FEEDBACK_AGE_MS,
                 min_frames: int = DEFAULT_MIN_FRAMES,
                 jpeg_quality: int = 85) -> None:
        if _IMPORT_ERROR is not None:
            raise RuntimeError(f"ROS 2 Python unavailable: {_IMPORT_ERROR}")
        if not str(task).strip():
            raise ValueError("task text 不能为空")
        self.task = str(task).strip()
        self.out_root = Path(out_root).expanduser()
        self._requested_batch = batch
        self.batch = ""
        self.fps = float(fps)
        self.image_size = int(image_size)
        self.fit = str(fit)
        self.source = tuple(int(v) for v in source)
        self.max_camera_skew_ms = float(max_camera_skew_ms)
        self.max_alignment_ms = float(max_alignment_ms)
        self.max_feedback_age_ms = float(max_feedback_age_ms)
        self.min_frames = int(min_frames)
        self.jpeg_quality = int(jpeg_quality)

        self.writer: JointEpisodeWriter | None = None
        self.episode_dir: Path | None = None
        self.metadata: dict = {}
        self.batch_dir: Path | None = None

        self._lock = threading.Lock()
        self._latest: dict = {
            "base": None, "wrist": None, "joints": None, "target": None,
        }
        self._seq = {"base": 0, "wrist": 0}
        self._stop = threading.Event()
        self._spin_stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._spin_thread: threading.Thread | None = None
        self._node = None
        self._executor = None
        self._own_context = False
        self._started = False
        self._stopped = False
        self._frame_counter = 0
        self._result: dict = {}
        self._source_topics: dict[str, str] = {}

    # -- setup -----------------------------------------------------------

    def _spin(self) -> None:
        while not self._spin_stop.is_set() and rclpy.ok():
            try:
                self._executor.spin_once(timeout_sec=0.02)
            except Exception:
                time.sleep(0.02)

    def _discover_topics(self, candidates: tuple[str, ...], timeout: float = 1.5) -> list[str]:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            try:
                published = {name for name, _ in self._node.get_topic_names_and_types()}
            except Exception:
                published = set()
            found = [t for t in candidates if t in published]
            if found:
                return found
            self._stop.wait(0.05)
        return []

    def _on_compressed(self, role: str):
        def callback(msg: CompressedImage) -> None:
            mono_ns = time.monotonic_ns()
            wall_ns = time.time_ns()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            with self._lock:
                if msg is self._latest[role] and self._latest[role] is not None:
                    return
                self._seq[role] += 1
                self._latest[role] = {
                    "kind": "compressed", "msg": msg, "data": bytes(msg.data),
                    "sequence": self._seq[role], "wall_ns": wall_ns,
                    "mono_ns": mono_ns, "stamp": stamp,
                }
        return callback

    def _on_raw(self, role: str):
        def callback(msg: Image) -> None:
            mono_ns = time.monotonic_ns()
            wall_ns = time.time_ns()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            with self._lock:
                self._seq[role] += 1
                self._latest[role] = {
                    "kind": "raw", "msg": msg, "sequence": self._seq[role],
                    "wall_ns": wall_ns, "mono_ns": mono_ns, "stamp": stamp,
                }
        return callback

    def _on_joints(self, msg: JointState) -> None:
        mono_ns = time.monotonic_ns()
        pos = list(msg.position)
        name = list(msg.name)
        if len(name) >= 8 and all(f"joint{i}" in name for i in range(1, 8)) and "gripper" in name:
            order = [name.index(f"joint{i}") for i in range(1, 8)]
            joints = [float(pos[i]) for i in order]
            width_m = float(pos[name.index("gripper")])
            if all(math.isfinite(v) for v in joints) and math.isfinite(width_m):
                with self._lock:
                    self._latest["joints"] = {
                        "joints_rad": joints,
                        "gripper_m": width_m,
                        "mono_ns": mono_ns,
                        "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                        "frame_id": msg.header.frame_id,
                    }

    def _on_target(self, msg: JointState) -> None:
        mono_ns = time.monotonic_ns()
        pos = list(msg.position)
        name = list(msg.name)
        if len(name) >= 8 and all(f"joint{i}" in name for i in range(1, 8)) and "gripper" in name:
            order = [name.index(f"joint{i}") for i in range(1, 8)]
            joints = [float(pos[i]) for i in order]
            width_m = float(pos[name.index("gripper")])
            if all(math.isfinite(v) for v in joints) and math.isfinite(width_m):
                with self._lock:
                    self._latest["target"] = {
                        "joints_rad": joints,
                        "gripper_m": width_m,
                        "mono_ns": mono_ns,
                        "stamp": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                    }

    # -- lifecycle -------------------------------------------------------

    def start(self) -> Path:
        if self._started:
            raise RuntimeError("recorder already started")
        self._started = True

        if not rclpy.ok():
            rclpy.init(args=[])
            self._own_context = True
        self._node = rclpy.create_node("nero_recorder")
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._spin_thread = threading.Thread(target=self._spin, daemon=True,
                                             name="nero-record-spin")
        self._spin_thread.start()

        base_found = self._discover_topics(BASE_TOPICS)
        base_topic = base_found[0] if base_found else BASE_TOPICS[0]
        wrist_found = self._discover_topics(WRIST_TOPICS)
        wrist_topic = wrist_found[0] if wrist_found else WRIST_TOPICS[-1]
        self._source_topics = {"base": base_topic, "wrist": wrist_topic}

        for role, topic in self._source_topics.items():
            if topic.endswith("/compressed"):
                self._node.create_subscription(
                    CompressedImage, topic, self._on_compressed(role),
                    CAMERA_QOS)
            else:
                self._node.create_subscription(
                    Image, topic, self._on_raw(role),
                    CAMERA_QOS)
        self._node.create_subscription(
            JointState, "/joint_states", self._on_joints,
            rclpy.qos.qos_profile_sensor_data)
        self._node.create_subscription(
            JointState, TARGET_TOPIC, self._on_target, 50)

        # Wait until DDS discovery + reliable delivery actually give us images
        # and joint state; otherwise the first ~1s of the episode is empty.
        ready_deadline = time.monotonic() + 3.0
        while not self._stop.is_set() and time.monotonic() < ready_deadline:
            with self._lock:
                ready = all(self._latest[k] is not None
                            for k in ("base", "wrist", "joints"))
            if ready:
                break
            self._stop.wait(0.02)

        batch = self._requested_batch or time.strftime("%Y%m%d-%H%M%S")
        root = self.out_root / batch
        suffix = 1
        while root.exists():
            root = self.out_root / f"{batch}-{suffix}"
            suffix += 1
        self.batch = root.name
        self.batch_dir = root
        index = next_index(root)
        self.metadata = {
            "task": self.task,
            "arm": "nero",
            "index": index,
            "fps_target": self.fps,
            "camera_devices": {
                "base": self._source_topics["base"],
                "wrist": self._source_topics["wrist"],
            },
            "image_fit": self.fit,
            "image_size": self.image_size,
            "camera_time_source": "ROS Image header stamp; host receive monotonic clock",
            "feedback_time_source": "ROS /joint_states header stamp; host receive monotonic clock",
            "host_clock_anchor": {
                "monotonic_ns": time.monotonic_ns(),
                "wall_ns": time.time_ns(),
            },
            "action_source": "ros_joint_target",
            "target_topic": TARGET_TOPIC,
            "recorder": "scripts/nero_record.py",
            "calibration": {"closed_um": None, "open_um": None, "reference": ""},
            "max_camera_skew_ms": self.max_camera_skew_ms,
            "max_alignment_ms": self.max_alignment_ms,
            "max_feedback_age_ms": self.max_feedback_age_ms,
        }
        self.writer = JointEpisodeWriter(root, index, self.metadata)
        self.episode_dir = self.writer.directory
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True,
                                        name="nero-record-loop")
        self._thread.start()
        print(f"RECORDING {self.batch_dir} episode={index} task={self.task!r}",
              flush=True)
        return self.batch_dir

    def _loop(self) -> None:
        dropped: Counter[str] = Counter()
        started = time.monotonic()
        period = 1.0 / self.fps
        tick = 0
        previous_seq = {role: -1 for role in CAMERA_ROLES}
        previous_commit = 0
        error = ""
        next_time = started
        try:
            while not self._stop.is_set():
                now = time.monotonic()
                if next_time > now and self._stop.wait(next_time - now):
                    break
                deadline = time.monotonic() + self.max_alignment_ms / 1000.0
                base = wrist = joint = target = None
                failure = "image"
                # Wait (within this tick) for fresh, time-aligned images and a
                # joint state at/after the newest image.  This avoids halving
                # the rate when both cameras run just above the target FPS.
                while not self._stop.is_set():
                    with self._lock:
                        snap = {key: (dict(value) if isinstance(value, dict) else value)
                                for key, value in self._latest.items()}
                    base = snap["base"]
                    wrist = snap["wrist"]
                    if not base or not wrist:
                        failure = "image"
                    elif (base["sequence"] <= previous_seq["base"]
                          or wrist["sequence"] <= previous_seq["wrist"]):
                        failure = "image"
                    else:
                        stamps = [base["stamp"], wrist["stamp"]]
                        if both_stamps_valid(stamps):
                            skew_ns = abs(stamps[0] - stamps[1]) * 1e9
                        else:
                            skew_ns = abs(base["mono_ns"] - wrist["mono_ns"])
                        oldest = min(base["mono_ns"], wrist["mono_ns"])
                        newest = max(base["mono_ns"], wrist["mono_ns"])
                        now_ns = time.monotonic_ns()
                        if skew_ns > self.max_camera_skew_ms * 1e6:
                            failure = "image"
                        elif now_ns - oldest > self.max_alignment_ms * 1e6:
                            failure = "image"
                        else:
                            cur = snap["joints"]
                            joint_deadline = newest + int(
                                self.max_alignment_ms * 1e6)
                            while ((cur is None or cur["mono_ns"] < newest)
                                   and not self._stop.is_set()):
                                if time.monotonic_ns() > joint_deadline:
                                    cur = None
                                    break
                                self._stop.wait(0.002)
                                with self._lock:
                                    raw_joint = self._latest["joints"]
                                    if raw_joint is not None:
                                        cur = dict(raw_joint)
                            now_ns = time.monotonic_ns()
                            if (cur is None or
                                    now_ns - cur["mono_ns"]
                                    > self.max_feedback_age_ms * 1e6):
                                failure = "alignment"
                            else:
                                joint = cur
                                break
                    if time.monotonic() >= deadline:
                        break
                    self._stop.wait(0.004)
                if self._stop.is_set():
                    break
                if joint is None:
                    dropped[failure] += 1
                    tick += 1
                    next_time = max(next_time + period,
                                    time.monotonic() + period)
                    continue
                try:
                    with self._lock:
                        raw_target = self._latest["target"]
                        if raw_target is not None:
                            target = dict(raw_target)
                    if target is None:
                        target = {
                            "joints_rad": joint["joints_rad"],
                            "gripper_m": joint["gripper_m"],
                            "mono_ns": joint["mono_ns"],
                        }
                    base_img = decode(role="base", info=base)
                    wrist_img = decode(role="wrist", info=wrist)
                    if base_img is None or wrist_img is None:
                        dropped["image"] += 1
                        tick += 1
                        next_time = max(next_time + period,
                                        time.monotonic() + period)
                        continue
                    base_fit = fit_image(base_img, self.image_size, self.fit)
                    wrist_fit = fit_image(wrist_img, self.image_size, self.fit)
                    base_jpeg = _encode_jpeg(base_fit, self.jpeg_quality)
                    wrist_jpeg = _encode_jpeg(wrist_fit, self.jpeg_quality)
                    commit_ns = time.monotonic_ns()
                    if commit_ns <= previous_commit:
                        commit_ns = previous_commit + 1
                    row = {
                        "feedback_ns": int(joint["mono_ns"]),
                        "commit_ns": int(commit_ns),
                        "probe_received_ns": int(commit_ns + 1),
                        "probe_frame": self._frame_counter,
                        "joint_received_ns": [int(joint["mono_ns"])] * 7,
                        "gripper_received_ns": int(joint["mono_ns"]),
                        "goal_received_ns": int(target.get("mono_ns", joint["mono_ns"])),
                        "joints_rad": [float(v) for v in joint["joints_rad"]],
                        "gripper_measured_um": int(round(joint["gripper_m"] * 1e6)),
                        "target_joints_rad": [float(v) for v in target["joints_rad"]],
                        "gripper_target_um": int(round(target["gripper_m"] * 1e6)),
                        "tick": tick,
                    }
                    images = {
                        "base": TimedImage(base_jpeg, base["sequence"],
                                           base["wall_ns"], base["mono_ns"]),
                        "wrist": TimedImage(wrist_jpeg, wrist["sequence"],
                                            wrist["wall_ns"], wrist["mono_ns"]),
                    }
                    self.writer.append(row, images)
                    self._frame_counter += 1
                    previous_seq = {
                        "base": base["sequence"], "wrist": wrist["sequence"],
                    }
                    previous_commit = commit_ns
                    tick += 1
                    next_time = next_time + period
                    if next_time < time.monotonic():
                        next_time = time.monotonic() + period
                except Exception as exc:  # noqa: BLE001
                    error = f"{type(exc).__name__}: {exc}"
                    dropped["error"] += 1
                    tick += 1
                    next_time = max(next_time + period,
                                    time.monotonic() + period)
        except Exception as exc:  # noqa: BLE001
            error = f"{type(exc).__name__}: {exc}"
        finally:
            self._dropped = dropped
            self._ticks = tick
            self._error = error
            self._elapsed = time.monotonic() - started

    def stop(self, *, complete: bool = True, error: str = "") -> Path | None:
        if not self._started:
            return None
        if self._stopped:
            return self.episode_dir
        self._stopped = True
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        self._spin_stop.set()
        if self._spin_thread is not None:
            self._spin_thread.join(timeout=3.0)
        if self._node is not None:
            try:
                self._executor.remove_node(self._node)
            except Exception:
                pass
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self._own_context and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
        error = error or getattr(self, "_error", "")
        if complete and self.writer is not None and self.writer.count < self.min_frames:
            complete = False
            if not error:
                error = f"only {self.writer.count} frames < min_frames={self.min_frames}"
        dropped = dict(getattr(self, "_dropped", {}))
        ticks = int(getattr(self, "_ticks", 0))
        if self.writer is not None:
            try:
                self.writer.finish(complete=bool(complete), dropped=dropped,
                                   ticks=ticks, error=error)
            except Exception as exc:  # noqa: BLE001
                print(f"nero_record: finalize failed: {exc}", file=sys.stderr, flush=True)
        frames = self.writer.count if self.writer is not None else 0
        elapsed = float(getattr(self, "_elapsed", 0.0))
        result = {
            "episode": str(self.episode_dir),
            "batch_dir": str(self.batch_dir),
            "frames": frames,
            "ticks": ticks,
            "dropped": dropped,
            "elapsed_s": round(elapsed, 3),
            "fps_actual": round(frames / elapsed, 2) if elapsed > 0.5 else 0.0,
            "complete": bool(complete),
            "error": error or None,
            "task": self.task,
            "finished_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        }
        self._result = result
        try:
            log_path = self.out_root / "recordings.jsonl"
            log_path.parent.mkdir(parents=True, exist_ok=True)
            with log_path.open("a", encoding="utf-8") as handle:
                handle.write(json.dumps(result, ensure_ascii=False) + "\n")
        except OSError:
            pass
        status = "RECORDED" if complete else "RECORD_INCOMPLETE"
        print(f"{status} {self.episode_dir} frames={frames} ticks={ticks} "
              f"elapsed={elapsed:.1f}s fps={result['fps_actual']} dropped={dropped} "
              f"error={error or ''}", flush=True)
        return self.episode_dir


def both_stamps_valid(stamps: list[float]) -> bool:
    return all(isinstance(s, (int, float)) and math.isfinite(s) and s > 0 for s in stamps)


def decode(*, role: str, info: dict) -> np.ndarray | None:
    if info["kind"] == "compressed":
        data = np.frombuffer(info["data"], dtype=np.uint8)
        if data.size == 0:
            return None
        return cv2.imdecode(data, cv2.IMREAD_COLOR)
    return _decode_message_to_bgr("raw", info["msg"])


# ---------------------------------------------------------------------------
# convenience module-level API + CLI
# ---------------------------------------------------------------------------

def record_drill_episode(task: str = "", **kwargs) -> Recorder:
    """Create a Recorder; caller must call start()/stop()."""
    return Recorder(task=task, **kwargs)


def _main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--task", default="",
                        help="task prompt saved into the episode metadata")
    parser.add_argument("--out", default=DEFAULT_OUT,
                        help="dataset root (default: observations/records)")
    parser.add_argument("--batch", default=None, help="batch name (default: UTC timestamp)")
    parser.add_argument("--fps", type=float, default=DEFAULT_FPS)
    parser.add_argument("--image-size", type=int, default=DEFAULT_IMAGE_SIZE)
    parser.add_argument("--fit", default=DEFAULT_FIT,
                        choices=("letterbox", "crop", "squash"))
    parser.add_argument("--max-skew-ms", type=float, default=DEFAULT_MAX_CAMERA_SKEW_MS)
    parser.add_argument("--max-alignment-ms", type=float, default=DEFAULT_MAX_ALIGNMENT_MS)
    parser.add_argument("--min-frames", type=int, default=DEFAULT_MIN_FRAMES)
    parser.add_argument("--duration", type=float, default=None,
                        help="record for this many seconds then stop (default: until Ctrl-C)")
    args = parser.parse_args(argv)
    if not args.task:
        parser.error("--task is required")
    rec = Recorder(task=args.task, out_root=args.out, batch=args.batch,
                   fps=args.fps, image_size=args.image_size, fit=args.fit,
                   max_camera_skew_ms=args.max_skew_ms,
                   max_alignment_ms=args.max_alignment_ms,
                   min_frames=args.min_frames)
    rec.start()
    try:
        if args.duration is not None:
            end = time.monotonic() + max(0.0, args.duration)
            while time.monotonic() < end and rclpy.ok():
                time.sleep(0.05)
        else:
            while rclpy.ok():
                time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        rec.stop(complete=True)
    return 0


if __name__ == "__main__":
    sys.exit(_main())
