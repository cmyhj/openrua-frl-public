#!/usr/bin/env python3
"""Republish /wrist/image_raw as /wrist/image_raw/compressed JPEG.

The wrist v4l2 camera publishes 640x480 rgb8 raw images.  Large UDP image
messages are dropped inside the OpenRUA sandbox; a small JPEG compressed topic
is much more reliable for `scripts/nero_record.py` while keeping the original
header timestamp and frame_id.

Started automatically by `driver/stereo.launch.py`; can also be run manually:
    source /opt/ros/jazzy/setup.bash
    python3 scripts/nero_wrist_relay.py
"""

from __future__ import annotations

import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

# Reliable delivery matters across the OpenRUA sandbox boundary: large UDP
# datagrams are occasionally dropped there, and only RELIABLE recovers them.
CAMERA_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


class WristCompressedRelay(Node):
    def __init__(
        self,
        max_fps: float = 30.0,
        quality: int = 75,
        width: int = 448,
    ) -> None:
        super().__init__("nero_wrist_compressed")
        self._period = 1.0 / max(1.0, float(max_fps))
        self._quality = int(quality)
        self._width = int(width)
        self._last = 0.0
        self._published = 0
        self._pub = self.create_publisher(
            CompressedImage, "/wrist/image_raw/compressed", CAMERA_QOS
        )
        self.create_subscription(
            Image, "/wrist/image_raw", self._on_image, CAMERA_QOS
        )

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last < self._period:
            return
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        try:
            frame = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(
                msg.height, msg.step
            )[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            image = frame[:, :, ::-1].copy() if msg.encoding == "rgb8" else frame.copy()
            if self._width > 0 and msg.width > self._width:
                height = int(round(msg.height * self._width / msg.width))
                image = cv2.resize(
                    image, (self._width, height), interpolation=cv2.INTER_AREA
                )
            ok, buf = cv2.imencode(
                ".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), self._quality]
            )
            if not ok:
                return
            out = CompressedImage()
            out.header = msg.header
            out.format = "jpeg"
            out.data = buf.tobytes()
            self._pub.publish(out)
            self._last = now
            self._published += 1
            if self._published == 1 or self._published % 100 == 0:
                self.get_logger().info(f"wrist compressed frames: {self._published}")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"wrist relay error: {exc}")


def main() -> None:
    rclpy.init(args=[])
    node = WristCompressedRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
