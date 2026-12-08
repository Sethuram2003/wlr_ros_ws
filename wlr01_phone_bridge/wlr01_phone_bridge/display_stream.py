"""Streams live video to the phone's screen. Run it next to phone_bridge.

    ros2 run wlr01_phone_bridge display_stream                              # moving test picture
    ros2 run wlr01_phone_bridge display_stream source:=/camera/image_raw    # any Image or CompressedImage topic
    ros2 run wlr01_phone_bridge display_stream source:=0                    # webcam 0 (/dev/video0)
    ros2 run wlr01_phone_bridge display_stream source:=$HOME/clip.mp4       # a video file, looped

Other parameters: namespace (iphone), fps (15), width (640: frames are scaled down to it), quality (80, JPEG).
In the app switch on Display in Settings and press Start streaming. Frames go out as JPEG on
/<namespace>/display/image, at most `fps` per second and always the newest, so the phone never lags behind.
"""

from __future__ import annotations

import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from . import convert
from .cli import shorthand_args

try:
    import cv2
except ImportError:
    cv2 = None

PARAMETERS = ('namespace', 'source', 'fps', 'width', 'quality')


class DisplayStream(Node):
    def __init__(self) -> None:
        super().__init__('display_stream')
        any_type = ParameterDescriptor(dynamic_typing=True)  # source:=0 arrives as an integer
        ns = str(self.declare_parameter('namespace', 'iphone').value).strip('/')
        self._source = str(self.declare_parameter('source', 'pattern', any_type).value).strip()
        self._fps = max(float(self.declare_parameter('fps', 15.0, any_type).value), 0.5)
        self._width = int(self.declare_parameter('width', 640).value)
        self._quality = min(max(int(self.declare_parameter('quality', 80).value), 10), 100)

        if cv2 is None:
            raise SystemExit('display_stream needs OpenCV: sudo apt install python3-opencv')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self._out = self.create_publisher(CompressedImage, f'/{ns}/display/image', qos)
        self._latest = None  # newest frame not sent yet: BGR array, or JPEG bytes passed through
        self._lock = threading.Lock()
        self._sent = 0
        self._capture = None
        self._t0 = time.monotonic()

        src = os.path.expanduser(self._source)
        if self._source in ('', 'pattern'):
            what = 'a test picture'
            self.create_timer(1.0 / self._fps, self._pattern)
        elif src.isdigit() or os.path.exists(src):
            self._capture = cv2.VideoCapture(int(src) if src.isdigit() else src)
            if not self._capture.isOpened():
                raise SystemExit(f'cannot open {self._source!r} (webcam number or video file)')
            what = f'webcam {src}' if src.isdigit() else f'video {src}'
            self._file = not src.isdigit()
            threading.Thread(target=self._read_capture, daemon=True).start()
        else:
            what = f'topic {self._source}'
            self._subscribed = False
            self._try_subscribe()
            self.create_timer(1.0, self._try_subscribe)
        self.create_timer(1.0 / self._fps, self._send)
        self.create_timer(5.0, self._report)
        self.get_logger().info(f'Showing {what} on /{ns}/display/image at up to {self._fps:g} fps, '
                               f'{self._width} px wide')

    # MARK: sources

    def _offer(self, frame) -> None:
        with self._lock:
            self._latest = frame

    def _pattern(self) -> None:
        t = time.monotonic() - self._t0
        w = self._width if self._width > 0 else 640
        h = w * 16 // 9  # the phone's screen is tall
        y, x = np.mgrid[0:h, 0:w].astype(np.float32)
        img = np.empty((h, w, 3), np.uint8)
        img[..., 0] = (127 + 127 * np.sin(x / 40 + t * 2)).astype(np.uint8)
        img[..., 1] = (127 + 127 * np.sin(y / 50 - t * 1.5)).astype(np.uint8)
        img[..., 2] = (127 + 127 * np.sin((x + y) / 70 + t)).astype(np.uint8)
        cx, cy = int(w / 2 + w / 3 * math.cos(t)), int(h / 2 + h / 3 * math.sin(t * 0.7))
        cv2.circle(img, (cx, cy), w // 10, (255, 255, 255), -1)
        cv2.putText(img, time.strftime('%H:%M:%S'), (w // 10, h // 2), cv2.FONT_HERSHEY_SIMPLEX, w / 320,
                    (255, 255, 255), max(2, w // 200), cv2.LINE_AA)
        self._offer(img)

    def _read_capture(self) -> None:
        period = 1.0 / self._fps
        while rclpy.ok():
            ok, frame = self._capture.read()
            if not ok:
                if self._file:  # loop the video
                    self._capture.set(cv2.CAP_PROP_POS_FRAMES, 0)
                    continue
                self.get_logger().warning('webcam gave no picture', throttle_duration_sec=5.0)
                time.sleep(0.5)
                continue
            self._offer(frame)
            if self._file:
                time.sleep(period)  # play a file at the stream rate, not as fast as it decodes

    def _try_subscribe(self) -> None:
        if self._subscribed:
            return
        types = dict(self.get_topic_names_and_types()).get(self._source, [])
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)  # matches camera drivers
        if 'sensor_msgs/msg/CompressedImage' in types:
            self.create_subscription(CompressedImage, self._source, self._on_compressed, qos)
        elif 'sensor_msgs/msg/Image' in types:
            self.create_subscription(Image, self._source, self._on_image, qos)
        else:
            self.get_logger().info(f'waiting for {self._source} (sensor_msgs/Image or CompressedImage)',
                                   throttle_duration_sec=10.0)
            return
        self._subscribed = True

    def _on_image(self, m: Image) -> None:
        try:
            self._offer(convert.to_bgr(bytes(m.data), m.width, m.height, m.step, m.encoding))
        except ValueError as e:
            self.get_logger().warning(str(e), throttle_duration_sec=5.0)

    def _on_compressed(self, m: CompressedImage) -> None:
        self._offer(bytes(m.data))  # decoded only if it has to be scaled down

    # MARK: output

    def _send(self) -> None:
        with self._lock:
            frame, self._latest = self._latest, None
        if frame is None:
            return
        if isinstance(frame, bytes):
            decoded = cv2.imdecode(np.frombuffer(frame, np.uint8), cv2.IMREAD_COLOR)
            if decoded is None:
                return
            if self._width <= 0 or decoded.shape[1] <= self._width:
                self._publish(frame)  # already small enough: pass it through untouched
                return
            frame = decoded
        h, w = frame.shape[:2]
        nw, nh = convert.fit_width(w, h, self._width)
        if (nw, nh) != (w, h):
            frame = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_AREA)
        ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self._quality])
        if ok:
            self._publish(jpg.tobytes())

    def _publish(self, jpeg: bytes) -> None:
        m = CompressedImage(format='jpeg', data=jpeg)
        m.header.stamp = self.get_clock().now().to_msg()
        self._out.publish(m)
        self._sent += 1

    def _report(self) -> None:
        self.get_logger().info(f'{self._sent / 5.0:.1f} fps to the phone')
        self._sent = 0


def main(args=None) -> None:
    rclpy.init(args=shorthand_args(list(sys.argv if args is None else args), PARAMETERS))
    node = None
    try:
        node = DisplayStream()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
