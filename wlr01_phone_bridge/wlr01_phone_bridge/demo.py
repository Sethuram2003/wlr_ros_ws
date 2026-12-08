"""Tries the phone's outputs and watches its sensors: run next to phone_bridge.

    ros2 run wlr01_phone_bridge phone_demo [--ros-args -p namespace:=iphone]

Switch on Display, Speaker, Haptics and Flashlight in the app (and IMU to see its rate). Every few seconds the
phone shows text or a moving colour picture, taps, and flashes its light; once it says hello.
"""

import array
import math
import socket
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Float32, String

from wlr01_phone_msgs.msg import Haptic


class PhoneDemo(Node):
    def __init__(self) -> None:
        super().__init__('phone_demo')
        ns = self.declare_parameter('namespace', 'iphone').value.strip('/')
        self._text = self.create_publisher(String, f'/{ns}/display/text', 10)
        self._image = self.create_publisher(Image, f'/{ns}/display/image_raw', 2)
        self._say = self.create_publisher(String, f'/{ns}/tts/say', 10)
        self._haptic = self.create_publisher(Haptic, f'/{ns}/haptics/play', 10)
        self._torch = self.create_publisher(Float32, f'/{ns}/torch/level', 10)
        self._imu_count = 0
        self.create_subscription(Imu, f'/{ns}/imu/data', self._imu, 10)
        self._step = 0
        self._said = False
        self._torch_off_at = None
        self.create_timer(3.0, self._tick)
        self.create_timer(0.05, self._torch_off)
        self.create_timer(5.0, self._report)
        self.get_logger().info(f'Driving /{ns}: display, speaker, haptics, flashlight')

    def _imu(self, _msg) -> None:
        self._imu_count += 1

    def _report(self) -> None:
        self.get_logger().info(f'/imu/data: {self._imu_count / 5.0:.1f} Hz')
        self._imu_count = 0

    def _tick(self) -> None:
        self._step += 1
        if not self._said and self._say.get_subscription_count() > 0:
            self._say.publish(String(data='Hello, I am connected to ROS 2.'))
            self._said = True
        if self._step % 2:
            self._text.publish(String(data=f'Hello from {socket.gethostname()}\nstep {self._step}'))
        else:
            self._image.publish(self._picture())
        self._haptic.publish(Haptic(kind='transient', intensity=0.8, sharpness=0.6))
        self._torch.publish(Float32(data=0.3))
        self._torch_off_at = time.monotonic() + 0.3

    def _torch_off(self) -> None:
        if self._torch_off_at is not None and time.monotonic() >= self._torch_off_at:
            self._torch.publish(Float32(data=0.0))
            self._torch_off_at = None

    def _picture(self) -> Image:
        h, w = 480, 360
        y, x = np.mgrid[0:h, 0:w].astype(np.float32)
        phase = self._step * 0.7
        rgb = np.stack([
            127 + 127 * np.sin(x / 40 + phase),
            127 + 127 * np.sin(y / 50 + phase * 1.3),
            127 + 127 * np.sin((x + y) / 60 + phase * 0.6),
        ], axis=2).astype(np.uint8)
        cy, cx, r = h / 2, w / 2 + 100 * math.sin(phase), 50
        rgb[(y - cy) ** 2 + (x - cx) ** 2 < r * r] = 255
        m = Image(height=h, width=w, encoding='rgb8', step=w * 3)
        m.header.stamp = self.get_clock().now().to_msg()
        data = array.array('B')
        data.frombytes(rgb.tobytes())
        m.data = data
        return m


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PhoneDemo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
