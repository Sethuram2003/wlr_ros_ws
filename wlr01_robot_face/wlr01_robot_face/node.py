"""Robot face on the phone's screen, driven by the phone's IMU. Run it next to phone_bridge.

    ros2 run wlr01_robot_face robot_face
    ros2 run wlr01_robot_face robot_face --ros-args -p namespace:=iphone -p fps:=20 -p width:=540

In the app's Settings switch on IMU and Display, then press Start streaming. Reads /<ns>/imu/data, draws the face
and sends it as JPEG on /<ns>/display/image. Hold the phone still for the first second: that pose is "looking
straight ahead".
"""

from __future__ import annotations

import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu

from .face import Face, Tuning


class RobotFace(Node):
    def __init__(self) -> None:
        super().__init__('robot_face')
        ns = str(self.declare_parameter('namespace', 'iphone').value).strip('/')
        fps = max(float(self.declare_parameter('fps', 20.0).value), 1.0)
        self._width = int(self.declare_parameter('width', 540).value)
        self._height = int(self.declare_parameter('height', 0).value) or round(self._width * 2.167)  # iPhone shape
        self._quality = min(max(int(self.declare_parameter('quality', 80).value), 10), 100)
        sleep_after = float(self.declare_parameter('sleep_after', 30.0).value)

        self._face = Face(Tuning(sleep_after_s=sleep_after))
        self._last_imu = None
        self._out = self.create_publisher(CompressedImage, f'/{ns}/display/image',
                                          QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(Imu, f'/{ns}/imu/data', self._imu, qos_profile_sensor_data)
        self.create_timer(1.0 / fps, self._frame)
        self._shown = None
        self.get_logger().info(f'Face on /{ns}/display/image at {fps:g} fps from /{ns}/imu/data '
                               '(switch on IMU and Display in the app, then Start streaming)')

    def _imu(self, m: Imu) -> None:
        now = time.monotonic()
        a, w = m.linear_acceleration, m.angular_velocity
        self._face.update(now, (a.x, a.y, a.z), (w.x, w.y, w.z))
        self._last_imu = now

    def _frame(self) -> None:
        now = time.monotonic()
        img = self._face.draw(now, self._width, self._height)
        if self._last_imu is None or now - self._last_imu > 2.0:
            cv2.putText(img, 'waiting for IMU', (self._width // 2 - int(self._width * 0.22), int(self._height * 0.9)),
                        cv2.FONT_HERSHEY_SIMPLEX, self._width / 700, (120, 120, 120), 2, cv2.LINE_AA)
            state = 'no IMU'
        else:
            state = self._face.mood
        if state != self._shown:
            self.get_logger().info(f'face: {state}')
            self._shown = state
        ok, jpg = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self._quality])
        if ok:
            msg = CompressedImage(format='jpeg', data=jpg.tobytes())
            msg.header.stamp = self.get_clock().now().to_msg()
            self._out.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotFace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
