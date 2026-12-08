"""Unit and frame conversions from what the phone sends to ROS conventions. Pure numpy: tested without ROS.

Frames
------
``<ns>_link`` / ``<ns>_imu``
    The phone's own axes (Apple's device frame): x to the right of the screen, y to the top edge, z out of the
    screen, in portrait.
``<ns>_<camera>_optical``
    ROS optical frame of a camera's upright (portrait) image: x right, y down, z along the view.
``<ns>_odom``
    ARKit's world turned to ROS (REP 103): x forward (where the back camera looked when tracking started), y left,
    z up (against gravity).
"""

from __future__ import annotations

import math

import numpy as np

STANDARD_GRAVITY = 9.80665

# Optical frames in the link (device) frame, as quaternions (x, y, z, w).
#  back cameras look along -z: x_opt = x, y_opt = -y, z_opt = -z  (180 deg about x)
#  front cameras look along +z, and their images are not mirrored: x_opt = -x, y_opt = -y, z_opt = z  (180 deg about z)
BACK_OPTICAL = (1.0, 0.0, 0.0, 0.0)
FRONT_OPTICAL = (0.0, 0.0, 1.0, 0.0)


def optical_rotation(camera_id: str) -> tuple[float, float, float, float]:
    return FRONT_OPTICAL if camera_id.startswith('front') else BACK_OPTICAL


# ARKit world (y up, -z where the camera looked at the start, x right) to ROS odom (x forward, y left, z up).
R_ROS_AR = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
# Device axes in ARKit camera coordinates. ARKit's camera frame is the sensor's landscape-right frame (x right,
# y up, z toward the viewer with the phone's top edge on the left), so dev_x = cam_y, dev_y = -cam_x, dev_z = cam_z.
# Columns are the device axes.
R_CAM_DEV = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])


# MARK: quaternions (x, y, z, w)

def q_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def q_conj(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def q_normalize(q):
    n = math.sqrt(sum(c * c for c in q))
    if n == 0 or not math.isfinite(n):
        return (0.0, 0.0, 0.0, 1.0)
    return tuple(c / n for c in q)


def q_rotate(q, v):
    """v rotated by q (q v q*)."""
    x, y, z, _ = q_mul(q_mul(q, (v[0], v[1], v[2], 0.0)), q_conj(q))
    return (x, y, z)


def matrix_to_quaternion(m) -> tuple[float, float, float, float]:
    """Rotation matrix (3x3) to a unit quaternion (x, y, z, w)."""
    m = np.asarray(m, dtype=float)
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, 0.25 * s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = (0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s, (m[2, 1] - m[1, 2]) / s)
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = ((m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s, (m[0, 2] - m[2, 0]) / s)
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s, (m[1, 0] - m[0, 1]) / s)
    q = q_normalize(q)
    return q if q[3] >= 0 else tuple(-c for c in q)


# MARK: IMU

def linear_acceleration(gravity_g, user_g):
    """ROS IMU convention: specific force in m/s^2, +9.81 along the axis that points up when still.

    Apple splits the accelerometer into gravity (unit vector toward the ground, in g) and user acceleration (g);
    the raw reading is their sum and has the opposite sign to the ROS convention.
    """
    return tuple(-(g + u) * STANDARD_GRAVITY for g, u in zip(gravity_g, user_g))


class OrientationResolver:
    """Decides once, from gravity, whether Apple's attitude quaternion turns device vectors into the world frame
    (what ROS wants: sensor frame to the fixed frame, z up) or the other way.

    With the phone flat both readings agree (the rotation is about the vertical), so it waits until the phone is
    tilted by more than ~18 degrees and one reading clearly matches gravity.
    """

    def __init__(self) -> None:
        self.device_to_world: bool | None = None

    def orientation(self, q, gravity_g):
        """The device-to-world quaternion (x, y, z, w), or None until decided."""
        q = q_normalize(q)
        if self.device_to_world is None:
            self._decide(q, gravity_g)
        if self.device_to_world is None:
            return None
        return q if self.device_to_world else q_conj(q)

    def _decide(self, q, g) -> None:
        n = math.sqrt(sum(c * c for c in g))
        if n < 0.5:
            return
        g = tuple(c / n for c in g)
        if abs(g[2]) < 0.95:  # tilted more than ~18 degrees from lying flat
            down = (0.0, 0.0, -1.0)
            a = q_rotate(q, g)
            b = q_rotate(q_conj(q), g)
            err_a = math.dist(a, down)
            err_b = math.dist(b, down)
            if min(err_a, err_b) < 0.15 and abs(err_a - err_b) > 0.3:
                self.device_to_world = err_a < err_b


# MARK: GPS

def velocity_enu(speed_mps, course_deg):
    """East, north velocity from speed and course (degrees clockwise from true north); None if unknown."""
    if speed_mps is None or course_deg is None or speed_mps < 0 or course_deg < 0:
        return None
    c = math.radians(course_deg)
    return (speed_mps * math.sin(c), speed_mps * math.cos(c))


# MARK: cameras

def camera_matrices(k):
    """K (3x3 row-major) and P (3x4) from [fx, fy, cx, cy]."""
    fx, fy, cx, cy = (float(v) for v in k)
    K = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    P = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return K, P


def depth_from_blob(blob: bytes, width: int, height: int) -> np.ndarray:
    """16UC1 millimetres, little-endian, row-major."""
    if len(blob) < width * height * 2:
        raise ValueError(f'depth blob has {len(blob)} bytes, expected {width * height * 2}')
    return np.frombuffer(blob, dtype='<u2', count=width * height).reshape(height, width)


def depth_to_points(depth_mm: np.ndarray, k, stride: int = 1, max_m: float = 10.0) -> np.ndarray:
    """XYZ (N x 3, float32, metres) in the optical frame for every valid `stride`-th pixel."""
    fx, fy, cx, cy = (float(v) for v in k)
    stride = max(int(stride), 1)
    d = depth_mm[::stride, ::stride].astype(np.float32) / 1000.0
    v, u = np.mgrid[0:depth_mm.shape[0]:stride, 0:depth_mm.shape[1]:stride]
    valid = (d > 0) & (d <= max_m)
    z = d[valid]
    x = (u[valid].astype(np.float32) - cx) * z / fx
    y = (v[valid].astype(np.float32) - cy) * z / fy
    return np.stack([x, y, z], axis=1).astype(np.float32)


# MARK: display

def to_rgba(data: bytes, width: int, height: int, step: int, encoding: str) -> bytes:
    """A sensor_msgs/Image as tightly packed RGBA8 for the phone screen."""
    channels = {'rgba8': 4, 'bgra8': 4, 'rgb8': 3, 'bgr8': 3, 'mono8': 1, '8UC1': 1, '8UC3': 3, '8UC4': 4}
    if encoding not in channels:
        raise ValueError(f'unsupported encoding {encoding!r} (use rgb8, bgr8, rgba8, bgra8 or mono8)')
    c = channels[encoding]
    step = step or width * c
    if len(data) < step * height:
        raise ValueError(f'image data has {len(data)} bytes, expected {step * height}')
    rows = np.frombuffer(data, dtype=np.uint8, count=step * height).reshape(height, step)
    px = rows[:, :width * c].reshape(height, width, c)
    if c == 1:
        rgb = np.repeat(px, 3, axis=2)
        a = np.full((height, width, 1), 255, np.uint8)
        return np.concatenate([rgb, a], axis=2).tobytes()
    if encoding in ('bgr8', 'bgra8'):
        px = px[:, :, [2, 1, 0] + ([3] if c == 4 else [])]
    if c == 3:
        px = np.concatenate([px, np.full((height, width, 1), 255, np.uint8)], axis=2)
    return np.ascontiguousarray(px).tobytes()


def to_bgr(data: bytes, width: int, height: int, step: int, encoding: str) -> np.ndarray:
    """A sensor_msgs/Image as an H x W x 3 BGR array (what OpenCV encodes)."""
    rgba = np.frombuffer(to_rgba(data, width, height, step, encoding), dtype=np.uint8).reshape(height, width, 4)
    return np.ascontiguousarray(rgba[:, :, [2, 1, 0]])


def fit_width(width: int, height: int, max_width: int) -> tuple[int, int]:
    """Size scaled down (never up) so the width is at most max_width; even numbers."""
    if max_width <= 0 or width <= max_width:
        return width, height
    return max_width, max(2, round(height * max_width / width / 2) * 2)


# MARK: ARKit

def arkit_pose(m16):
    """The phone (link frame) in ROS odom from ARKit's camera transform (16 floats, column-major).

    Returns (position xyz, quaternion xyzw, rotation matrix).
    """
    T = np.asarray(m16, dtype=float).reshape(4, 4).T  # column-major to row-major
    R = R_ROS_AR @ T[:3, :3] @ R_CAM_DEV
    p = R_ROS_AR @ T[:3, 3]
    return tuple(p), matrix_to_quaternion(R), R


class TwistEstimator:
    """Body-frame linear and angular velocity from successive poses (light smoothing)."""

    def __init__(self, smoothing: float = 0.5) -> None:
        self._a = smoothing
        self._last = None
        self.linear = np.zeros(3)
        self.angular = np.zeros(3)

    def update(self, t: float, p, R):
        p = np.asarray(p, dtype=float)
        if self._last is not None:
            t0, p0, R0 = self._last
            dt = t - t0
            if 1e-4 < dt < 0.5:
                v_body = R.T @ ((p - p0) / dt)
                dR = R0.T @ R
                angle = math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2)))
                if angle < 1e-9:
                    w = np.zeros(3)
                else:
                    axis = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (2 * math.sin(angle))
                    w = axis * angle / dt
                self.linear = self._a * self.linear + (1 - self._a) * v_body
                self.angular = self._a * self.angular + (1 - self._a) * w
            elif dt >= 0.5:
                self.linear = np.zeros(3)
                self.angular = np.zeros(3)
        self._last = (t, p, np.asarray(R, dtype=float))
        return tuple(self.linear), tuple(self.angular)


# MARK: power

POWER_SUPPLY_STATUS = {'charging': 1, 'on battery': 2, 'full': 4}  # sensor_msgs/BatteryState constants
THERMAL_LEVEL = {'nominal': 0, 'fair': 0, 'serious': 1, 'critical': 2}  # diagnostic_msgs OK / WARN / ERROR
