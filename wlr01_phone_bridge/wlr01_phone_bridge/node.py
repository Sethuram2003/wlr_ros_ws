"""ROS 2 node: connects to the WLR-01 app on an iPhone (Wi-Fi or USB) and publishes what the app shares.

    ros2 run wlr01_phone_bridge phone_bridge                                  # find the phone (USB, then Wi-Fi)
    ros2 run wlr01_phone_bridge phone_bridge --ros-args -p host:=192.168.1.23 # Wi-Fi, by address
    ros2 run wlr01_phone_bridge phone_bridge --ros-args -p transport:=usb     # USB cable only

The short form `phone_bridge host:=192.168.1.23` (or `-p host:=...` without --ros-args) works too.

Topics are /<namespace>/... with the namespace set in the app (or the `namespace` parameter). What the app has
switched on is published; outputs switched on in the app (display, speaker, haptics, flashlight) are subscribed.
"""

from __future__ import annotations

import array
import math
import socket
import threading
import time

import rclpy
import rclpy.executors

try:  # optional: raw display images are sent as JPEG when OpenCV is there (10-20x less data)
    import cv2
except ImportError:
    cv2 = None
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import (BatteryState, CameraInfo, CompressedImage, FluidPressure, Image, Imu, MagneticField,
                             NavSatFix, NavSatStatus, PointCloud2, PointField)
from std_msgs.msg import Bool, Empty, Float32, Float64, Header, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from wlr01_phone_msgs.msg import AudioChunk, Haptic, Touch, TouchPoint

from . import convert, discovery, usbmux
from .cli import shorthand_args
from .protocol import DEFAULT_PORT, PROTOCOL_VERSION, ClockSync, FrameReader, ProtocolError, encode

CAMERA_IDS = ('back_wide', 'back_ultra', 'back_tele', 'front', 'back_lidar', 'front_truedepth', 'arkit')


class ConnectError(Exception):
    pass


def _time(t: float) -> Time:
    sec = math.floor(t)
    return Time(sec=int(sec), nanosec=min(int((t - sec) * 1e9), 999_999_999))


def _u8(blob: bytes) -> array.array:
    """uint8[] message fields take array('B') without checking every byte (bytes would be checked one by one)."""
    a = array.array('B')
    a.frombytes(blob)
    return a


def _num(h: dict, key: str, default: float = math.nan) -> float:
    v = h.get(key)
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else default


class PhoneBridge(Node):
    def __init__(self) -> None:
        super().__init__('phone_bridge')
        self.declare_parameter('transport', 'auto')  # auto | wifi | usb
        self.declare_parameter('host', '')  # phone address for Wi-Fi; empty = find it
        self.declare_parameter('port', DEFAULT_PORT)
        self.declare_parameter('phone', '')  # which phone if several: its namespace (Wi-Fi) or UDID (USB)
        self.declare_parameter('namespace', '')  # empty = the namespace set in the app
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_pointcloud', True)
        self.declare_parameter('pointcloud_stride', 2)
        self.declare_parameter('reconnect_period', 2.0)
        self.declare_parameter('tts_rate', 0.5)
        self.declare_parameter('display_jpeg_quality', 85)  # display/image_raw sent as JPEG (0 = send raw pixels)
        self.declare_parameter('log_period', 10.0)  # seconds between rate summaries (0 = off)

        self._pub_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self._send_lock = threading.Lock()
        self._state_lock = threading.RLock()
        self._sock: socket.socket | None = None
        self._ns: str | None = None
        self._enabled: set[str] = set()
        self._pubs: dict[str, object] = {}
        self._subs: dict[str, object] = {}
        self._time_sync = ClockSync()
        self._orientation = OrientationTracker()
        self._twist = convert.TwistEstimator()
        self._tracking = ''
        self._counts: dict[str, int] = {}
        self._ping_id = 0
        self._last_error = ''
        self._stop = threading.Event()
        self._static_tf = StaticTransformBroadcaster(self)
        self._tf = TransformBroadcaster(self)

        self.create_timer(1.0, self._ping)
        log_period = float(self.get_parameter('log_period').value)
        if log_period > 0:
            self.create_timer(log_period, self._log_rates)
        self._thread = threading.Thread(target=self._run, name='phone-link', daemon=True)
        self._thread.start()

    # MARK: connection (link thread)

    def _run(self) -> None:
        while not self._stop.is_set():
            sock = None
            try:
                sock, how = self._connect()
                self._last_error = ''
                self.get_logger().info(f'Connected to the phone by {how}')
                self._serve(sock)
                self.get_logger().warning('The phone closed the connection (app closed or in the background?)')
            except (OSError, ConnectError, ProtocolError, usbmux.UsbmuxError) as e:
                message = str(e) or type(e).__name__
                if message != self._last_error:  # say each problem once, not on every retry
                    self.get_logger().warning(f'{message}; retrying every '
                                              f'{self.get_parameter("reconnect_period").value:.0f} s')
                    self._last_error = message
            finally:
                with self._send_lock:
                    self._sock = None
                if sock is not None:
                    try:
                        sock.close()
                    except OSError:
                        pass
                self._disconnected()
            self._stop.wait(float(self.get_parameter('reconnect_period').value))

    def _connect(self) -> tuple[socket.socket, str]:
        transport = str(self.get_parameter('transport').value).lower()
        host = str(self.get_parameter('host').value).strip()
        port = int(self.get_parameter('port').value)
        phone = str(self.get_parameter('phone').value).strip()
        if transport not in ('auto', 'wifi', 'usb'):
            raise ConnectError(f'transport must be auto, wifi or usb, not {transport!r}')

        if transport == 'usb' or (transport == 'auto' and not host):
            try:
                devices = usbmux.list_devices()
            except usbmux.UsbmuxError:
                if transport == 'usb':
                    raise
                devices = []
            if phone:
                devices = [d for d in devices if d['serial'].lower().startswith(phone.lower())] or (
                    devices if transport == 'auto' else [])
            if devices:
                d = devices[0]
                return usbmux.connect(d['id'], port), f'USB (iPhone {d["serial"][:8]}…)'
            if transport == 'usb':
                raise ConnectError('No iPhone on USB: plug it in, unlock it, tap Trust (Linux: idevicepair pair)')

        if not host:
            phones = discovery.find_phones()
            if phone:
                phones = [p for p in phones if p['name'] == phone]
            if not phones:
                raise ConnectError('No phone found on the network: open the WLR-01 app on the same Wi-Fi, or give '
                                   'its address: phone_bridge --ros-args -p host:=<ip> (shown in the app). Finding it '
                                   'needs the same Wi-Fi (not a VPN) and python3-zeroconf.')
            host, port = phones[0]['host'], phones[0]['port']
        try:
            sock = socket.create_connection((host, port), timeout=5.0)
        except OSError as e:
            raise ConnectError(f'Cannot reach the phone at {host}:{port} ({e.strerror or e}): is the app open on '
                               'the screen, and is this the address it shows?') from e
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        return sock, f'Wi-Fi ({host}:{port})'

    def _serve(self, sock: socket.socket) -> None:
        sock.settimeout(5.0)  # the phone answers pings every second: silence means the link is gone
        with self._send_lock:
            self._sock = sock
        self._time_sync = ClockSync()
        self._send({'t': 'hello', 'protocol': PROTOCOL_VERSION, 'node': f'{self.get_name()} @ {socket.gethostname()}'})
        self._ping()
        reader = FrameReader()
        while not self._stop.is_set():
            try:
                data = sock.recv(1 << 20)
            except socket.timeout:
                raise ConnectError('The phone stopped answering') from None
            if not data:
                return
            for header, blob in reader.feed(data):
                self._dispatch(header, blob)

    def _send(self, header: dict, blob: bytes = b'') -> bool:
        frame = encode(header, blob)
        with self._send_lock:
            if self._sock is None:
                return False
            try:
                self._sock.sendall(frame)
            except OSError:
                return False
        return True

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _ping(self) -> None:
        self._ping_id += 1
        self._send({'t': 'ping', 'id': self._ping_id, 'host': self._now()})

    def _disconnected(self) -> None:
        with self._state_lock:
            self._set_outputs(set())

    # MARK: messages from the phone (link thread)

    def _dispatch(self, h: dict, blob: bytes) -> None:
        t = h.get('t')
        received = self._now()
        if t == 'pong':
            if isinstance(h.get('host'), (int, float)) and isinstance(h.get('phone'), (int, float)):
                self._time_sync.add(float(h['host']), float(h['phone']), received)
            return
        if t == 'hello':
            self._hello(h)
            return
        if t == 'error':
            self.get_logger().warning(f'Phone: {h.get("message")} ({h.get("command", "")})')
            return
        if self._ns is None:
            return  # before the hello: no namespace yet
        handler = getattr(self, f'_on_{t}', None)
        if handler is None:
            return
        stamp = self._time_sync.to_host(h.get('stamp'), received)
        key = t if t not in ('image', 'depth') else f'{t}/{h.get("id")}'
        self._counts[key] = self._counts.get(key, 0) + 1
        try:
            handler(h, blob, _time(stamp))
        except (ValueError, TypeError, KeyError, IndexError) as e:
            self.get_logger().warning(f'Bad "{t}" message from the phone: {e}', throttle_duration_sec=5.0)

    def _hello(self, h: dict) -> None:
        if h.get('protocol') != PROTOCOL_VERSION:
            self.get_logger().error(f'The app speaks protocol {h.get("protocol")}, this node {PROTOCOL_VERSION}: '
                                    'update the app or this package')
        ns = str(self.get_parameter('namespace').value).strip('/') or str(h.get('namespace') or 'iphone')
        with self._state_lock:
            if ns != self._ns:
                for pub in self._pubs.values():
                    self.destroy_publisher(pub)
                self._pubs.clear()
                self._set_outputs(set())
                self._ns = ns
                self._orientation = OrientationTracker()
                self._publish_static_tf()
            self._enabled = set(h.get('enabled') or [])
            self._set_outputs(self._enabled)
        device = h.get('device') or {}
        if h.get('streaming') is False:
            on = 'nothing: press Start streaming in the app'
        else:
            on = ', '.join(sorted(self._enabled)) or 'nothing (switch things on in the app settings)'
        who = f'{device["name"]} ({device.get("model", "?")}, {device.get("system", "")}) · ' if device.get('name') else ''
        self.get_logger().info(f'{who}topics under /{ns} · on: {on}')

    def _frame(self, name: str) -> str:
        return f'{self._ns}_{name}'

    def _pub(self, msg_type, relative: str):
        pub = self._pubs.get(relative)
        if pub is None:
            with self._state_lock:
                pub = self._pubs.get(relative)
                if pub is None:
                    topic = relative if relative.startswith('/') else f'/{self._ns}/{relative}'
                    pub = self.create_publisher(msg_type, topic, self._pub_qos)
                    self._pubs[relative] = pub
        return pub

    def _header(self, stamp: Time, frame: str) -> Header:
        return Header(stamp=stamp, frame_id=self._frame(frame))

    def _publish_static_tf(self) -> None:
        if not self.get_parameter('publish_tf').value:
            return
        now = self.get_clock().now().to_msg()

        def tf(child: str, q) -> TransformStamped:
            m = TransformStamped()
            m.header.stamp = now
            m.header.frame_id = self._frame('link')
            m.child_frame_id = self._frame(child)
            m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
            return m

        self._static_tf.sendTransform([tf('imu', (0.0, 0.0, 0.0, 1.0))] +
                                      [tf(f'{c}_optical', convert.optical_rotation(c)) for c in CAMERA_IDS])

    # MARK: sensors

    def _on_imu(self, h, blob, stamp) -> None:
        g, ua, w, q = h['g'], h['ua'], h['w'], h['q']
        m = Imu(header=self._header(stamp, 'imu'))
        orientation = self._orientation.update(q, g)
        if orientation is None:
            m.orientation_covariance[0] = -1.0  # not known yet (tilt the phone once)
        else:
            m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = orientation
            m.orientation_covariance = [1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-1]  # yaw drifts: no compass
        m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = (float(v) for v in w)
        # typical phone IMU noise at 100 Hz: gyro ~0.003 rad/s, accelerometer ~0.02 m/s^2 (1 sigma), so filters
        # such as robot_localization get a usable weight instead of "unknown" (all zeros)
        m.angular_velocity_covariance = [1e-5, 0.0, 0.0, 0.0, 1e-5, 0.0, 0.0, 0.0, 1e-5]
        m.linear_acceleration_covariance = [4e-4, 0.0, 0.0, 0.0, 4e-4, 0.0, 0.0, 0.0, 4e-4]
        a = convert.linear_acceleration(g, ua)
        m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = a
        self._pub(Imu, 'imu/data').publish(m)

    def _on_mag(self, h, blob, stamp) -> None:
        m = MagneticField(header=self._header(stamp, 'imu'))
        m.magnetic_field.x, m.magnetic_field.y, m.magnetic_field.z = (float(v) * 1e-6 for v in h['b'])
        self._pub(MagneticField, 'imu/mag').publish(m)

    def _on_baro(self, h, blob, stamp) -> None:
        if 'pressureKPa' not in h:
            return  # the absolute-altitude half of the barometer
        self._pub(FluidPressure, 'pressure').publish(
            FluidPressure(header=self._header(stamp, 'link'), fluid_pressure=_num(h, 'pressureKPa') * 1000.0))
        self._pub(Float64, 'altitude').publish(Float64(data=_num(h, 'relativeAltitudeM')))

    def _on_fix(self, h, blob, stamp) -> None:
        m = NavSatFix(header=self._header(stamp, 'link'))
        h_acc, v_acc = _num(h, 'horizontalAccuracyM', -1.0), _num(h, 'verticalAccuracyM', -1.0)
        m.status.status = NavSatStatus.STATUS_FIX if h_acc >= 0 else NavSatStatus.STATUS_NO_FIX
        m.status.service = NavSatStatus.SERVICE_GPS
        m.latitude, m.longitude = _num(h, 'latitude'), _num(h, 'longitude')
        m.altitude = _num(h, 'ellipsoidalAltitudeM', _num(h, 'altitudeM'))  # NavSatFix: above the WGS 84 ellipsoid
        if h_acc >= 0:
            v = v_acc * v_acc if v_acc >= 0 else 1e6
            m.position_covariance = [h_acc * h_acc, 0.0, 0.0, 0.0, h_acc * h_acc, 0.0, 0.0, 0.0, v]
            m.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self._pub(NavSatFix, 'gps/fix').publish(m)
        enu = convert.velocity_enu(h.get('speedMps'), h.get('courseDeg'))
        if enu is not None:
            t = TwistStamped(header=Header(stamp=stamp, frame_id='enu'))
            t.twist.linear.x, t.twist.linear.y = enu  # east, north
            self._pub(TwistStamped, 'gps/velocity').publish(t)

    def _on_heading(self, h, blob, stamp) -> None:
        true = _num(h, 'trueDeg', -1.0)
        heading = true if true >= 0 else _num(h, 'magneticDeg')
        self._pub(Float64, 'compass/heading').publish(Float64(data=heading))

    def _on_proximity(self, h, blob, stamp) -> None:
        self._pub(Bool, 'proximity').publish(Bool(data=bool(h.get('near'))))

    def _on_power(self, h, blob, stamp) -> None:
        b = BatteryState(header=self._header(stamp, 'link'))
        level = _num(h, 'batteryLevel', -1.0)
        b.percentage = level if level >= 0 else math.nan
        b.voltage = b.current = b.charge = b.capacity = b.design_capacity = b.temperature = math.nan
        b.power_supply_status = convert.POWER_SUPPLY_STATUS.get(h.get('batteryState'), 0)
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        b.present = True
        self._pub(BatteryState, 'battery').publish(b)

        thermal = str(h.get('thermal', 'unknown'))
        level_byte = {0: DiagnosticStatus.OK, 1: DiagnosticStatus.WARN, 2: DiagnosticStatus.ERROR}[
            convert.THERMAL_LEVEL.get(thermal, 0)]
        status = DiagnosticStatus(level=level_byte, name=f'{self._ns}: phone', message=f'thermal {thermal}',
                                  hardware_id=self._ns)
        status.values = [KeyValue(key=k, value=str(v)) for k, v in sorted(h.items()) if k not in ('t', 'stamp')]
        self._pub(DiagnosticArray, '/diagnostics').publish(DiagnosticArray(header=Header(stamp=stamp), status=[status]))

    def _on_audio(self, h, blob, stamp) -> None:
        m = AudioChunk(header=self._header(stamp, 'link'), sample_rate=int(_num(h, 'rate', 48000)),
                       channels=int(h.get('channels', 1)), encoding=str(h.get('encoding', 'S16LE')))
        m.data = _u8(blob)
        self._pub(AudioChunk, 'audio/mic').publish(m)

    def _on_touch(self, h, blob, stamp) -> None:
        m = Touch(header=self._header(stamp, 'link'), screen_width=_num(h, 'w', 0.0), screen_height=_num(h, 'h', 0.0))
        m.points = [TouchPoint(id=int(p.get('id', 0)), x=_num(p, 'x', 0.0), y=_num(p, 'y', 0.0),
                               radius=_num(p, 'r', 0.0), phase=int(p.get('phase', 1)))
                    for p in h.get('points', [])]
        self._pub(Touch, 'touch').publish(m)

    # MARK: cameras

    def _camera_info(self, h, header: Header) -> CameraInfo | None:
        k = h.get('k')
        if not k or len(k) != 4:
            return None
        K, P = convert.camera_matrices(k)
        info = CameraInfo(header=header, width=int(h['width']), height=int(h['height']),
                          distortion_model='plumb_bob', d=[0.0] * 5, k=K, p=P)
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        return info

    def _on_image(self, h, blob, stamp) -> None:
        cam = str(h['id'])
        header = self._header(stamp, f'{cam}_optical')
        m = CompressedImage(header=header, format=str(h.get('format', 'jpeg')))
        m.data = _u8(blob)
        self._pub(CompressedImage, f'camera/{cam}/image/compressed').publish(m)
        info = self._camera_info(h, header)
        if info is not None:
            self._pub(CameraInfo, f'camera/{cam}/camera_info').publish(info)

    def _on_depth(self, h, blob, stamp) -> None:
        cam = str(h['id'])
        w, ht = int(h['width']), int(h['height'])
        header = self._header(stamp, f'{cam}_optical')
        m = Image(header=header, width=w, height=ht, encoding='16UC1', is_bigendian=0, step=w * 2)
        m.data = _u8(blob[:w * ht * 2])
        self._pub(Image, f'depth/{cam}/image').publish(m)
        info = self._camera_info(h, header)
        if info is not None:
            self._pub(CameraInfo, f'depth/{cam}/camera_info').publish(info)
        if self.get_parameter('publish_pointcloud').value and info is not None:
            pub = self._pub(PointCloud2, f'depth/{cam}/points')
            if pub.get_subscription_count() > 0:  # the cloud costs CPU: only when someone listens
                depth = convert.depth_from_blob(blob, w, ht)
                pts = convert.depth_to_points(depth, h['k'], int(self.get_parameter('pointcloud_stride').value))
                pub.publish(_cloud(header, pts))

    def _on_arpose(self, h, blob, stamp) -> None:
        p, q, R = convert.arkit_pose(h['m'])
        t = stamp.sec + stamp.nanosec * 1e-9
        v, w = self._twist.update(t, p, R)
        tracking = str(h.get('tracking', ''))
        if tracking != self._tracking:
            self.get_logger().info(f'ARKit tracking: {tracking}')
            self._tracking = tracking
        o = Odometry(header=self._header(stamp, 'odom'), child_frame_id=self._frame('link'))
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p
        o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = v
        o.twist.twist.angular.x, o.twist.twist.angular.y, o.twist.twist.angular.z = w
        var = 1e-4 if tracking == 'normal' else 1.0
        for i in range(6):
            o.pose.covariance[i * 7] = var
            o.twist.covariance[i * 7] = var * 10
        self._pub(Odometry, 'arkit/odom').publish(o)
        if self.get_parameter('publish_tf').value:
            tf = TransformStamped(header=o.header, child_frame_id=o.child_frame_id)
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = p
            tf.transform.rotation = o.pose.pose.orientation
            self._tf.sendTransform(tf)

    def _on_light(self, h, blob, stamp) -> None:
        self._pub(Float32, 'arkit/light/intensity').publish(Float32(data=_num(h, 'lumen')))
        self._pub(Float32, 'arkit/light/kelvin').publish(Float32(data=_num(h, 'kelvin')))

    # MARK: outputs (executor thread)

    def _set_outputs(self, enabled: set[str]) -> None:
        """Subscribes to the output topics of what the app has switched on, and drops the rest."""
        if self._ns is None:
            return
        wanted = {
            'display': [
                (CompressedImage, 'display/image', self._display_image, 2),
                (Image, 'display/image_raw', self._display_raw, 2),
                (String, 'display/text', lambda m: self._send({'t': 'display_text', 'text': m.data}), 10),
                (Empty, 'display/clear', lambda m: self._send({'t': 'display_clear'}), 10),
                (Float32, 'display/brightness', lambda m: self._send({'t': 'brightness', 'value': m.data}), 10),
            ],
            'speaker': [
                (String, 'tts/say', self._say, 10),
                (AudioChunk, 'audio/play', self._play, 50),
            ],
            'haptics': [(Haptic, 'haptics/play', self._haptic, 10)],
            'torch': [(Float32, 'torch/level', lambda m: self._send({'t': 'torch', 'level': m.data}), 10)],
        }
        keep = set()
        for capability, subs in wanted.items():
            if capability not in enabled:
                continue
            for msg_type, relative, callback, depth in subs:
                keep.add(relative)
                if relative not in self._subs:
                    qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)
                    self._subs[relative] = self.create_subscription(msg_type, f'/{self._ns}/{relative}', callback, qos)
        for relative in list(self._subs):
            if relative not in keep:
                self.destroy_subscription(self._subs.pop(relative))

    def _display_image(self, m: CompressedImage) -> None:
        self._send({'t': 'display_image', 'format': m.format}, bytes(m.data))

    def _display_raw(self, m: Image) -> None:
        quality = int(self.get_parameter('display_jpeg_quality').value)
        try:
            if cv2 is not None and quality > 0:
                bgr = convert.to_bgr(bytes(m.data), m.width, m.height, m.step, m.encoding)
                ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, min(quality, 100)])
                if ok:
                    self._send({'t': 'display_image', 'format': 'jpeg'}, jpg.tobytes())
                    return
            rgba = convert.to_rgba(bytes(m.data), m.width, m.height, m.step, m.encoding)
        except ValueError as e:
            self.get_logger().warning(f'display/image_raw: {e}', throttle_duration_sec=5.0)
            return
        self._send({'t': 'display_raw', 'width': m.width, 'height': m.height}, rgba)

    def _say(self, m: String) -> None:
        self._send({'t': 'tts', 'text': m.data, 'rate': float(self.get_parameter('tts_rate').value)})

    def _play(self, m: AudioChunk) -> None:
        if m.encoding and m.encoding.upper() != 'S16LE':
            self.get_logger().warning(f'audio/play: encoding must be S16LE, not {m.encoding}', throttle_duration_sec=5.0)
            return
        self._send({'t': 'audio_play', 'rate': m.sample_rate, 'channels': m.channels or 1}, bytes(m.data))

    def _haptic(self, m: Haptic) -> None:
        self._send({'t': 'haptic', 'kind': m.kind or 'transient', 'intensity': m.intensity or 1.0,
                    'sharpness': m.sharpness, 'duration': m.duration or 0.5, 'pattern': m.pattern or 'double'})

    # MARK: status

    def _log_rates(self) -> None:
        counts, self._counts = self._counts, {}
        if self._sock is None or not counts:
            return
        period = float(self.get_parameter('log_period').value)
        rates = ', '.join(f'{k} {n / period:.1f}' for k, n in sorted(counts.items()))
        rtt = self._time_sync.round_trip
        sync = f' · clock ±{rtt * 500:.1f} ms' if rtt is not None else ''
        self.get_logger().info(f'Per second: {rates}{sync}')

    def close(self) -> None:
        self._stop.set()
        with self._send_lock:
            if self._sock is not None:
                try:
                    self._sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
        self._thread.join(timeout=2.0)


class OrientationTracker(convert.OrientationResolver):
    """Logs once when the attitude convention is known."""

    def update(self, q, g):
        before = self.device_to_world
        out = self.orientation(q, g)
        if before is None and self.device_to_world is not None:
            rclpy.logging.get_logger('phone_bridge').info(
                'IMU orientation available (attitude convention found from gravity)')
        return out


def _cloud(header: Header, pts) -> PointCloud2:
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate('xyz')]
    return PointCloud2(header=header, height=1, width=len(pts), fields=fields, is_bigendian=False, point_step=12,
                       row_step=12 * len(pts), data=_u8(pts.tobytes()), is_dense=True)


def main(args=None) -> None:
    import sys
    rclpy.init(args=shorthand_args(list(sys.argv if args is None else args)))
    node = PhoneBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
