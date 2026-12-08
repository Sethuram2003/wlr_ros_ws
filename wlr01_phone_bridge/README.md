# wlr01_phone_bridge

ROS 2 (Jazzy) side of the **WLR-01** iPhone app. The app turns the phone into a ROS 2 device. This node connects
to it over **Wi-Fi or a USB cable** and publishes what you switch on in the app as topics. It also subscribes to
the phone's outputs (display, speaker, haptics, flashlight) so other nodes can drive them.

It works like [sensorstream_driver](https://github.com/martijnhabers/sensorstream_driver) (a phone app and a
computer-side driver), but data goes both ways and covers every sensor the app offers.

```
 iPhone (WLR-01 app)                            computer (this node)
 TCP server :5678, Bonjour _wlr01._tcp   <──  Wi-Fi: connects to the phone's IP (or finds it by Bonjour)
                                         <──  USB:   connects through usbmuxd (/var/run/usbmuxd)
 sensors, cameras, depth, ARKit, mic     ──▶  /<ns>/... topics
 display, speaker, haptics, flashlight   ◀──  /<ns>/display/..., tts/say, audio/play, haptics/play, torch/level
```

## Build (once)

```bash
sudo apt install python3-numpy python3-zeroconf usbmuxd libimobiledevice-utils
# Clone/copy wlr01_phone_msgs and wlr01_phone_bridge into ~/ros2_ws/src, then:
cd ~/ros2_ws
colcon build --packages-up-to wlr01_phone_bridge
source install/setup.bash
```

## Connect

Open the WLR-01 app on the phone and keep it on screen. iOS stops cameras and sensors in the background. The
first time, iOS asks to allow devices on the local network: allow it.

| How | Command |
|---|---|
| Find it automatically (USB if plugged in, else Wi-Fi) | `ros2 run wlr01_phone_bridge phone_bridge` |
| Wi-Fi, by address (shown in the app) | `ros2 run wlr01_phone_bridge phone_bridge --ros-args -p host:=192.168.1.23` |
| USB cable only | `ros2 run wlr01_phone_bridge phone_bridge --ros-args -p transport:=usb` |
| With the config file | `ros2 launch wlr01_phone_bridge phone_bridge.launch.py host:=192.168.1.23` |
| Over Tailscale (computer not on the phone's Wi-Fi) | `ros2 run wlr01_phone_bridge phone_bridge host:=100.x.y.z` (the "Tailscale" address in the app) |

**USB on Linux:** plug in the phone, unlock it, tap *Trust*, then run `idevicepair pair` once. If the node reports
that usbmuxd is not running, start it with `sudo systemctl start usbmuxd` (or run `sudo usbmuxd -f` in a
terminal). On macOS usbmuxd is built in.

**Wi-Fi:** the phone and the computer must be on the same network. Guest and university networks often block
discovery between devices, or even all traffic between them. Then give the address with `host:=`, or use the
phone's hotspot (the app lists the hotspot address too), or use USB.

The app's home screen shows the computer as connected. Choose what to stream in the app's Settings, press
**Start streaming** on the home screen, then check:

```bash
ros2 topic list
ros2 topic hz /iphone/imu/data
ros2 run rqt_image_view rqt_image_view /iphone/camera/back_wide/image/compressed
ros2 run wlr01_phone_bridge phone_demo        # drives display, speaker, haptics and flashlight
```

## Topics

Names are relative to the device name set in the app (Settings › Connection, default `iphone`). A topic appears
once the phone sends its first message, which happens only while **Start streaming** is on.

| App switch | Topic | Type |
|---|---|---|
| IMU | `imu/data` | sensor_msgs/Imu (100 Hz) |
| Magnetometer | `imu/mag` | sensor_msgs/MagneticField |
| Barometer | `pressure`, `altitude` | sensor_msgs/FluidPressure, std_msgs/Float64 (relative, m) |
| GPS & compass | `gps/fix`, `gps/velocity`, `compass/heading` | NavSatFix, TwistStamped (ENU), Float64 (deg) |
| Microphone | `audio/mic` | wlr01_phone_msgs/AudioChunk (S16LE) |
| Touchscreen | `touch` | wlr01_phone_msgs/Touch |
| Proximity | `proximity` | std_msgs/Bool |
| Battery & load | `battery`, `/diagnostics` | BatteryState, DiagnosticArray |
| Each camera | `camera/<id>/image/compressed`, `camera/<id>/camera_info` | CompressedImage (JPEG), CameraInfo |
| LiDAR / TrueDepth depth | `depth/<id>/image`, `depth/<id>/camera_info`, `depth/<id>/points` | Image 16UC1 (mm), CameraInfo, PointCloud2 |
| ARKit tracking | `arkit/odom`, `/tf` (odom → link), `camera/arkit/...`, `depth/arkit/...`, `arkit/light/intensity`, `arkit/light/kelvin` | Odometry, ... |

Camera ids: `back_wide`, `back_ultra`, `back_tele`, `front`, `back_lidar` (wide camera + LiDAR depth, aligned),
`front_truedepth`, `arkit`.

The point cloud is computed only while something subscribes to it (`pointcloud_stride` thins it).

### Outputs (switch them on in the app's Settings, then Start streaming)

```bash
ros2 topic pub --once /iphone/display/text std_msgs/String "{data: 'Hello'}"
ros2 topic pub --once /iphone/display/clear std_msgs/Empty
ros2 topic pub --once /iphone/display/brightness std_msgs/Float32 "{data: 0.8}"
ros2 topic pub --once /iphone/tts/say std_msgs/String "{data: 'Hello from ROS'}"
ros2 topic pub --once /iphone/haptics/play wlr01_phone_msgs/Haptic "{kind: transient, intensity: 1.0, sharpness: 0.5}"
ros2 topic pub --once /iphone/haptics/play wlr01_phone_msgs/Haptic "{kind: pattern, pattern: heartbeat, intensity: 1.0}"
ros2 topic pub --once /iphone/torch/level std_msgs/Float32 "{data: 0.5}"
```

- `display/image`: a CompressedImage (JPEG or PNG), shown full screen. A camera topic works directly:
  `ros2 run topic_tools relay /iphone/camera/front/image/compressed /iphone/display/image`.
- `display/image_raw`: a sensor_msgs/Image (rgb8, bgr8, rgba8, bgra8, mono8). With OpenCV installed the node
  sends it to the phone as JPEG (`display_jpeg_quality`, 85), so raw camera topics are fine over Wi-Fi.
- On the phone, a long-press hides the picture until the next one arrives.

### Live video on the phone's screen

`display_stream` sends video at a steady rate, scaled down and JPEG-compressed, always the newest frame, so the
screen keeps up even when the source is faster than the link. The phone also skips straight to the newest frame
if pictures arrive faster than it can draw them.

```bash
ros2 run wlr01_phone_bridge display_stream                             # moving test picture (try this first)
ros2 run wlr01_phone_bridge display_stream source:=/camera/image_raw   # any Image or CompressedImage topic
ros2 run wlr01_phone_bridge display_stream source:=0                   # webcam /dev/video0
ros2 run wlr01_phone_bridge display_stream source:=$HOME/clip.mp4      # video file, looped
ros2 run wlr01_phone_bridge display_stream source:=0 fps:=30 width:=720 quality:=70
```

`namespace` (iphone), `fps` (15), `width` (640 px; 0 = keep), `quality` (80). About 50 KB a frame at 640 px:
15 fps is under 1 MB/s; over Tailscale or busy Wi-Fi keep 10-15 fps, over USB 30 fps is easy.

From your own node, publish `sensor_msgs/CompressedImage` (format `jpeg`) on `/iphone/display/image`:

```python
ok, jpg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
pub.publish(CompressedImage(format='jpeg', data=jpg.tobytes()))
```
- `audio/play`: an AudioChunk of S16LE PCM, played back to back.

## Frames

| Frame | Meaning |
|---|---|
| `<ns>_link`, `<ns>_imu` | the phone's axes: x to the right of the screen, y to the top edge, z out of the screen (portrait) |
| `<ns>_<camera>_optical` | ROS optical frame of the upright image (x right, y down, z forward) |
| `<ns>_odom` | ARKit's world turned to REP 103: x = where the back camera looked at the start, y left, z up |

The IMU's `linear_acceleration` follows the ROS convention (+9.81 m/s² on the up axis at rest). Its orientation is
relative to a gravity-aligned frame whose yaw zero is arbitrary (no compass). Until the phone has been tilted once,
`orientation_covariance[0]` is −1 ("unknown"). That first tilt is how the node works out Apple's attitude convention.

**Time:** stamps are in this computer's clock. The node pings the phone every second and maps phone sensor time
with the fastest round trip; the log shows the uncertainty (`clock ±… ms`).

## Parameters

See `config/phone_bridge.yaml`: `transport`, `host`, `port`, `phone` (which phone if several), `namespace`
(override), `publish_tf`, `publish_pointcloud`, `pointcloud_stride`, `reconnect_period`, `tts_rate`,
`log_period`, `display_jpeg_quality`.

## Wire protocol

Both directions use the same frames: `u32 BE header length | u32 BE blob length | JSON header | blob`. The header's
`t` names the message:

- From the phone: `hello`, `imu`, `mag`, `baro`, `fix`, `heading`, `proximity`, `power`, `audio`, `image`, `depth`,
  `arpose`, `light`, `touch`, `pong`, `error`.
- To the phone: `hello`, `ping`, `display_image`, `display_raw`, `display_text`, `display_clear`, `brightness`,
  `tts`, `audio_play`, `haptic`, `torch`.

See `wlr01_phone_bridge/protocol.py` and the app's `ios/Runner/RosBridge.swift`.

## Tests

```bash
cd src/wlr01_phone_bridge && python3 -m pytest test    # protocol, conversions, a fake usbmuxd
```
