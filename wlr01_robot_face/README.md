# wlr01_robot_face

A simple robot face on the iPhone's screen that reacts to the iPhone's IMU. It reads `/<ns>/imu/data` from
`wlr01_phone_bridge`, draws the face (OpenCV) and streams it as JPEG to `/<ns>/display/image`.

| The phone… | The face… |
|---|---|
| tilts | eyes slide toward the low side |
| stands up and leans | turns to stay level with the floor |
| is shaken or spun | gets dizzy: spinning spiral eyes, wobbly mouth |
| is bumped or dropped | is surprised: round eyes, "o" mouth |
| moves gently | smiles with ^ ^ eyes |
| stays still 30 s | falls asleep (z z); any move wakes it |

It also blinks every few seconds. Hold the phone still for the first second: that pose counts as "looking
straight ahead".

## Run

```bash
cd ~/wlr_ros_ws && colcon build --packages-select wlr01_phone_bridge wlr01_robot_face && source install/setup.bash

# terminal 1 (skip if the bridge already runs)
ros2 run wlr01_phone_bridge phone_bridge --ros-args -p host:=<phone address>
# terminal 2
ros2 run wlr01_robot_face robot_face

# or both at once
ros2 launch wlr01_robot_face robot_face.launch.py host:=<phone address>
```

In the app: Settings → switch on **IMU** and **Display** → back → **Start streaming**.

Parameters: `namespace` (iphone), `fps` (20), `width` (540; height follows the iPhone's shape), `quality` (80),
`sleep_after` (30 s). A frame is about 20-25 KB, so 20 fps is about 0.5 MB/s.

Tests (no ROS needed): `python3 -m pytest test`
