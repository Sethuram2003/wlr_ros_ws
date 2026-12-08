# Every finger on the phone screen; sent when one goes down, moves (at most 60 Hz) or lifts.
std_msgs/Header header
float32 screen_width   # pt
float32 screen_height  # pt
TouchPoint[] points
