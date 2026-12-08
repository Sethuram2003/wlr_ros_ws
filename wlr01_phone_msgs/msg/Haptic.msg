# Plays on the phone's Taptic Engine (haptics/play).
string kind        # "transient" (one tap), "continuous" (a buzz of `duration`), "pattern"
float32 intensity  # 0..1
float32 sharpness  # 0..1, soft to crisp
float32 duration   # s, for "continuous" (0.05..30)
string pattern     # for "pattern": "double", "heartbeat", "ramp", "alarm"
