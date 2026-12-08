uint8 DOWN=0
uint8 MOVE=1
uint8 UP=2
uint8 CANCEL=3

int32 id        # stays the same while the finger is down
float32 x       # 0 = left edge, 1 = right edge of the screen (portrait)
float32 y       # 0 = top edge, 1 = bottom edge
float32 radius  # contact size [pt]
uint8 phase
