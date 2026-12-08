"""A simple robot face driven by an IMU. Pure numpy + OpenCV (no ROS), so it is tested and previewed anywhere.

What the IMU does to the face
-----------------------------
tilt          the eyes slide toward the low side, like weights hanging in them
lean sideways the whole face turns to stay level with the floor (when the phone stands up)
shake         dizzy: spinning spiral eyes and a wobbly mouth, until it calms down
bump / drop   surprised: round eyes and an "o" mouth for a moment
gentle moves  happy: smiling ^ ^ eyes
still a while sleepy: eyes nearly shut and a floating "z"; any move wakes it with a blink

Axes: the phone's own (x to the right of the screen, y to its top edge, z out of the screen); acceleration in the
ROS IMU convention (+9.81 along the axis pointing up when still), angular velocity in rad/s.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

G = 9.80665

NEUTRAL, HAPPY, SURPRISED, DIZZY, SLEEPY = 'neutral', 'happy', 'surprised', 'dizzy', 'sleepy'
MOODS = (NEUTRAL, HAPPY, SURPRISED, DIZZY, SLEEPY)
BACKGROUND = (16, 13, 11)  # BGR, near black


@dataclass
class Tuning:
    calibrate_s: float = 1.0  # the pose in the first second is "looking straight ahead"
    dizzy_rate: float = 4.0  # rad/s of (smoothed) spinning that makes it dizzy
    dizzy_hold_s: float = 2.5
    bump: float = 6.0  # m/s^2 away from 1 g in one reading
    surprised_hold_s: float = 1.2
    happy_rate: float = 0.6  # rad/s of gentle motion that makes it smile
    happy_hold_s: float = 1.5
    sleep_after_s: float = 30.0  # still this long: falls asleep
    still_rate: float = 0.08  # rad/s below which it counts as still
    gaze_gain: float = 1.6  # tilt (in g) to eye travel


def _lerp(a, b, k):
    return a + (b - a) * k


class Face:
    """Feed it IMU readings with update(); ask for pictures with draw()."""

    def __init__(self, tuning: Tuning | None = None, seed: int = 7) -> None:
        self.tuning = tuning or Tuning()
        self.mood = NEUTRAL
        self.gaze = np.zeros(2)  # -1..1 in image coordinates (x right, y down)
        self.roll = 0.0  # radians the face is turned to stay level
        self._mood_until = 0.0
        self._neutral = None  # "down" in image coordinates at rest, from the first second
        self._cal = []
        self._t0 = None
        self._last_t = None
        self._spin = 0.0  # smoothed |angular velocity|
        self._last_motion = None
        self._rng = np.random.default_rng(seed)
        self._next_blink = 2.0
        self._blink_start = -10.0
        self._woke = -10.0

    # MARK: IMU in

    def update(self, t: float, accel, gyro) -> None:
        tu = self.tuning
        a = np.asarray(accel, dtype=float)
        w = np.asarray(gyro, dtype=float)
        if not (np.all(np.isfinite(a)) and np.all(np.isfinite(w))):
            return
        if self._t0 is None:
            self._t0 = self._last_motion = t
        dt = 0.01 if self._last_t is None else min(max(t - self._last_t, 1e-3), 0.2)
        self._last_t = t

        down = np.array([-a[0], a[1]]) / G  # where the floor is, on the screen (image x right, y down)
        if self._neutral is None:
            self._cal.append(down)
            if t - self._t0 >= tu.calibrate_s:
                self._neutral = np.mean(self._cal, axis=0)
            return

        # eyes: pulled toward the low side, relative to the pose at start
        target = (down - self._neutral) * tu.gaze_gain
        n = np.linalg.norm(target)
        if n > 1:
            target /= n
        self.gaze = _lerp(self.gaze, target, min(1.0, dt * 8))

        # stay level: when the phone stands up, turn the face against its lean
        plane = math.hypot(down[0], down[1])
        level = min(max((plane - 0.4) / 0.4, 0.0), 1.0)
        lean = math.atan2(down[0], down[1]) * level if plane > 1e-3 else 0.0
        self.roll = _lerp(self.roll, lean, min(1.0, dt * 6))

        rate = float(np.linalg.norm(w))
        self._spin = _lerp(self._spin, rate, min(1.0, dt * 4))
        bump = abs(float(np.linalg.norm(a)) - G)
        if rate > tu.still_rate or bump > 1.0:
            if self.mood == SLEEPY:
                self.mood, self._mood_until, self._woke = NEUTRAL, 0.0, t
            self._last_motion = t

        if self._spin > tu.dizzy_rate:
            self._set(DIZZY, t + tu.dizzy_hold_s, t)
        elif bump > tu.bump and self.mood != DIZZY:
            self._set(SURPRISED, t + tu.surprised_hold_s, t)
        elif self._spin > tu.happy_rate and self.mood in (NEUTRAL, HAPPY):
            self._set(HAPPY, t + tu.happy_hold_s, t)
        elif t > self._mood_until and self.mood != SLEEPY:
            self.mood = NEUTRAL
        if self.mood == NEUTRAL and t - self._last_motion > tu.sleep_after_s:
            self.mood = SLEEPY

    def _set(self, mood: str, until: float, t: float) -> None:
        self._mood_until = max(self._mood_until, until) if self.mood == mood else until
        self.mood = mood

    @property
    def calibrated(self) -> bool:
        return self._neutral is not None

    # MARK: picture out

    def openness(self, t: float) -> float:
        """1 = eyes open, 0 = shut (blinks every few seconds, and once on waking)."""
        if t >= self._next_blink and t - self._blink_start > 0.2:
            self._blink_start = t
            self._next_blink = t + float(self._rng.uniform(2.5, 5.5))
        k = min((t - self._blink_start) / 0.18, (t - self._woke) / 0.35)
        if 0 <= k < 1:
            return abs(1 - 2 * k)  # close and open again
        return 1.0

    def draw(self, t: float, width: int = 540, height: int = 1170, color=(192, 211, 47)) -> np.ndarray:
        """The face as a BGR image (portrait, like the phone)."""
        w, h = int(width), int(height)
        img = np.zeros((h, w, 3), np.uint8)  # features on black; glow, turn, then the background colour
        s = w / 540.0  # everything is laid out on a 540 px wide screen and scaled
        cx, cy = w / 2, h * 0.45
        gx, gy = self.gaze * np.array([70, 60]) * s
        eye_dx, eye_w, eye_h = 120 * s, 130 * s, 170 * s
        open_ = self.openness(t)
        lw = max(2, int(round(16 * s)))
        mood = self.mood

        for side in (-1, 1):
            ex, ey = cx + side * eye_dx + gx, cy + gy
            if mood == DIZZY:
                _spiral(img, ex, ey, 70 * s, t * 9 * side, color, lw)
            elif mood == HAPPY:
                _arc(img, ex, ey + 25 * s, eye_w * 0.5, 45 * s, 200, 340, color, lw)
            elif mood == SURPRISED:
                r = int(80 * s)
                cv2.circle(img, (int(ex), int(ey)), r, color, -1, cv2.LINE_AA)
                cv2.circle(img, (int(ex + 22 * s), int(ey - 25 * s)), int(16 * s), (255, 255, 255), -1, cv2.LINE_AA)
            else:
                eh = eye_h * (0.12 if mood == SLEEPY else 1.0) * max(open_, 0.08)
                _rounded_rect(img, ex, ey, eye_w, eh, min(eye_w, eh) * 0.35, color)
                if eh > 60 * s:
                    cv2.circle(img, (int(ex + 30 * s), int(ey - eh * 0.28)), int(14 * s), (255, 255, 255), -1,
                               cv2.LINE_AA)

        mx, my = cx + gx * 0.5, cy + 230 * s + gy * 0.5
        if mood == SURPRISED:
            cv2.ellipse(img, (int(mx), int(my)), (int(34 * s), int(44 * s)), 0, 0, 360, color, lw, cv2.LINE_AA)
        elif mood == DIZZY:
            xs = np.linspace(-90, 90, 40) * s
            ys = 14 * s * np.sin(xs / (18 * s) + t * 8)
            pts = np.stack([mx + xs, my + ys], axis=1).astype(np.int32)
            cv2.polylines(img, [pts], False, color, lw, cv2.LINE_AA)
        elif mood == SLEEPY:
            cv2.line(img, (int(mx - 40 * s), int(my)), (int(mx + 40 * s), int(my)), color, lw, cv2.LINE_AA)
            for i, k in enumerate((0.0, 0.5)):
                p = (t * 0.4 + k) % 1.0
                size = (0.6 + p) * s
                zx, zy = cx + 150 * s + 60 * p * s, cy - 150 * s - 160 * p * s
                cv2.putText(img, 'z', (int(zx), int(zy)), cv2.FONT_HERSHEY_SIMPLEX, 1.6 * size,
                            tuple(int(c * (1 - p)) for c in color), max(2, int(4 * s)), cv2.LINE_AA)
        else:
            depth = 55 if mood == HAPPY else 30
            _arc(img, mx, my - depth * s * 0.6, 95 * s if mood == HAPPY else 70 * s, depth * s, 20, 160, color, lw)

        if abs(self.roll) > 1e-3:
            m = cv2.getRotationMatrix2D((w / 2, h / 2), math.degrees(self.roll), 1.0)
            img = cv2.warpAffine(img, m, (w, h), flags=cv2.INTER_LINEAR, borderValue=(0, 0, 0))
        img = _glow(img)
        return cv2.add(img, np.full_like(img, BACKGROUND))


# MARK: drawing helpers

def _rounded_rect(img, cx, cy, w, h, r, color) -> None:
    x0, y0, x1, y1 = cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2
    r = max(1.0, min(r, w / 2, h / 2))
    cv2.rectangle(img, (int(x0 + r), int(y0)), (int(x1 - r), int(y1)), color, -1, cv2.LINE_AA)
    cv2.rectangle(img, (int(x0), int(y0 + r)), (int(x1), int(y1 - r)), color, -1, cv2.LINE_AA)
    for x, y in ((x0 + r, y0 + r), (x1 - r, y0 + r), (x0 + r, y1 - r), (x1 - r, y1 - r)):
        cv2.circle(img, (int(x), int(y)), int(r), color, -1, cv2.LINE_AA)


def _arc(img, cx, cy, rx, ry, start, end, color, lw) -> None:
    cv2.ellipse(img, (int(cx), int(cy)), (max(1, int(rx)), max(1, int(ry))), 0, start, end, color, lw, cv2.LINE_AA)


def _spiral(img, cx, cy, r, phase, color, lw) -> None:
    a = np.linspace(0, 3 * 2 * math.pi, 120)
    rr = r * a / a[-1]
    pts = np.stack([cx + rr * np.cos(a + phase), cy + rr * np.sin(a + phase)], axis=1).astype(np.int32)
    cv2.polylines(img, [pts], False, color, max(2, lw // 2), cv2.LINE_AA)


def _glow(img: np.ndarray) -> np.ndarray:
    small = cv2.resize(img, (img.shape[1] // 4, img.shape[0] // 4), interpolation=cv2.INTER_AREA)
    halo = cv2.resize(cv2.GaussianBlur(small, (0, 0), 6), (img.shape[1], img.shape[0]))
    return cv2.addWeighted(img, 1.0, halo, 0.55, 0)
