import numpy as np

from wlr01_robot_face.face import DIZZY, HAPPY, MOODS, NEUTRAL, SLEEPY, SURPRISED, Face, Tuning

UP = (0.0, 0.0, 9.81)  # lying flat, screen up
STILL = (0.0, 0.0, 0.0)


def run(face, t0, t1, accel=UP, gyro=STILL, hz=100):
    for t in np.arange(t0, t1, 1 / hz):
        face.update(float(t), accel, gyro)
    return t1


def calibrated(**kw):
    f = Face(Tuning(**kw))
    run(f, 0, 1.1)
    assert f.calibrated
    return f


def test_still_is_neutral_then_sleepy():
    f = calibrated(sleep_after_s=5)
    run(f, 1.1, 3)
    assert f.mood == NEUTRAL
    run(f, 3, 7)
    assert f.mood == SLEEPY
    run(f, 7, 7.2, gyro=(0.3, 0, 0))  # a nudge wakes it
    assert f.mood in (NEUTRAL, HAPPY)


def test_tilt_moves_eyes_to_the_low_side():
    f = calibrated()
    # right edge down: specific force leans to -x
    run(f, 1.1, 3, accel=(-3.0, 0.0, 9.3))
    assert f.gaze[0] > 0.3 and abs(f.gaze[1]) < 0.1
    # top edge up (phone tipped toward you): the floor moves to the bottom of the screen
    run(f, 3, 5, accel=(0.0, 3.0, 9.3))
    assert f.gaze[1] > 0.3


def test_standing_phone_keeps_face_level():
    f = Face()
    run(f, 0, 1.1, accel=(0.0, 9.81, 0.0))  # upright portrait
    run(f, 1.1, 3, accel=(-9.81 * np.sin(0.3), 9.81 * np.cos(0.3), 0.0))  # leaned ~17 deg, right edge down
    assert 0.25 < f.roll < 0.35


def test_shake_is_dizzy_then_recovers():
    f = calibrated()
    run(f, 1.1, 2.5, gyro=(6.0, -4.0, 3.0))
    assert f.mood == DIZZY
    run(f, 2.5, 8)
    assert f.mood == NEUTRAL


def test_bump_is_surprised():
    f = calibrated()
    f.update(1.2, (0.0, 0.0, 22.0), STILL)
    assert f.mood == SURPRISED
    run(f, 1.21, 3)
    assert f.mood == NEUTRAL


def test_gentle_motion_is_happy():
    f = calibrated()
    run(f, 1.1, 2.5, gyro=(1.0, 0.0, 0.0))
    assert f.mood == HAPPY


def test_every_mood_draws():
    f = calibrated()
    for i, mood in enumerate(MOODS):
        f.mood = mood
        img = f.draw(10 + i, 270, 585)
        assert img.shape == (585, 270, 3) and img.dtype == np.uint8
        assert (img.max(axis=2) > 150).sum() > 200  # something bright is on screen


def test_bad_readings_are_ignored():
    f = calibrated()
    f.update(2.0, (float('nan'), 0, 0), STILL)
    assert np.all(np.isfinite(f.gaze))
