import math

import numpy as np
import pytest

from wlr01_phone_bridge import convert as cv


def rot(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    s = math.sin(angle / 2)
    return (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(angle / 2))


def q_matrix(q):
    return np.column_stack([cv.q_rotate(q, e) for e in np.eye(3)])


def test_accelerometer_reads_plus_g_up_when_still():
    # lying face up: gravity points out of the back (-z); a ROS IMU at rest reads +9.81 on the up axis
    assert cv.linear_acceleration((0, 0, -1), (0, 0, 0)) == pytest.approx((0, 0, cv.STANDARD_GRAVITY))
    # standing in portrait: up is +y
    assert cv.linear_acceleration((0, -1, 0), (0, 0, 0))[1] == pytest.approx(cv.STANDARD_GRAVITY)


@pytest.mark.parametrize('apple_is_device_to_world', [True, False])
def test_orientation_convention_is_found_from_gravity(apple_is_device_to_world):
    q_dw = rot((1, 0.3, 0), math.radians(50))  # phone tilted 50 degrees
    g_dev = cv.q_rotate(cv.q_conj(q_dw), (0, 0, -1))  # gravity seen by the phone
    apple = q_dw if apple_is_device_to_world else cv.q_conj(q_dw)
    r = cv.OrientationResolver()
    out = r.orientation(apple, g_dev)
    assert r.device_to_world is apple_is_device_to_world
    assert np.allclose(cv.q_rotate(out, g_dev), (0, 0, -1), atol=1e-9)


def test_orientation_waits_while_the_phone_lies_flat():
    q = rot((0, 0, 1), 1.0)  # only turned about the vertical: both conventions fit
    r = cv.OrientationResolver()
    assert r.orientation(q, (0, 0, -1)) is None
    assert r.device_to_world is None


def test_matrix_to_quaternion_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(200):
        q = cv.q_normalize(tuple(rng.normal(size=4)))
        back = cv.matrix_to_quaternion(q_matrix(q))
        assert np.allclose(q_matrix(back), q_matrix(q), atol=1e-9)


def test_arkit_pose_of_an_upright_phone_facing_forward():
    # portrait, screen toward the user, back camera along ARKit's -z: device axes = ARKit world axes
    R_ar_cam = cv.R_CAM_DEV.T
    T = np.eye(4)
    T[:3, :3] = R_ar_cam
    T[:3, 3] = (1.0, 2.0, 3.0)
    p, q, R = cv.arkit_pose(T.T.reshape(-1))  # ARKit sends columns
    assert p == pytest.approx((-3.0, -1.0, 2.0))  # 3 m behind (+z_ar), 1 m right, 2 m up
    assert np.allclose(R @ (1, 0, 0), (0, -1, 0))  # screen right -> ROS right (-y)
    assert np.allclose(R @ (0, 1, 0), (0, 0, 1))  # top edge -> up
    assert np.allclose(R @ (0, 0, -1), (1, 0, 0))  # back camera -> forward
    assert np.allclose(q_matrix(q), R)


def test_optical_frames_look_where_the_cameras_look():
    # optical z is the viewing direction: -z of the device for back cameras, +z for front ones
    assert np.allclose(cv.q_rotate(cv.optical_rotation('back_wide'), (0, 0, 1)), (0, 0, -1))
    assert np.allclose(cv.q_rotate(cv.optical_rotation('front'), (0, 0, 1)), (0, 0, 1))
    # image "down" (optical +y) is toward the bottom edge of the phone for both
    for cam in ('back_lidar', 'front_truedepth', 'arkit'):
        assert np.allclose(cv.q_rotate(cv.optical_rotation(cam), (0, 1, 0)), (0, -1, 0))
    # image "right": the device's right for the back camera; its left for the front one (seen from the front)
    assert np.allclose(cv.q_rotate(cv.optical_rotation('back_wide'), (1, 0, 0)), (1, 0, 0))
    assert np.allclose(cv.q_rotate(cv.optical_rotation('front'), (1, 0, 0)), (-1, 0, 0))


def test_depth_to_points_through_the_intrinsics():
    k = (100.0, 100.0, 2.0, 1.0)
    depth = np.zeros((3, 5), np.uint16)
    depth[1, 2] = 2000  # principal point, 2 m
    depth[1, 4] = 1000  # 2 px right, 1 m
    depth[0, 0] = 20000  # beyond max_m: dropped
    pts = cv.depth_to_points(depth, k)
    assert pts.dtype == np.float32
    assert sorted(map(tuple, pts.round(4))) == [(0.0, 0.0, 2.0), (0.02, 0.0, 1.0)]
    blob = depth.astype('<u2').tobytes()
    assert np.array_equal(cv.depth_from_blob(blob, 5, 3), depth)
    with pytest.raises(ValueError):
        cv.depth_from_blob(blob[:-1], 5, 3)


def test_images_for_the_display_become_rgba():
    bgr = bytes([1, 2, 3, 4, 5, 6]) + b'\x00\x00'  # 2 px, padded row (step 8)
    assert cv.to_rgba(bgr, 2, 1, 8, 'bgr8') == bytes([3, 2, 1, 255, 6, 5, 4, 255])
    assert cv.to_rgba(bytes([9, 7]), 2, 1, 2, 'mono8') == bytes([9, 9, 9, 255, 7, 7, 7, 255])
    assert cv.to_rgba(bytes([1, 2, 3, 4]), 1, 1, 0, 'bgra8') == bytes([3, 2, 1, 4])
    with pytest.raises(ValueError):
        cv.to_rgba(b'', 1, 1, 0, '32FC1')


def test_gps_velocity_and_camera_matrices():
    assert cv.velocity_enu(2.0, 90.0) == pytest.approx((2.0, 0.0))
    assert cv.velocity_enu(2.0, 0.0) == pytest.approx((0.0, 2.0))
    assert cv.velocity_enu(-1.0, 10.0) is None
    assert cv.velocity_enu(None, 10.0) is None
    K, P = cv.camera_matrices([500, 501, 320, 240])
    assert K == [500, 0, 320, 0, 501, 240, 0, 0, 1]
    assert P[:4] == [500, 0, 320, 0] and P[5:7] == [501, 240]


def test_twist_from_poses_in_the_body_frame():
    est = cv.TwistEstimator(smoothing=0.0)
    R0 = q_matrix(rot((0, 0, 1), math.pi / 2))  # facing +y
    est.update(0.0, (0, 0, 0), R0)
    R1 = q_matrix(rot((0, 0, 1), math.pi / 2 + 0.01))
    v, w = est.update(0.01, (0, 0.01, 0), R1)  # 1 m/s along world +y = body forward (turned 0.01 rad since)
    assert v == pytest.approx((1.0, -0.01, 0.0), abs=1e-3)
    assert w == pytest.approx((0.0, 0.0, 1.0), abs=1e-3)
    v, w = est.update(5.0, (0, 0, 0), R1)  # long gap: reset, not a huge jump
    assert v == (0.0, 0.0, 0.0)


def test_to_bgr_swaps_channels():
    import numpy as np
    rgb = bytes([10, 20, 30, 40, 50, 60])
    out = cv.to_bgr(rgb, 2, 1, 6, 'rgb8')
    assert out.shape == (1, 2, 3)
    assert out[0, 0].tolist() == [30, 20, 10]
    assert np.array_equal(cv.to_bgr(bytes([30, 20, 10, 60, 50, 40]), 2, 1, 6, 'bgr8'), out)


def test_fit_width_only_scales_down():
    assert cv.fit_width(1920, 1080, 640) == (640, 360)
    assert cv.fit_width(320, 240, 640) == (320, 240)
    assert cv.fit_width(1000, 1001, 0) == (1000, 1001)
