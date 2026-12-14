"""Tests of the fusion geometry on synthetic data. Run:  python3 -m pytest tests/  (no ROS needed)"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import fusion_math as fm

# target_world.sdf maze: (x1, y1, x2, y2) wall centre lines
MAZE = [(-0.45, -3.0, -0.45, 0.4), (-0.45, 0.45, 5.45, 0.45), (5.45, -3.0, 5.45, 0.4),
        (-0.45, -3.05, 5.45, -3.05), (2.05, -1.4, 2.05, 0.45), (3.55, -3.05, 3.55, -0.55)]
CORRIDOR = [(-20.0, 0.5, 20.0, 0.5), (-20.0, -0.5, 20.0, -0.5)]


def fake_scan(walls, pose, rng, noise=0.005):
    """360-beam scan of line-segment walls from pose (x, y, yaw)."""
    x, y, yaw = pose
    angles = -math.pi + np.arange(360) * (2 * math.pi / 360)
    ranges = np.full(360, np.inf)
    dx, dy = np.cos(angles + yaw), np.sin(angles + yaw)
    for x1, y1, x2, y2 in walls:
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            t = ((x1 - x) * ey - (y1 - y) * ex) / den
            u = ((x1 - x) * dy - (y1 - y) * dx) / den
        hit = (np.abs(den) > 1e-9) & (t > 0) & (u >= 0) & (u <= 1)
        ranges = np.where(hit & (t < ranges), t, ranges)
    ranges += rng.normal(0, noise, 360)
    return fm.scan_to_points(ranges, -math.pi, 2 * math.pi / 360, 0.12)


def relative_motion(a, b):
    """Pose b expressed in the frame of pose a."""
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy, b[2] - a[2]])


def test_icp_recovers_motion_in_maze():
    rng = np.random.default_rng(0)
    errors = []
    for _ in range(30):
        a = np.array([rng.uniform(0, 1.5), rng.uniform(-2.5, 0), rng.uniform(-math.pi, math.pi)])
        true = np.array([rng.uniform(0, 0.05), rng.uniform(-0.005, 0.005), rng.uniform(-0.1, 0.1)])
        c, s = math.cos(a[2]), math.sin(a[2])
        b = np.array([a[0] + c * true[0] - s * true[1], a[1] + s * true[0] + c * true[1], a[2] + true[2]])
        ref_pts, ref_n = fake_scan(MAZE, a, rng)
        cur_pts, _ = fake_scan(MAZE, b, rng)
        # the wheels are wrong by 30 % on the distance and 50 % on the rotation
        guess = true * np.array([0.7, 0.0, 0.5])
        motion, cov, n = fm.icp_point_to_line(ref_pts, ref_n, cur_pts, guess)
        errors.append(motion - true)
        assert np.allclose(relative_motion(a, b), true)
    errors = np.abs(np.array(errors))
    assert errors[:, :2].max() < 0.01, errors[:, :2].max()      # 1 cm
    assert errors[:, 2].max() < 0.01, errors[:, 2].max()        # 0.6 degree


def test_icp_beats_a_bad_wheel_guess():
    rng = np.random.default_rng(1)
    a, true = np.array([0.5, -1.0, 0.3]), np.array([0.04, 0.0, 0.08])
    c, s = math.cos(a[2]), math.sin(a[2])
    b = np.array([a[0] + c * true[0], a[1] + s * true[0], a[2] + true[2]])
    ref_pts, ref_n = fake_scan(MAZE, a, rng)
    cur_pts, _ = fake_scan(MAZE, b, rng)
    guess = np.array([0.04, 0.0, 0.0])          # wheels slipped: they saw no rotation
    motion, _, _ = fm.icp_point_to_line(ref_pts, ref_n, cur_pts, guess)
    assert abs(motion[2] - true[2]) < 0.2 * abs(guess[2] - true[2])


def test_corridor_is_reported_as_unobservable():
    """Along a straight corridor the scan cannot see the forward motion."""
    rng = np.random.default_rng(2)
    ref_pts, ref_n = fake_scan(CORRIDOR, (0.0, 0.0, 0.0), rng)
    cur_pts, _ = fake_scan(CORRIDOR, (0.05, 0.02, 0.03), rng)
    guess = np.array([0.03, 0.0, 0.0])
    motion, cov, _ = fm.icp_point_to_line(ref_pts, ref_n, cur_pts, guess)
    assert abs(motion[1] - 0.02) < 0.005 and abs(motion[2] - 0.03) < 0.005   # observable
    assert cov[0, 0] > 1e3 * cov[1, 1]               # forward: the variance is huge...
    assert abs(motion[0] - 0.05) < 3 * math.sqrt(cov[0, 0])    # ...and it covers the error
    assert abs(motion[0] - guess[0]) < 0.02          # the result stays near the wheel guess


def test_too_few_points_returns_none():
    pts = np.zeros((5, 2))
    assert fm.icp_point_to_line(pts, pts, pts) is None


def test_panel_landmark_round_trip():
    focal = 320 / math.tan(1.3962634 / 2)
    landmark = np.array([3.99, 0.0])
    for rover in [(0.0, 0.0, 0.0), (1.0, -0.4, 0.25), (2.5, 0.2, -0.15)]:
        x, y, yaw = rover
        c, s = math.cos(yaw), math.sin(yaw)
        # panel in the camera frame (camera 0.20 m ahead of the rover centre)
        bx = c * (landmark[0] - x) + s * (landmark[1] - y) - 0.20
        by = -s * (landmark[0] - x) + c * (landmark[1] - y)
        w = 0.32 * focal / bx
        centre = 320 - focal * by / bx
        panel, cov = fm.panel_in_rover_frame(centre - w / 2, w, 640, focal, 0.32, 0.20)
        position, pcov = fm.rover_position_from_landmark(landmark, panel, cov, yaw)
        assert np.allclose(position, [x, y], atol=1e-6)
        assert np.all(np.linalg.eigvalsh(pcov) > 0)


def test_panel_uncertainty_grows_with_distance():
    focal = 320 / math.tan(1.3962634 / 2)
    _, near = fm.panel_in_rover_frame(300, 120, 640, focal, 0.32, 0.20)   # ~1 m
    _, far = fm.panel_in_rover_frame(310, 30, 640, focal, 0.32, 0.20)     # ~4 m
    assert far[0, 0] > 100 * near[0, 0]          # sigma ~ Z^2, variance ~ Z^4
