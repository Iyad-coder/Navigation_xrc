"""Tests of the goal geometry. Run:  python3 -m pytest tests/  (no ROS needed)"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import goal_math as gm

FOCAL = 320 / math.tan(1.3962634 / 2)      # 640 px wide, 80 degree field of view
PANEL = (3.99, 0.0)                        # target_world.sdf


def box_of_panel(rover):
    """Bounding box (left edge, width) the camera gets of the panel from pose (x, y, yaw)."""
    x, y, yaw = rover
    c, s = math.cos(yaw), math.sin(yaw)
    forward = c * (PANEL[0] - x) + s * (PANEL[1] - y) - 0.20
    left = -s * (PANEL[0] - x) + c * (PANEL[1] - y)
    width = 0.32 * FOCAL / forward
    centre = 320 - FOCAL * left / forward
    return centre - width / 2, width


@pytest.mark.parametrize('rover', [(0.0, 0.0, 0.0), (1.0, -0.4, 0.25), (2.5, 0.2, -0.15)])
def test_sighting_places_the_panel(rover):
    x_px, w_px = box_of_panel(rover)
    seen = gm.panel_in_rover_frame(x_px, w_px, 640, FOCAL, 0.32, 0.20)
    assert gm.to_world(rover, seen) == pytest.approx(PANEL, abs=1e-6)


def test_goal_from_the_start_position():
    x, y, yaw = gm.standoff_goal(PANEL, (0.0, 0.0), 0.75)
    assert (x, y, yaw) == pytest.approx((3.24, 0.0, 0.0))


def test_goal_is_at_the_right_distance_and_faces_the_panel():
    for seen_from in [(0.0, 0.0), (1.0, -2.0), (5.0, 0.3), (3.99, -2.5)]:
        x, y, yaw = gm.standoff_goal(PANEL, seen_from, 0.75)
        assert math.hypot(PANEL[0] - x, PANEL[1] - y) == pytest.approx(0.75)
        assert math.atan2(PANEL[1] - y, PANEL[0] - x) == pytest.approx(yaw)
        # the goal is between the place of the sighting and the panel
        assert math.hypot(x - seen_from[0], y - seen_from[1]) < math.hypot(
            PANEL[0] - seen_from[0], PANEL[1] - seen_from[1])


def test_goal_needs_two_different_points():
    with pytest.raises(ValueError):
        gm.standoff_goal(PANEL, PANEL, 0.75)


def test_quaternion_round_trip():
    for yaw in (-3.0, -1.2, 0.0, 0.7, 3.1):
        assert gm.yaw_from_quaternion(*gm.quaternion_from_yaw(yaw)) == pytest.approx(yaw)
