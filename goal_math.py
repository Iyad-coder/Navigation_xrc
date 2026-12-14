"""Geometry of the Nav2 goal: from a sighting of the panel to the pose the rover must reach.

No ROS in this file, so it can be tested on its own (tests/test_goal_math.py).
"""
import math


def yaw_from_quaternion(x, y, z, w):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def quaternion_from_yaw(yaw):
    """(x, y, z, w) of a rotation about the vertical axis."""
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def panel_in_rover_frame(x_px, w_px, img_width, focal_px, panel_width, camera_offset):
    """Position (forward, left) of the panel in the rover frame, pinhole camera.

    x_px, w_px: left edge and width of the panel's bounding box in the image.
    The depth comes from the apparent width, Z = L f / w.
    """
    depth = panel_width * focal_px / w_px
    pixel_error = x_px + w_px / 2 - img_width / 2
    return camera_offset + depth, -depth * pixel_error / focal_px


def to_world(pose, point):
    """A point of the rover frame, expressed in the frame of `pose` (x, y, yaw)."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return x + c * point[0] - s * point[1], y + s * point[0] + c * point[1]


def standoff_goal(panel, seen_from, distance):
    """Pose (x, y, yaw) at `distance` from the panel, facing it.

    The camera gives the panel's position but not which way it faces, so the rover
    comes back to the side it saw the panel from: the goal is on the line between
    the place of the sighting and the panel.
    """
    dx, dy = panel[0] - seen_from[0], panel[1] - seen_from[1]
    reach = math.hypot(dx, dy)
    if reach < 1e-6:
        raise ValueError('the panel and the place it was seen from are the same point')
    return (panel[0] - distance * dx / reach,
            panel[1] - distance * dy / reach,
            math.atan2(dy, dx))
