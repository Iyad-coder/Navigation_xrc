"""Geometry used by the LiDAR and camera sources of the EKF. No ROS in this file,
so it can be tested on its own (tests/test_fusion_math.py).

  LiDAR  : point-to-line ICP between two consecutive scans -> rover motion + covariance
  camera : the target panel as a landmark -> rover position + covariance
"""
import math

import numpy as np

# ── LiDAR scan matching ──────────────────────────────────────
MAX_RANGE = 8.0            # m, ignore returns further than this
MAX_NEIGHBOUR_GAP = 0.30   # m, two consecutive returns belong to the same wall
NORMAL_RADIUS = 0.15       # m, neighbours used to fit the wall through a point
NORMAL_MAX_STEPS = 15      # at most this many returns on each side
MAX_LINE_SPREAD = 0.02     # m, neighbours further than this from the fitted line: not a wall
MAX_MATCH_DIST = 0.25      # m, a point further than this from the reference is an outlier
MIN_MATCHES = 40
RANGE_SIGMA = 0.01         # m, floor on the LiDAR range noise (its resolution)
PRIOR_SIGMA = 0.02         # how far (m, rad) ICP may move the motion from its first guess
                           # in a direction the scan says nothing about


def scan_to_points(ranges, angle_min, angle_increment, range_min):
    """Polar scan -> points in the rover frame, with the wall normal at each point.

    Returns (points Nx2, normals Nx2). The normal comes from a line fitted to the
    neighbouring returns within NORMAL_RADIUS along the scan. Two neighbours are not
    enough: with 1 cm of range noise they give a normal that is off by tens of degrees,
    which makes a flat wall look like it constrains the motion along it. Points with no
    clean line through them (corners, isolated returns) are dropped.
    """
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r > range_min) & (r < MAX_RANGE)
    pts = np.column_stack((np.where(ok, r, 0.0) * np.cos(a), np.where(ok, r, 0.0) * np.sin(a)))

    # running sums over the neighbours of each point, to fit a line (PCA)
    n = ok.astype(float)
    s = pts * ok[:, None]
    sxx, sxy, syy = s[:, 0] * pts[:, 0], s[:, 0] * pts[:, 1], s[:, 1] * pts[:, 1]
    for direction in (1, -1):
        chain = ok.copy()                       # still on the same wall, k steps away
        last = pts
        for k in range(1, NORMAL_MAX_STEPS + 1):
            other = np.roll(pts, -direction * k, axis=0)
            chain &= np.roll(ok, -direction * k)
            chain &= np.linalg.norm(other - last, axis=1) < MAX_NEIGHBOUR_GAP
            chain &= np.linalg.norm(other - pts, axis=1) < NORMAL_RADIUS
            if not chain.any():
                break
            o = other * chain[:, None]
            n += chain
            s += o
            sxx += o[:, 0] * other[:, 0]
            sxy += o[:, 0] * other[:, 1]
            syy += o[:, 1] * other[:, 1]
            last = other
    ok &= n >= 3
    n = np.maximum(n, 1.0)
    mean = s / n[:, None]
    cxx, cxy, cyy = sxx / n - mean[:, 0] ** 2, sxy / n - mean[:, 0] * mean[:, 1], syy / n - mean[:, 1] ** 2
    theta = 0.5 * np.arctan2(2 * cxy, cxx - cyy)            # direction of the wall
    # spread of the neighbours across the wall: small if they really are on a line
    across = 0.5 * (cxx + cyy) - 0.5 * np.hypot(cxx - cyy, 2 * cxy)
    ok &= across < MAX_LINE_SPREAD ** 2
    normals = np.column_stack((-np.sin(theta), np.cos(theta)))
    return pts[ok], normals[ok]


def icp_point_to_line(ref_pts, ref_normals, cur_pts, guess=(0.0, 0.0, 0.0), iterations=15):
    """Motion of the rover between the reference scan and the current scan.

    Finds (dx, dy, dyaw), the pose of the current rover frame expressed in the reference
    rover frame, that puts the current points on the walls of the reference scan. The error
    of a point is its distance to the wall along the wall's normal (point-to-line), so
    sliding along a wall costs nothing: a straight corridor tells us nothing about the
    motion along it, and the covariance says so.

    `guess` is the motion predicted by the wheels. A weak prior keeps the result near it
    in the directions the scan cannot observe.

    Returns (motion (3,), covariance 3x3, number of matched points), or None.
    """
    if len(ref_pts) < MIN_MATCHES or len(cur_pts) < MIN_MATCHES:
        return None
    guess = np.asarray(guess, dtype=float)
    x = guess.copy()
    prior = np.eye(3) / PRIOR_SIGMA ** 2
    JtJ, sigma2, n = None, RANGE_SIGMA ** 2, 0
    for _ in range(iterations):
        c, s = math.cos(x[2]), math.sin(x[2])
        R = np.array([[c, -s], [s, c]])
        moved = cur_pts @ R.T + x[:2]
        d2 = ((moved[:, None, :] - ref_pts[None, :, :]) ** 2).sum(axis=2)
        nearest = d2.argmin(axis=1)
        keep = d2[np.arange(len(moved)), nearest] < MAX_MATCH_DIST ** 2
        n = int(keep.sum())
        if n < MIN_MATCHES:
            return None
        p, q, nrm = cur_pts[keep], ref_pts[nearest[keep]], ref_normals[nearest[keep]]
        residual = ((moved[keep] - q) * nrm).sum(axis=1)
        # d(R p)/dyaw = R [-py, px]
        dRp = np.column_stack((-p[:, 1], p[:, 0])) @ R.T
        J = np.column_stack((nrm[:, 0], nrm[:, 1], (nrm * dRp).sum(axis=1)))
        sigma2 = max(float(residual @ residual) / max(n - 3, 1), RANGE_SIGMA ** 2)
        JtJ = J.T @ J
        H = JtJ / sigma2 + prior
        step = np.linalg.solve(H, -(J.T @ residual) / sigma2 - prior @ (x - guess))
        x += step
        if np.abs(step).max() < 1e-5:
            break
    # Covariance from the scan alone, without the prior: a direction the scan does not
    # constrain gets a huge variance, so the EKF ignores the LiDAR in that direction.
    cov = np.linalg.inv(JtJ / sigma2 + np.eye(3) * 1e-3)
    x[2] = math.atan2(math.sin(x[2]), math.cos(x[2]))
    return x, cov, n


# ── Camera: the target panel as a landmark ───────────────────
PIXEL_SIGMA = 2.0          # px, error on the panel's edges in the image
YAW_SIGMA = 0.02           # rad, error on the heading used to place the measurement
LANDMARK_SIGMA = 0.05      # m, error on the landmark position itself


def panel_in_rover_frame(x_px, w_px, img_width, focal_px, panel_width, camera_offset):
    """Position of the panel in the rover frame and its covariance (pinhole camera).

    x_px, w_px: left edge and width of the panel's bounding box in the image.
    Depth comes from the apparent width, Z = L f / w, so its error grows with Z squared.
    """
    depth = panel_width * focal_px / w_px
    pixel_error = x_px + w_px / 2 - img_width / 2
    lateral = -depth * pixel_error / focal_px
    sigma_depth = depth ** 2 / (panel_width * focal_px) * PIXEL_SIGMA
    sigma_lateral = math.hypot(depth * PIXEL_SIGMA / focal_px,
                               sigma_depth * abs(pixel_error) / focal_px)
    position = np.array([camera_offset + depth, lateral])
    return position, np.diag([sigma_depth ** 2, sigma_lateral ** 2])


def rover_position_from_landmark(landmark, panel_rover, panel_cov, yaw):
    """Rover position in the odometry frame, knowing where the landmark is.

    landmark = rover + R(yaw) * panel_rover   =>   rover = landmark - R(yaw) * panel_rover
    """
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s], [s, c]])
    position = np.asarray(landmark) - R @ panel_rover
    # a heading error swings the measurement sideways, by (distance * error)
    swing = np.array([-panel_rover[1], panel_rover[0]]) * YAW_SIGMA
    cov = R @ (panel_cov + np.outer(swing, swing)) @ R.T + np.eye(2) * LANDMARK_SIGMA ** 2
    return position, cov
