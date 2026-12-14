"""LiDAR odometry: rover velocity from two consecutive scans (scan matching).

The EKF cannot take raw distances, only poses and velocities. This node turns each
pair of scans into a velocity (vx, vy, yaw rate) with a covariance, on /lidar/odometry,
which robot_localization fuses as a second odometry source (odom1 in config/ekf.yaml).

The wheels' velocity is only the first guess of the matching. Where the scan cannot see
the motion (along a straight corridor), the covariance is huge and the EKF keeps the wheels.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from fusion_math import icp_point_to_line, scan_to_points

MAX_DT = 0.5               # s, scans further apart than this are not matched
MAX_SPEED = 1.5            # m/s, anything faster is a failed match (the rover does 0.5)
MAX_YAW_RATE = 3.0         # rad/s
MIN_VARIANCE = 5e-4        # (m/s)^2 and (rad/s)^2, never claim better than this
MAX_VARIANCE = 1e3


class LidarOdometry(Node):

    def __init__(self):
        super().__init__('lidar_odometry')
        self.ref = None                  # (time, points, normals) of the previous scan
        self.wheel = (0.0, 0.0)          # latest vx, yaw rate from the wheels
        self.pub = self.create_publisher(Odometry, '/lidar/odometry', 10)
        self.create_subscription(Odometry, '/wheel/odometry', self.wheel_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 5)

    def wheel_cb(self, msg):
        self.wheel = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def scan_cb(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        pts, normals = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min)
        ref, self.ref = self.ref, (t, pts, normals)
        if ref is None:
            return
        dt = t - ref[0]
        if not 0.0 < dt < MAX_DT:
            return
        guess = (self.wheel[0] * dt, 0.0, self.wheel[1] * dt)
        result = icp_point_to_line(ref[1], ref[2], pts, guess)
        if result is None:
            self.get_logger().warn('scan matching failed', throttle_duration_sec=2.0)
            return
        (dx, dy, dyaw), cov, _ = result
        # the displacement is expressed in the previous rover frame: turn it by half
        # the rotation to get the velocity in the rover's own frame
        c, s = math.cos(-dyaw / 2), math.sin(-dyaw / 2)
        vx, vy, wz = (c * dx - s * dy) / dt, (s * dx + c * dy) / dt, dyaw / dt
        if math.hypot(vx, vy) > MAX_SPEED or abs(wz) > MAX_YAW_RATE:
            return
        cov = np.clip(cov / dt ** 2, -MAX_VARIANCE, MAX_VARIANCE)
        cov[np.diag_indices(3)] = np.clip(np.diag(cov), MIN_VARIANCE, MAX_VARIANCE)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'my_robot/odom'
        out.child_frame_id = 'my_robot/chassis'
        out.twist.twist.linear.x = float(vx)
        out.twist.twist.linear.y = float(vy)
        out.twist.twist.angular.z = float(wz)
        full = [0.0] * 36
        for i, a in enumerate((0, 1, 5)):          # vx, vy, yaw rate in the 6x6 matrix
            for j, b in enumerate((0, 1, 5)):
                full[6 * a + b] = float(cov[i, j])
        out.twist.covariance = full
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(LidarOdometry())


if __name__ == '__main__':
    main()
