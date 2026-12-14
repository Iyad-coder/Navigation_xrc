"""Camera as a position sensor: the target panel is a landmark.

The first time the panel is seen, its position in the odometry frame is recorded.
The panel does not move, so every later sighting gives the rover's position:

    rover = landmark - R(yaw) * (panel seen from the rover)

That position goes to the EKF as pose0 (config/ekf.yaml), with a covariance that grows
with the distance to the panel. It is the only absolute measurement in the filter:
wheels, IMU and LiDAR all measure motion, so their errors add up; this one does not.
"""
import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image

from fusion_math import panel_in_rover_frame, rover_position_from_landmark

# same detection as autonomous_nav_hsv.py
HSV_LOW = (2, 120, 90)
HSV_HIGH = (22, 255, 255)
MIN_AREA_PX = 60
PANEL_WIDTH = 0.32                      # m, the panel is a 0.32 m square
IMG_WIDTH = 640
FOCAL_PX = (IMG_WIDTH / 2) / math.tan(1.3962634 / 2)
CAMERA_OFFSET = 0.20                    # camera is 20 cm ahead of the chassis centre

IMG_HEIGHT = 480
PANEL_TOP = 0.41                        # m, height of the panel's top edge above the ground
CAMERA_HEIGHT = 0.11                    # m, height of the camera above the ground

MIN_WIDTH_PX = 12                       # further than ~10 m: too small to measure
MAX_DEPTH_MISMATCH = 0.04               # the two depth estimates must agree this well
LANDMARK_SAMPLES = 10                   # sightings averaged to place the landmark


class CameraLandmark(Node):

    def __init__(self):
        super().__init__('camera_landmark')
        self.bridge = CvBridge()
        self.pose = None                 # x, y, yaw from the EKF
        self.samples = []
        self.landmark = None
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/camera/landmark_pose', 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_cb, 10)
        self.create_subscription(Image, '/camera/image', self.image_cb, 2)

    def odom_cb(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)

    def detect(self, frame):
        """Bounding box (x, w) of the panel, or None if it cannot be measured.

        The depth comes from the panel's apparent width, which is only right when the panel
        is seen face on and whole. Seen at an angle, or with a wall hiding one side, it looks
        narrower and therefore further away. The top edge gives a second depth that does not
        depend on the width (the low walls of the maze never hide it). The sighting is used
        only if the two agree.
        """
        mask = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), HSV_LOW, HSV_HIGH)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        best = max(contours, key=cv2.contourArea)
        if cv2.contourArea(best) < MIN_AREA_PX:
            return None
        x, y, w, _ = cv2.boundingRect(best)
        if x <= 1 or x + w >= IMG_WIDTH - 1 or w < MIN_WIDTH_PX or y <= 1 or y >= IMG_HEIGHT / 2:
            return None
        depth_width = PANEL_WIDTH * FOCAL_PX / w
        depth_top = (PANEL_TOP - CAMERA_HEIGHT) * FOCAL_PX / (IMG_HEIGHT / 2 - y)
        if abs(depth_width / depth_top - 1.0) > MAX_DEPTH_MISMATCH:
            return None
        return x, w

    def image_cb(self, msg):
        if self.pose is None:
            return
        box = self.detect(self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'))
        if box is None:
            return
        panel, panel_cov = panel_in_rover_frame(box[0], box[1], IMG_WIDTH, FOCAL_PX,
                                                PANEL_WIDTH, CAMERA_OFFSET)
        px, py, yaw = self.pose

        if self.landmark is None:
            c, s = math.cos(yaw), math.sin(yaw)
            self.samples.append((px + c * panel[0] - s * panel[1], py + s * panel[0] + c * panel[1]))
            if len(self.samples) == LANDMARK_SAMPLES:
                self.landmark = np.mean(self.samples, axis=0)
                self.get_logger().info(
                    f'landmark placed at x={self.landmark[0]:.2f} y={self.landmark[1]:.2f}')
            return

        position, cov = rover_position_from_landmark(self.landmark, panel, panel_cov, yaw)
        out = PoseWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'my_robot/odom'
        out.pose.pose.position.x = float(position[0])
        out.pose.pose.position.y = float(position[1])
        out.pose.pose.orientation.w = 1.0
        full = [0.0] * 36
        full[0], full[1], full[6], full[7] = (float(v) for v in cov.ravel())
        out.pose.covariance = full
        self.pub.publish(out)


def main():
    rclpy.init()
    rclpy.spin(CameraLandmark())


if __name__ == '__main__':
    main()
