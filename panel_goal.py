"""Finds the target panel with the camera and hands it to Nav2 as a goal.

State machine:  SEARCH -> ALIGN -> LOCATE -> NAVIGATE -> ARRIVED (or FAILED)

  SEARCH    turn on the spot until the camera sees the panel
  ALIGN     centre the panel in the image: the distance from its apparent width is
            only right when the camera looks straight at it
  LOCATE    stand still, average a few sightings to place the panel in the map frame
  NAVIGATE  send Nav2 a NavigateToPose goal 0.75 m in front of the panel; Nav2 plans
            the path on its costmap, follows it and recovers if the rover gets stuck

This node replaces autonomous_nav_hsv.py when Nav2 is used: it keeps the perception
and leaves path planning and obstacle avoidance to Nav2.
"""
import math

import cv2
import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from goal_math import (panel_in_rover_frame, quaternion_from_yaw, standoff_goal, to_world,
                       yaw_from_quaternion)

MAP_FRAME = 'map'
BASE_FRAME = 'my_robot/chassis'

# same detection as autonomous_nav_hsv.py
HSV_LOW = (2, 120, 90)
HSV_HIGH = (22, 255, 255)
MIN_AREA_PX = 60
PANEL_WIDTH = 0.32                      # m
IMG_WIDTH = 640
FOCAL_PX = (IMG_WIDTH / 2) / math.tan(1.3962634 / 2)
CAMERA_OFFSET = 0.20                    # camera is 20 cm ahead of the chassis centre

SEARCH_SPEED = 0.5                      # rad/s
KP_PIXEL = 0.004                        # rad/s per pixel of error, as in autonomous_nav_hsv.py
MAX_ANGULAR = 0.9                       # rad/s
CENTER_TOLERANCE = 25                   # px
SETTLE_TIME = 1.0                       # s standing still before the sightings count
LOST_TIME = 3.0                         # s without seeing the panel: search again
SAMPLES = 10                            # sightings averaged to place the panel
ARRIVE_DISTANCE = 0.75                  # m, chassis centre to panel


class PanelGoal(Node):

    def __init__(self):
        super().__init__('panel_goal')
        self.bridge = CvBridge()
        self.state = 'SEARCH'
        self.pixel_error = None          # panel centre minus image centre, px
        self.seen_time = None            # last time the panel was in the image
        self.sighting = None             # latest (forward, left) of the panel in the rover frame
        self.stopped_at = None
        self.samples = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.cmd_pub = self.create_publisher(Twist, '/model/my_robot/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/nav/state', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/nav/goal', 1)
        self.create_subscription(Image, '/camera/image', self.image_cb, 2)
        self.create_timer(0.1, self.control_loop)
        self.get_logger().info('state: SEARCH')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, new_state):
        if new_state != self.state:
            self.state = new_state
            self.get_logger().info(f'state: {new_state}')

    # ── Perception ───────────────────────────────────────────
    def image_cb(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        mask = cv2.inRange(cv2.cvtColor(frame, cv2.COLOR_BGR2HSV), HSV_LOW, HSV_HIGH)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return
        best = max(contours, key=cv2.contourArea)
        if cv2.contourArea(best) < MIN_AREA_PX:
            return
        x, _, w, _ = cv2.boundingRect(best)
        self.pixel_error = x + w / 2 - IMG_WIDTH / 2
        self.seen_time = self.now()
        if x <= 1 or x + w >= IMG_WIDTH - 1:
            return                       # cut by the edge of the image: the width is wrong
        self.sighting = panel_in_rover_frame(x, w, IMG_WIDTH, FOCAL_PX, PANEL_WIDTH, CAMERA_OFFSET)
        if self.state == 'LOCATE' and self.now() - self.stopped_at > SETTLE_TIME:
            pose = self.rover_in_map()
            if pose is not None:
                self.samples.append((to_world(pose, self.sighting), pose[:2]))

    def rover_in_map(self):
        """(x, y, yaw) of the rover in the map frame, or None while SLAM is not up."""
        try:
            t = self.tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    # ── Control loop, 10 Hz ──────────────────────────────────
    def control_loop(self):
        self.state_pub.publish(String(data=self.state))
        since_seen = math.inf if self.seen_time is None else self.now() - self.seen_time
        if self.state == 'SEARCH':
            cmd = Twist()
            if since_seen < 0.3:
                self.set_state('ALIGN')
            else:
                cmd.angular.z = SEARCH_SPEED
            self.cmd_pub.publish(cmd)

        elif self.state == 'ALIGN':
            cmd = Twist()
            if since_seen > LOST_TIME:
                self.set_state('SEARCH')
            elif since_seen < 0.3 and abs(self.pixel_error) < CENTER_TOLERANCE:
                self.stopped_at = self.now()
                self.samples = []
                self.set_state('LOCATE')
            elif since_seen < 0.3:
                cmd.angular.z = float(np.clip(-KP_PIXEL * self.pixel_error,
                                              -MAX_ANGULAR, MAX_ANGULAR))
            self.cmd_pub.publish(cmd)

        elif self.state == 'LOCATE':
            self.cmd_pub.publish(Twist())
            if since_seen > LOST_TIME:
                self.set_state('SEARCH')
            elif len(self.samples) >= SAMPLES and self.nav.server_is_ready():
                self.send_goal()
        # NAVIGATE, ARRIVED, FAILED: Nav2 owns cmd_vel, publish nothing

    # ── Nav2 ─────────────────────────────────────────────────
    def send_goal(self):
        panel = np.mean([s[0] for s in self.samples], axis=0)
        seen_from = np.mean([s[1] for s in self.samples], axis=0)
        x, y, yaw = standoff_goal(panel, seen_from, ARRIVE_DISTANCE)

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = MAP_FRAME
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        q = goal.pose.pose.orientation
        q.x, q.y, q.z, q.w = quaternion_from_yaw(yaw)
        self.goal_pub.publish(goal.pose)
        self.get_logger().info(
            f'panel at x={panel[0]:.2f} y={panel[1]:.2f}, goal x={x:.2f} y={y:.2f} yaw={yaw:.2f}')
        self.set_state('NAVIGATE')
        future = self.nav.send_goal_async(goal, feedback_callback=self.feedback_cb)
        future.add_done_callback(self.accepted_cb)

    def accepted_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error('Nav2 rejected the goal')
            self.set_state('FAILED')
            return
        handle.get_result_async().add_done_callback(self.result_cb)

    def feedback_cb(self, msg):
        self.get_logger().info(f'{msg.feedback.distance_remaining:.2f} m to go',
                               throttle_duration_sec=2.0)

    def result_cb(self, future):
        if future.result().status == GoalStatus.STATUS_SUCCEEDED:
            self.set_state('ARRIVED')
        else:
            self.get_logger().error(f'Nav2 gave up (status {future.result().status})')
            self.set_state('FAILED')


def main(args=None):
    rclpy.init(args=args)
    node = PanelGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()


if __name__ == '__main__':
    main()
