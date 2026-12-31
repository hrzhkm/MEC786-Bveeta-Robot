"""Shared helper: drive the simulated robot using odometry or ground-truth pose."""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(pose, origin):
    """Express pose (x, y, yaw) in the frame of origin."""
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - origin[2])


class Robot(Node):
    def __init__(self):
        super().__init__('assignment1_driver')
        self.pose = {'odom': None, 'truth': None}
        self.turned = {'odom': 0.0, 'truth': 0.0}
        self.path = {'odom': 0.0, 'truth': 0.0}
        self.time = 0.0
        self.log = None
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(Odometry, 'odom', lambda m: self.update('odom', m), 10)
        self.create_subscription(Odometry, 'ground_truth', lambda m: self.update('truth', m), 10)
        while None in self.pose.values():
            rclpy.spin_once(self)

    def update(self, source, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        new = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        old = self.pose[source]
        if old:
            self.turned[source] += wrap(new[2] - old[2])
            self.path[source] += math.hypot(new[0] - old[0], new[1] - old[1])
        self.pose[source] = new
        self.time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.log is not None:
            self.log.append((self.time, source, *new))

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.cmd.publish(msg)
        rclpy.spin_once(self)

    def stop(self, seconds=1.0):
        end = self.time + seconds
        while self.time < end:
            self.send()

    def turn_to(self, yaw, source='odom', w_max=0.6):
        while abs(error := wrap(yaw - self.pose[source][2])) > 0.004:
            self.send(0.0, math.copysign(min(w_max, max(0.03, 2.0 * abs(error))), error))
        self.stop(0.5)

    def straight(self, distance, v, source='odom'):
        start = self.pose[source]
        while (left := distance - relative(self.pose[source], start)[0]) > 0.002:
            _, y, yaw = relative(self.pose[source], start)
            self.send(min(v, max(0.02, 2.0 * left)), -2.0 * y - 2.0 * yaw)
        self.stop(0.5)

    def follow(self, points, v, source='truth', lookahead=0.35, w_max=1.0):
        """Visit points in order, slowing down when the heading error is large."""
        for i, (x, y) in enumerate(points):
            last = i == len(points) - 1
            while True:
                px, py, yaw = self.pose[source]
                dist = math.hypot(x - px, y - py)
                if dist < (0.05 if last else lookahead):
                    break
                error = wrap(math.atan2(y - py, x - px) - yaw)
                w = max(-w_max, min(w_max, 2.0 * error))
                self.send(v * max(0.0, math.cos(error)) ** 3 * min(1.0, 2 * dist + 0.1), w)
        self.stop(0.5)
