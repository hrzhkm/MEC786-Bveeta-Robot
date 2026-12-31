#!/usr/bin/env python3
"""E4/E5: ten goals plus a waypoint route with Nav2, scored against Gazebo ground truth.

usage: nav_test.py LABEL REPEATS
"""
import csv
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter

GOALS = [(0.3, -7.2, -1.57), (-6.5, -7.0, 3.14), (-6.5, -1.0, 1.57), (-4.0, 4.8, 1.57),
         (-7.5, 8.8, 3.14), (0.0, 7.0, 0.0), (5.5, 9.0, 0.0), (5.5, 3.0, -1.57),
         (7.6, -7.3, 0.0), (0.0, 0.0, 0.0)]
# Same places as src/waypoint: Kitchen, Gallery, Wall, then back Home.
ROUTE = [(-5.874, -0.592, 0.0), (-6.508, -6.643, 0.0), (5.757, 7.870, 0.0), (0.0, 0.0, 0.0)]


class Tester(BasicNavigator):
    def __init__(self):
        super().__init__()
        self.set_parameters([Parameter('use_sim_time', value=True)])
        self.truth, self.length, self.time, self.track = None, 0.0, 0.0, []
        self.create_subscription(Odometry, 'ground_truth', self.on_truth, 10)

    def on_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if self.truth:
            self.length += math.hypot(p.x - self.truth[0], p.y - self.truth[1])
        self.truth = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.track or math.hypot(p.x - self.track[-1][0], p.y - self.track[-1][1]) > 0.05:
            self.track.append((p.x, p.y))

    def pose(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def finish(self, limit):
        """Wait for the running task, then return (succeeded, seconds, metres, recoveries)."""
        t0, s0, recoveries = self.time, self.length, 0
        while not self.isTaskComplete():
            recoveries = max(recoveries, getattr(self.getFeedback(), 'number_of_recoveries', 0))
            if self.time - t0 > limit:
                self.cancelTask()
                limit = math.inf
        ok = self.getResult() == TaskResult.SUCCEEDED
        seconds, metres = self.time - t0, self.length - s0
        end = self.time + 1.0
        while self.time < end:  # let the robot settle before measuring
            rclpy.spin_once(self)
        return ok, seconds, metres, recoveries


label, repeats = sys.argv[1], int(sys.argv[2])
rclpy.init()
nav = Tester()
nav.setInitialPose(nav.pose(0.0, 0.0, 0.0))
nav.waitUntilNav2Active()
with open(f'results/{label}_goals.csv', 'w') as f, open(f'results/{label}_route.csv', 'w') as g, \
        open(f'results/{label}_track.csv', 'w') as h:
    goals, route, track = csv.writer(f), csv.writer(g), csv.writer(h)
    goals.writerow(['run', 'goal', 'x', 'y', 'success', 'time_s', 'path_m', 'planned_m',
                    'err_pos_m', 'err_yaw_deg', 'recoveries'])
    route.writerow(['run', 'success', 'time_s', 'path_m', 'final_err_m'])
    track.writerow(['run', 'leg', 'x', 'y'])
    for run in range(1, repeats + 1):
        for i, (x, y, yaw) in enumerate(GOALS, 1):
            goal = nav.pose(x, y, yaw)
            path = nav.getPath(goal, goal, use_start=False)
            pts = [p.pose.position for p in path.poses] if path else []
            planned = sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(pts, pts[1:]))
            nav.track = []
            nav.goToPose(goal)
            ok, seconds, metres, recoveries = nav.finish(120.0)
            tx, ty, tyaw = nav.truth
            turn = math.degrees(math.remainder(tyaw - yaw, 2 * math.pi))
            row = [run, i, x, y, int(ok), f'{seconds:.2f}', f'{metres:.3f}', f'{planned:.3f}',
                   f'{math.hypot(tx - x, ty - y):.4f}', f'{turn:.2f}', recoveries]
            goals.writerow(row)
            track.writerows([run, i, f'{a:.3f}', f'{b:.3f}'] for a, b in nav.track)
            print(row, flush=True)
            f.flush(), h.flush()
        nav.track = []
        nav.followWaypoints([nav.pose(*p) for p in ROUTE])
        ok, seconds, metres, _ = nav.finish(300.0)
        ok = ok and not nav.result_future.result().result.missed_waypoints
        row = [run, int(ok), f'{seconds:.2f}', f'{metres:.3f}',
               f'{math.hypot(nav.truth[0] - ROUTE[-1][0], nav.truth[1] - ROUTE[-1][1]):.4f}']
        route.writerow(row)
        track.writerows([run, 'route', f'{a:.3f}', f'{b:.3f}'] for a, b in nav.track)
        print('route', row, flush=True)
        f.flush(), g.flush(), h.flush()
rclpy.shutdown()
