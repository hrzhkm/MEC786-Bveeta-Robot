#!/usr/bin/env python3
"""E2: 2 m x 2 m square on encoder odometry; end-pose error against Gazebo ground truth.

usage: square_test.py LABEL SPEED REPEATS
"""
import csv
import math
import sys

import rclpy
from robot import Robot, relative, wrap

label, speed, repeats = sys.argv[1], float(sys.argv[2]), int(sys.argv[3])
rclpy.init()
r = Robot()
for run in range(1, repeats + 1):
    # Go back to the start pose on ground truth so every run begins at the same place.
    if math.hypot(*r.pose['truth'][:2]) > 0.05:
        r.follow([(0.0, 0.0)], 0.2)
    r.turn_to(0.0, 'truth')
    r.stop(1.0)
    start, t0, r.log = dict(r.pose), r.time, []
    heading = start['odom'][2]
    for side in range(4):  # clockwise, the free space is on the right
        r.straight(2.0, speed)
        heading = wrap(heading - math.pi / 2)
        r.turn_to(heading)
    r.stop(1.0)
    log, r.log, duration = r.log, None, r.time - t0
    odom, truth = (relative(r.pose[s], start[s]) for s in ('odom', 'truth'))
    ex, ey, eyaw = odom[0] - truth[0], odom[1] - truth[1], wrap(odom[2] - truth[2])
    row = [label, speed, run, *(f'{v:.4f}' for v in (
        *odom, *truth, ex, ey, math.hypot(ex, ey), math.degrees(eyaw), duration))]
    with open(f'results/e2_{label}_{speed}.csv', 'a' if run > 1 else 'w') as f:
        if run == 1:
            f.write('label,speed,run,odom_x,odom_y,odom_yaw,true_x,true_y,true_yaw,'
                    'err_x,err_y,err_pos_m,err_yaw_deg,duration_s\n')
        f.write(','.join(map(str, row)) + '\n')
    with open(f'results/e2_{label}_{speed}_run{run}_path.csv', 'w') as f:
        out = csv.writer(f)
        out.writerow(['source', 'x', 'y'])
        for _, source, *pose in log[::10]:
            x, y, _ = relative(pose, start[source])
            out.writerow([source, f'{x:.4f}', f'{y:.4f}'])
    print(row, flush=True)
