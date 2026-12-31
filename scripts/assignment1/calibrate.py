#!/usr/bin/env python3
"""Spin and drive straight; compare encoder odometry with ground truth to calibrate L and R."""
import json
import math
import sys

import rclpy
from robot import Robot

rclpy.init()
r = Robot()
separation = float(sys.argv[1])
result = {'separation_used': separation}
for name, w in (('ccw', 0.5), ('cw', -0.5)):
    r.stop()
    a = dict(r.turned)
    while abs(r.turned['odom'] - a['odom']) < 4 * math.pi:
        r.send(0.0, w)
    r.stop()
    odom, truth = r.turned['odom'] - a['odom'], r.turned['truth'] - a['truth']
    result[name] = {'odom_rad': odom, 'truth_rad': truth, 'effective_L': separation * odom / truth}
r.turn_to(0.0, 'truth')
a = dict(r.path)
r.straight(1.5, 0.2)
result['straight'] = {'odom_m': r.path['odom'] - a['odom'], 'truth_m': r.path['truth'] - a['truth']}
print(json.dumps(result, indent=1))
