#!/usr/bin/env python3
"""E3: drive one repeatable tour of the museum while a rosbag records.

The tour follows ground truth so it is identical every time; SLAM never sees ground truth.
It goes round the central block and ends in the start room, which gives the loop closure.
"""
import rclpy
from robot import Robot

ROUTE = [(0.3, -3.5), (0.3, -7.2), (-3.5, -7.5), (-7.3, -7.0), (-7.0, -4.2), (-3.6, -4.2),
         (-3.8, -1.2), (-7.0, -1.0), (-4.0, 0.0), (-3.7, 4.8), (-7.5, 5.2), (-4.0, 5.2),
         (-4.0, 8.8), (-7.5, 8.8), (-4.0, 9.2), (0.0, 7.0), (5.5, 9.0), (5.5, 3.0),
         (8.3, 2.0), (5.5, 1.5), (5.0, -2.5), (8.3, -3.0), (7.6, -7.3), (3.5, -7.5),
         (0.3, -7.2), (0.3, -3.5), (0.0, 0.0)]

if __name__ == '__main__':
    rclpy.init()
    r = Robot()
    start = dict(r.path)
    t0 = r.time
    r.follow(ROUTE, 0.35)
    print(f"tour: {r.path['truth'] - start['truth']:.1f} m in {r.time - t0:.0f} s, "
          f"end truth {r.pose['truth']}, end odom {r.pose['odom']}")
