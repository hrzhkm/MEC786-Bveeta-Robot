#!/usr/bin/env python3
"""E3: replay the bag through one SLAM method, save the map, log CPU time and trajectory.

usage: slam_eval.py cartographer|slam_toolbox BAG
"""
import bisect
import json
import math
import os
import subprocess
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

method, bag = sys.argv[1], sys.argv[2]
lib = os.path.join(os.environ['CONDA_PREFIX'], 'lib')
sim = ['--ros-args', '-p', 'use_sim_time:=true']
COMMANDS = {
    'cartographer': [
        [f'{lib}/cartographer_ros/cartographer_node',
         '-configuration_directory', 'src/bveeta_description/config',
         '-configuration_basename', 'bveeta_cartographer.lua', *sim],
        [f'{lib}/cartographer_ros/cartographer_occupancy_grid_node',
         '-resolution', '0.05', '-publish_period_sec', '1.0', *sim]],
    'slam_toolbox': [
        [f'{lib}/slam_toolbox/async_slam_toolbox_node', '--ros-args',
         '-r', '__node:=slam_toolbox', '--params-file', 'config/slam_toolbox_mapping.yaml']],
}


def usage(pids):
    """Total CPU seconds and resident memory in MB of the SLAM processes."""
    out = subprocess.run(['ps', '-o', 'time=,rss=', '-p', ','.join(map(str, pids))],
                         capture_output=True, text=True).stdout.split()
    cpu = 0.0
    for text in out[::2]:
        seconds = 0.0
        for part in text.split(':'):
            seconds = seconds * 60 + float(part)
        cpu += seconds
    return cpu, sum(map(int, out[1::2])) / 1024


rclpy.init()
node = Node('slam_eval', parameter_overrides=[Parameter('use_sim_time', value=True)])
buffer = Buffer()
TransformListener(buffer, node)
truth = []
node.create_subscription(Odometry, 'ground_truth', lambda m: truth.append(m), 50)

log = open(f'results/e3_{method}.log', 'w')
env = dict(os.environ)
if method == 'cartographer' and sys.platform == 'darwin':  # see tools/gflags_shim.cpp
    shim = os.path.abspath('build/gflags_shim.dylib')
    subprocess.run(['/usr/bin/clang++', '-std=c++17', '-dynamiclib', 'tools/gflags_shim.cpp', f'-L{lib}',
                    '-lgflags', f'-Wl,-rpath,{lib}', '-o', shim], check=True)
    env['DYLD_INSERT_LIBRARIES'] = shim
slam = [subprocess.Popen(c, stdout=log, stderr=log, env=env) for c in COMMANDS[method]]
pids = [p.pid for p in slam]
time.sleep(3)
player = subprocess.Popen(['ros2', 'bag', 'play', bag, '--clock', '100'], stdout=log, stderr=log,
                          stdin=subprocess.DEVNULL)
poses, memory, begin, next_sample = {}, 0.0, time.time(), 0.0
cpu0 = usage(pids)[0]
while player.poll() is None:
    rclpy.spin_once(node, timeout_sec=0.05)
    if time.time() > next_sample:
        next_sample = time.time() + 0.2
        try:  # newest pose for which both map -> odom and odom -> base_footprint are known
            t = buffer.lookup_transform('map', 'base_footprint', Time())
            p, q = t.transform.translation, t.transform.rotation
            poses[t.header.stamp.sec + t.header.stamp.nanosec * 1e-9] = (p.x, p.y, 2 * math.atan2(q.z, q.w))
            if len(poses) == 10:
                print('trajectory is being logged', flush=True)
        except TransformException:
            pass
        memory = max(memory, usage(pids)[1])
wall = time.time() - begin
cpu = usage(pids)[0] - cpu0
time.sleep(6)  # let the last map update go out
subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', f'maps/museum_{method}',
                '--ros-args', '-p', 'save_map_timeout:=20.0'], stdout=log, stderr=log)
for p in slam:
    p.terminate()
stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in truth]
rows = []
for stamp, pose in poses.items():
    i = bisect.bisect(stamps, stamp)
    if 0 < i < len(stamps) and stamps[i] - stamps[i - 1] < 0.1:  # ground truth is logged at 40 Hz or more
        p = truth[i].pose.pose.position
        rows.append((stamp, *pose, p.x, p.y))
with open(f'results/e3_{method}_trajectory.csv', 'w') as f:
    f.write('t,slam_x,slam_y,slam_yaw,true_x,true_y\n')
    f.writelines(','.join(f'{v:.4f}' for v in row) + '\n' for row in rows)
summary = {'method': method, 'bag_wall_s': round(wall, 1), 'cpu_s': round(cpu, 1),
           'cpu_percent_of_core': round(100 * cpu / wall, 1), 'peak_rss_mb': round(memory, 1)}
with open(f'results/e3_{method}_cpu.json', 'w') as f:
    json.dump(summary, f, indent=1)
print(summary)
