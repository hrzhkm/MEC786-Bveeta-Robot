#!/usr/bin/env python3
import os
import subprocess
import time

# --- TETAPAN ROBOT & PAJEK ---
ROBOT_IP = "192.168.68.129"
ROBOT_USER = "ubuntu"
ROS_SETUP = "source /opt/ros/humble/setup.bash && source ~/bveeta_ws/install/setup.bash"

# Laluan fail mengikut gambar screenshot anda
MAP_PATH = "$HOME/map.yaml"
PARAMS_PATH = "$HOME/bveeta_ws/config/bveeta_nav2_params.yaml"

PIPELINE_STEPS = [
    {
        "title": "1. Motor Base Driver (Robot)",
        "cmd": f"ssh -t {ROBOT_USER}@{ROBOT_IP} '{ROS_SETUP} && ros2 launch motor_bridge_pkg motor_bridge_launch.py'",
        "delay": 2,
    },
    {
        "title": "2. YDLIDAR Driver (Robot)",
        "cmd": f"ssh -t {ROBOT_USER}@{ROBOT_IP} '{ROS_SETUP} && ros2 launch ydlidar_ros2_driver ydlidar_launch.py'",
        "delay": 3,
    },
    {
        "title": "3. Nav2 Navigation Stack",
        "cmd": f"ros2 launch nav2_bringup bringup_launch.py use_sim_time:=false map:={MAP_PATH} params_file:={PARAMS_PATH}",
        "delay": 5,
    },
    {
        "title": "4. RViz Visualization",
        "cmd": "rviz2 -d $(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_default_view.rviz",
        "delay": 0,
    },
]


def launch_pipeline():
    print("=== Memulakan Automated Nav2 Pipeline ===")

    for step in PIPELINE_STEPS:
        print(f"LANCAR: {step['title']}...")

        # Buka tetingkap terminal baharu untuk setiap langkah
        subprocess.Popen([
            "gnome-terminal",
            "--title",
            step["title"],
            "--",
            "bash",
            "-c",
            f"{step['cmd']}; exec bash",
        ])

        if step["delay"] > 0:
            time.sleep(step["delay"])

    print("\nSemua terminal telah berjaya dilancarkan.")


if __name__ == "__main__":
    launch_pipeline()