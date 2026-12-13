#!/usr/bin/env python3
import os
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

def voice(text):
    """Pengganti sound_play ROS 1 menggunakan espeak Linux TTS."""
    print(f"[VOICE]: {text}")
    # Menjalankan arahan espeak dalam latar belakang
    os.system(f'espeak "{text}" 2>/dev/null &')

def movebase_client(navigator, x, y, w, z):
    """Menghantar sasaran kedudukan (Goal Pose) ke Nav2 Action Server."""
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()

    goal_pose.pose.position.x = float(x)
    goal_pose.pose.position.y = float(y)
    goal_pose.pose.orientation.w = float(w)
    goal_pose.pose.orientation.z = float(z)

    # Hantar goal ke Nav2
    navigator.goToPose(goal_pose)

    # Tunggu sehingga pergerakan selesai
    while not navigator.isTaskComplete():
        pass

    # Semak keputusan pergerakan
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        return True
    else:
        return False

def main():
    rclpy.init()
    navigator = BasicNavigator()

    print("Menunggu Nav2 diaktifkan...")
    navigator.waitUntilNav2Active()

    try:
        # Goal 1 Execution
        voice("Moving to goal one")
        result1 = movebase_client(navigator, 0.2488, 5.1160, 0.75788, 0.65239)
        if result1:
            print("Goal1 execution done!")
            voice("Goal one reached")

        # Goal 2 Execution
        voice("Moving to goal two")
        result2 = movebase_client(navigator, 0.05568, -6.8525, 0.9999882, 0.004841)
        if result2:
            print("Goal2 execution done!")
            voice("Goal two reached")

    except KeyboardInterrupt:
        print("Navigation test finished.")

    rclpy.shutdown()

if __name__ == '__main__':
    main()