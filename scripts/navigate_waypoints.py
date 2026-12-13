#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

def main():
    rclpy.init()
    navigator = BasicNavigator()

    # Menunggu Nav2 aktif sepenuhnya
    print("Menunggu Nav2 diaktifkan...")
    navigator.waitUntilNav2Active()

    # Senarai Waypoints
    waypoints = []

    # Waypoint 1
    wp1 = PoseStamped()
    wp1.header.frame_id = 'map'
    wp1.pose.position.x = 0.25
    wp1.pose.position.y = 5.11
    wp1.pose.orientation.w = 0.75
    waypoints.append(wp1)

    # Waypoint 2
    wp2 = PoseStamped()
    wp2.header.frame_id = 'map'
    wp2.pose.position.x = 0.0556
    wp2.pose.position.y = -6.852
    wp2.pose.orientation.w = 1.0
    waypoints.append(wp2)

    # Hantar waypoints ke Nav2
    print("\n[MULA] Memulakan navigasi waypoint...")
    navigator.followWaypoints(waypoints)

    current_wp_idx = 0

    # Gelung pemantauan status
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            # Jika current_waypoint bertambah, maksudnya waypoint sebelum ini telah dicapai
            if feedback.current_waypoint > current_wp_idx:
                print(f"--> Waypoint {current_wp_idx + 1} reached!")
                current_wp_idx = feedback.current_waypoint

    # Semak keputusan akhir navigasi
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        # Cetak waypoint terakhir apabila tugasan selesai
        print(f"--> Waypoint {len(waypoints)} reached!")
        print("\n==========================================")
        print("   SEMUA WAYPOINTS BERJAYA DICAPAI! 🎉")
        print("==========================================\n")
    else:
        print("\n[RALT] Navigasi waypoint gagal atau dibatalkan.")

    rclpy.shutdown()

if __name__ == '__main__':
    main()