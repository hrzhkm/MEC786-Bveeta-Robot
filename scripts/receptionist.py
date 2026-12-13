#!/usr/bin/env python3
import os
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


def voice(text: str):
    """
    Lightweight speech synthesis helper for Ubuntu 22.04.
    Requires 'espeak' installed: sudo apt install espeak
    """
    # Runs non-blocking using background ampersand
    os.system(f'espeak "{text}" &')


class ReceptionistNode(Node):

    def __init__(self):
        super().__init__('receptionist')

        # Allow action callbacks and subscriber callbacks to execute concurrently
        self.callback_group = ReentrantCallbackGroup()

        # Speech recognition subscriber
        self.speech_sub = self.create_subscription(
            String,
            '/speech_recognition/final_result',
            self.speech_callback,
            10,
            callback_group=self.callback_group
        )

        # Nav2 Action Client (replaces ROS 1 move_base)
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose',
            callback_group=self.callback_group
        )

        self.is_navigating = False
        self.get_logger().info('Receptionist node initialized and listening for voice commands.')

    def speech_callback(self, msg: String):
        talk = msg.data.lower()
        self.get_logger().info(f'Heard speech: "{talk}"')

        if self.is_navigating:
            self.get_logger().warn('Robot is currently executing a navigation goal. Command ignored.')
            return

        if "laboratory" in talk:
            self.get_logger().info("Command matched: Move to laboratory")
            voice("Moving to laboratory")
            self.send_nav_goal(x=-4.14, y=2.3, w=0.98, z=-0.17, location_name="laboratory")

        elif "office" in talk:
            self.get_logger().info("Command matched: Move to office")
            voice("Moving to office")
            self.send_nav_goal(x=-3.63, y=-1.3, w=0.21, z=0.978, location_name="office")

    def send_nav_goal(self, x: float, y: float, w: float, z: float, location_name: str):
        # Wait for Nav2 action server
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Nav2 action server (navigate_to_pose) unavailable!')
            voice('Navigation system is offline')
            return

        # Construct Nav2 Pose Goal
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        goal_msg.pose.pose.orientation.w = w
        goal_msg.pose.pose.orientation.z = z

        self.is_navigating = True

        # Send goal asynchronously
        send_goal_future = self.nav_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(
            lambda future: self.goal_response_callback(future, location_name)
        )

    def goal_response_callback(self, future, location_name: str):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error(f'Goal for {location_name} was rejected by Nav2!')
            voice(f'Goal for {location_name} was rejected')
            self.is_navigating = False
            return

        self.get_logger().info(f'Goal for {location_name} accepted. Navigating...')
        
        # Request result asynchronously
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda future: self.get_result_callback(future, location_name)
        )

    def get_result_callback(self, future, location_name: str):
        result = future.result()
        self.is_navigating = False

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f'Goal execution done for {location_name}!')
            voice(f'Reached {location_name}')
        else:
            self.get_logger().warn(f'Navigation to {location_name} failed with status code: {result.status}')
            voice(f'Failed to reach {location_name}')


def main(args=None):
    rclpy.init(args=args)
    node = ReceptionistNode()
    
    # Use MultiThreadedExecutor to handle callbacks independently without blocking
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()