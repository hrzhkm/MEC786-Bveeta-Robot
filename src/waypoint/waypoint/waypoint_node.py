#!/usr/bin/env python3
import math
import re
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.msg import SpeedLimit
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import String


SPEED_MPS = 0.40  # Set navigation speed limit here: greater than 0, up to 0.40 m/s.


def distance_between(start, end):
    return math.hypot(end.x - start.x, end.y - start.y)


def validate_speed(speed):
    # shortcut: bound matches this robot's YAML, update if its controller limit changes.
    if not math.isfinite(speed) or not 0.0 < speed <= 0.40:
        raise ValueError('SPEED_MPS must be greater than 0 and at most 0.40 m/s')
    return speed


def listen_for_waypoints(navigator, goals):
    speech = navigator.create_publisher(String, '/speech_synthesis/text', 10)
    destination = None
    last_announced = None
    ignore_repeat_until = 0.0

    def hear(message):
        nonlocal destination
        words = re.findall(r"[a-z]+(?:['’][a-z]+)?", message.data.lower())
        if words[:2] == ['moving', 'to'] or {
            'no', 'not', 'never', 'dont', "don't", 'don’t',
        }.intersection(words):
            return
        matches = goals.keys() & words
        if len(matches) != 1:
            return
        candidate = matches.pop()
        if candidate == last_announced and time.monotonic() < ignore_repeat_until:
            return
        if destination is not None:
            navigator.get_logger().info('Finish the current goal before requesting another.')
        elif speech.get_subscription_count() == 0:
            navigator.get_logger().warn('Start the speech synthesis node and repeat the command.')
        else:
            destination = candidate

    navigator.create_subscription(String, '/speech_recognition/text', hear, 10)
    navigator.get_logger().info('Voice navigation ready. Say Home, Kitchen, Gallery, or Wall.')
    while rclpy.ok():
        rclpy.spin_once(navigator, timeout_sec=0.1)
        if destination is None:
            continue

        pose = goals[destination]
        pose.header.stamp = navigator.get_clock().now().to_msg()
        # Keep the destination set while Nav2 spins so other requests cannot interrupt it.
        if navigator.goToPose(pose):
            # shortcut: a short same-goal guard covers speaker echo; use echo cancellation if it persists.
            last_announced = destination
            ignore_repeat_until = time.monotonic() + 5.0
            speech.publish(String(data=f'Moving to {destination.title()}'))
            while rclpy.ok() and not navigator.isTaskComplete():
                pass
            if rclpy.ok():
                result = navigator.getResult()
                navigator.get_logger().info(f'{destination.title()}: {result.name}')
        else:
            navigator.get_logger().warn(f'Nav2 rejected the goal for {destination.title()}.')
        destination = None


def main():
    rclpy.init()

    navigator = BasicNavigator()
    voice_mode = navigator.declare_parameter('voice_mode', False).value
    try:
        speed = validate_speed(SPEED_MPS)
    except ValueError as error:
        navigator.get_logger().error(str(error))
        navigator.destroy_node()
        rclpy.shutdown()
        return

    latest_pose = None
    pose_received_at = 0.0

    def receive_pose(message):
        nonlocal latest_pose, pose_received_at
        if message.header.frame_id == 'map':
            latest_pose = message.pose.pose.position
            pose_received_at = time.monotonic()

    navigator.create_subscription(
        PoseWithCovarianceStamped, 'amcl_pose', receive_pose,
        qos_profile_sensor_data)
    speed_publisher = navigator.create_publisher(SpeedLimit, 'speed_limit', 10)

    # wait for nav2 to fully activate
    navigator.waitUntilNav2Active()

    # Define Waypoint Goals
    goal_poses = []

    # Waypoint 1 - Home position
    goal_pose1 = PoseStamped()
    goal_pose1.header.frame_id = 'map'
    goal_pose1.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose1.pose.position.x = 0.0
    goal_pose1.pose.position.y = 0.0
    goal_pose1.pose.orientation.w = 1.0
    goal_pose1.pose.orientation.z = 0.0
    goal_poses.append(goal_pose1)

    # Waypoint 2 - Kitchen
    goal_pose2 = PoseStamped()
    goal_pose2.header.frame_id = 'map'
    goal_pose2.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose2.pose.position.x = -5.87439489364624
    goal_pose2.pose.position.y = -0.5915355682373047
    goal_pose2.pose.orientation.w = 1.0
    goal_pose2.pose.orientation.z = 0.0
    goal_poses.append(goal_pose2)


    # Waypoint 3 - Gallery
    goal_pose3 = PoseStamped()
    goal_pose3.header.frame_id = 'map'
    goal_pose3.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose3.pose.position.x = -6.508431911468506
    goal_pose3.pose.position.y = -6.643113136291504
    goal_pose3.pose.orientation.w = 1.0
    goal_pose3.pose.orientation.z = 0.0
    goal_poses.append(goal_pose3)

    # Waypoint 4 - Wall
    goal_pose4 = PoseStamped()
    goal_pose4.header.frame_id = 'map'
    goal_pose4.header.stamp = navigator.get_clock().now().to_msg()
    goal_pose4.pose.position.x = 5.757129669189453
    goal_pose4.pose.position.y = 7.870125770568848
    goal_pose4.pose.orientation.w = 1.0
    goal_pose4.pose.orientation.z = 0.0
    goal_poses.append(goal_pose4)

    names = ['Home', 'Kitchen', 'Gallery', 'Wall']
    for index in range(1, len(goal_poses)):
        distance = distance_between(
            goal_poses[index - 1].pose.position, goal_poses[index].pose.position)
        navigator.get_logger().info(
            f'{names[index - 1]} -> {names[index]}: {distance:.2f} m straight-line')

    deadline = time.monotonic() + 5.0
    while speed_publisher.get_subscription_count() == 0:
        if time.monotonic() >= deadline:
            navigator.get_logger().error('No speed_limit subscriber; no goals sent.')
            navigator.destroy_node()
            rclpy.shutdown()
            return
        rclpy.spin_once(navigator, timeout_sec=0.1)
    limit = SpeedLimit()
    limit.percentage = False
    limit.speed_limit = speed
    limit.header.stamp = navigator.get_clock().now().to_msg()
    speed_publisher.publish(limit)
    navigator.get_logger().info(f'Navigation speed limit: {speed:.2f} m/s')

    if voice_mode:
        try:
            listen_for_waypoints(navigator, dict(zip(
                (name.lower() for name in names), goal_poses, strict=True)))
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            navigator.destroy_node()
            rclpy.try_shutdown()
        return

    if not navigator.followWaypoints(goal_poses):
        navigator.get_logger().error('Waypoint goals were rejected.')
        navigator.destroy_node()
        rclpy.shutdown()
        return

    last_report = 0.0
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        now = time.monotonic()
        if feedback and now - last_report >= 1.0:
            index = feedback.current_waypoint
            if latest_pose is not None and now - pose_received_at < 5.0:
                distance = distance_between(latest_pose, goal_poses[index].pose.position)
                remaining = f'{distance:.2f} m away (straight-line)'
            else:
                remaining = 'distance unavailable: waiting for fresh map pose'
            navigator.get_logger().info(
                f'Waypoint {index + 1}/{len(goal_poses)} ({names[index]}): {remaining}')
            last_report = now

    # Check result
    result = navigator.getResult()
    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info('Goal execution done succesfully')
    elif result == TaskResult.FAILED:
        navigator.get_logger().info('Task failed')

    navigator.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
