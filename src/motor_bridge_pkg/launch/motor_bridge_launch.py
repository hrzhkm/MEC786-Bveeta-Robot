import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Start the Motor Bridge Node
        Node(
            package='motor_bridge_pkg',
            executable='motor_bridge',
            name='motor_bridge_node',
            output='screen',
            parameters=[{
                'serial_port': '/dev/ttyUSB1',  # Example parameter
                'baudrate': 115200
            }]
        ),
        
        # 2. Optional: Add a Static Transform Publisher (TF) if your robot needs it
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'laser_frame']
        )
    ])
