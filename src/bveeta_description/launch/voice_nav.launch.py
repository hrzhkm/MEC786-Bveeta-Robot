import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # shortcut: workspace path is fixed to ~/bveeta_ws, make map/params launch args when a second map is needed
    ws = os.path.expanduser('~/bveeta_ws')
    nav2 = get_package_share_directory('nav2_bringup')
    desc = get_package_share_directory('bveeta_description')
    sim = {'use_sim_time': True}

    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(desc, 'launch', 'classic_gazebo.launch.py'))),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'map': os.path.join(ws, 'maps', 'museum_map_new.yaml'),
                'params_file': os.path.join(
                    ws, 'config', 'bveeta_nav2_params-simulation.yaml'),
                'use_composition': 'False',
            }.items()),
        Node(package='rviz2', executable='rviz2', parameters=[sim],
             arguments=['-d', os.path.join(
                 nav2, 'rviz', 'nav2_default_view.rviz')]),
        Node(package='speech_synthesis', executable='speech_synthesis_node',
             parameters=[{'speak_on_startup': False}], output='screen'),
        Node(package='speech_recognition', executable='vosk_node',
             output='screen'),
        # waypoint_node itself waits for Nav2 to become active
        Node(package='waypoint', executable='waypoint_node', output='screen',
             parameters=[sim, {'voice_mode': True}]),
    ])
