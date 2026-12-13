import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_bveeta_desc = get_package_share_directory('bveeta_description')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    # Process Xacro file
    xacro_file = os.path.join(pkg_bveeta_desc, 'urdf', 'bveeta.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # Set Gazebo resource paths and Wayland compatibility
    set_gz_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.join(pkg_bveeta_desc, '..')]
    )
    set_qt_platform = SetEnvironmentVariable(
        name='QT_QPA_PLATFORM',
        value='xcb'
    )

    # 1. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw, 'use_sim_time': True}]
    )

    # 2. Gazebo Sim
    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    # 3. Spawn Robot in Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-topic', 'robot_description', '-name', 'bveeta_mini', '-z', '0.1']
    )

    # 4. ROS-Gazebo Parameter Bridge (cmd_vel, scan, odom)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model'
        ]
    )

    return LaunchDescription([
        set_gz_path,
        set_qt_platform,
        robot_state_publisher,
        gazebo_sim,
        spawn_robot,
        bridge
    ])
