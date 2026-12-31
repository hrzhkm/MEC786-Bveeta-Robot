import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_bveeta_desc = get_package_share_directory('bveeta_description')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')

    # 1. Path ke museum.world dalam pakej bveeta_description
    world_path = os.path.join(pkg_bveeta_desc, 'worlds', 'museum.world')
    world_arg = DeclareLaunchArgument(
        'world',
        default_value=world_path,
        description='Full path to world file to load'
    )
    world = LaunchConfiguration('world')
    separation_arg = DeclareLaunchArgument(
        'wheel_separation', default_value='0.1786',
        description='Track width used by the diff_drive plugin [m]'
    )

    # Process Xacro menggunakan Command substitution
    xacro_file = os.path.join(pkg_bveeta_desc, 'urdf', 'bveeta.xacro')
    robot_description_config = ParameterValue(
        Command(['xacro ', xacro_file, ' wheel_separation:=',
                 LaunchConfiguration('wheel_separation')]),
        value_type=str
    )

    # Environment variables
    gazebo_model_path = os.environ.get('GAZEBO_MODEL_PATH', '')

    # Load bundled models from the installed package.
    set_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=[
            os.path.join(pkg_bveeta_desc, 'models'), os.pathsep,
            os.path.dirname(pkg_bveeta_desc), os.pathsep,
            gazebo_model_path
        ]
    )
    set_model_db = SetEnvironmentVariable(
        name='GAZEBO_MODEL_DATABASE_URI',
        value=''
    )
    set_qt_platform = SetEnvironmentVariable(
        name='QT_QPA_PLATFORM',
        value='cocoa' if sys.platform == 'darwin' else 'xcb'
    )

    # 2. Robot State Publisher Node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_config,
            'use_sim_time': True
        }]
    )

    # 3. Gazebo Classic Server & Client
    gazebo_classic = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world,
            'verbose': 'true'
        }.items()
    )

    # 4. Spawn Bveeta Mini into Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'bveeta_mini',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1',
            '-timeout', '120.0'
        ],
        parameters=[{'use_sim_time': True}]
    )

    # Delay spawn_robot node selama 5 saat
    delayed_spawn_robot = TimerAction(
        period=5.0,
        actions=[spawn_robot]
    )

    return LaunchDescription([
        world_arg,
        separation_arg,
        set_model_path,
        set_model_db,
        set_qt_platform,
        robot_state_publisher,
        gazebo_classic,
        delayed_spawn_robot
    ])
