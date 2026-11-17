import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('my_bot')
    urdf_file = os.path.join(pkg_share, 'description', 'robot.urdf.xacro')
    bridge_config = os.path.join(pkg_share, 'config', 'gz_bridge.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    world = LaunchConfiguration('world')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]), value_type=str)

    # 1. 发 /robot_description 和 /tf
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': use_sim_time,
        }])

    # 2. 起 Gazebo
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'),
            'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v4 ', world]}.items())

    # 3. 桥接（/clock）
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config}],
        output='screen')

    # 4. 把模型 spawn 进世界
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'my_bot',
                   '-z', '0.1'],
        output='screen')

    # 5. 加载并激活两个控制器
    load_joint_broad = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_broad',
                   '--controller-manager', '/controller_manager'],
        output='screen')

    load_diff_cont = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['diff_cont',
                   '--controller-manager', '/controller_manager'],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('world', default_value='empty.sdf'),

        rsp,
        gz_sim,
        bridge,

        # 时序：模型必须在 Gazebo 起来之后 spawn
        TimerAction(period=5.0, actions=[spawn_robot]),
        # 控制器必须在插件加载之后，而插件是 spawn 那一刻加载的
        TimerAction(period=8.0, actions=[load_joint_broad]),
        TimerAction(period=10.0, actions=[load_diff_cont]),
    ])