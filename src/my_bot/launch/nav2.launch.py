import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, SetEnvironmentVariable,
                            TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('my_bot')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    params_file = os.path.join(pkg, 'config', 'nav2_params.yaml')
    map_file = os.path.join(pkg, 'maps', 'my_map2.yaml')

    # 两个环境变量：少一个 Gazebo 就起不来
    #   LIBGL_ALWAYS_SOFTWARE : WSLg 下不开软件渲染，GUI 会抛 OGRE 异常把整个 gz 带崩
    #   IGN_GAZEBO_RESOURCE_PATH : 不加就找不到 car_world.sdf
    env = [
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',
                               os.path.join(pkg, 'worlds')),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'launch_sim.launch.py')),
        launch_arguments={'world': 'car_world.sdf'}.items()
    )

    # Nav2 往 /cmd_vel 发，差速控制器只订阅 /diff_cont/cmd_vel_unstamped
    relay = Node(
        package='my_bot',
        executable='cmd_vel_relay.py',
        name='cmd_vel_relay',
        output='screen')

    nav = TimerAction(period=15.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'localization_launch.py')),
            launch_arguments={
                'map': map_file,
                'use_sim_time': 'true',
                'params_file': params_file,
            }.items()
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'params_file': params_file,
            }.items()
        ),
        relay,
    ])

    return LaunchDescription([*env, sim, nav])
