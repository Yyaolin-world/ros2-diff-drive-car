import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """Stage-2 / stage-3 reproduction: navigation + official KeepoutFilter.

    The filter nodes must be up BEFORE planner_server of nav2.launch.py wakes up
    (nav starts at t=15 s, filters at t=8 s), otherwise the first global plan is a
    straight line through the zone and the robot drives into it.

    Use together with a params file that carries:
        global_costmap:
            filters: ["keepout_filter"]
            keepout_filter: {plugin: "nav2_costmap_2d::KeepoutFilter", ...}
    """
    pkg = get_package_share_directory('my_bot')
    mask_yaml = os.path.join(pkg, 'maps', 'keepout_mask.yaml')

    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'nav2.launch.py'))
    )

    # filter_mask_server 读 mask 图（黑=禁区）
    filter_mask_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='filter_mask_server',
        output='screen',
        parameters=[{'yaml_filename': mask_yaml,
                     'topic_name': '/keepout_mask',
                     'frame_id': 'map',
                     'use_sim_time': True}])

    # 告诉代价地图这张图怎么换算成代价
    costmap_filter_info_server = Node(
        package='nav2_map_server',
        executable='costmap_filter_info_server',
        name='costmap_filter_info_server',
        output='screen',
        parameters=[{'type': 0,
                     'filter_info_topic': '/costmap_filter_info',
                     'mask_topic': '/keepout_mask',
                     'base': 0.0,
                     'multiplier': 1.0,
                     'use_sim_time': True}])

    # 两个上面都是 lifecycle 节点，必须有 manager 把它们推成 active
    lifecycle_manager_filter = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_filter',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'autostart': True,
                     'node_names': ['filter_mask_server',
                                    'costmap_filter_info_server']}])

    filters = TimerAction(period=8.0, actions=[
        filter_mask_server,
        costmap_filter_info_server,
        lifecycle_manager_filter,
    ])

    return LaunchDescription([base, filters])
