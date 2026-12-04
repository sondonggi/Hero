"""
Local AMR full bringup: robot stack + optional Qt HMI.

  ros2 launch hero amr_bringup.launch.py
  ros2 launch hero amr_bringup.launch.py launch_hmi:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    hero_share = get_package_share_directory('hero')

    launch_hmi = LaunchConfiguration('launch_hmi')
    launch_bell = LaunchConfiguration('launch_bell')
    launch_status_light = LaunchConfiguration('launch_status_light')
    estop_enabled = LaunchConfiguration('estop_enabled')
    status_light_host = LaunchConfiguration('status_light_host')
    base_cloud_publish_period = LaunchConfiguration('base_cloud_publish_period')

    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(hero_share, 'launch', 'hrs_robot.launch.py')
        ),
        launch_arguments={
            'base_cloud_publish_period': base_cloud_publish_period,
        }.items(),
    )

    bell_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('bell_call'),
                'launch',
                'bell_call.launch.py',
            )
        ),
        condition=IfCondition(launch_bell),
    )

    status_light_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('amr_io'),
                'launch',
                'amr_io.launch.py',
            )
        ),
        launch_arguments={
            'host': status_light_host,
            'estop_enabled': estop_enabled,
        }.items(),
        condition=IfCondition(launch_status_light),
    )

    hmi_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('amr_hmi'),
                'launch',
                'amr_hmi.launch.py',
            )
        ),
        condition=IfCondition(launch_hmi),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'launch_hmi',
            default_value='true',
            description='Start amr_hmi Qt interface',
        ),
        DeclareLaunchArgument(
            'launch_bell',
            default_value='true',
            description='Start bell_call (RF 호출벨 수신 + 호출 큐)',
        ),
        DeclareLaunchArgument(
            'launch_status_light',
            default_value='false',
            description='Start amr_io status lamp. Off on this robot: DO0-1 and DI0-3 are the arm I/O in robot_arm_io.yaml',
        ),
        DeclareLaunchArgument(
            'estop_enabled',
            default_value='false',
            description='Physical estop on DI0. Off on this robot: DI0 is the arm error input',
        ),
        DeclareLaunchArgument(
            'status_light_host',
            default_value='192.168.1.31',
            description='GL-9089 어댑터 IP',
        ),
        DeclareLaunchArgument(
            'base_cloud_publish_period',
            default_value='0.2',
            description='Throttle base-frame cloud republish (s); 0=every frame',
        ),
        robot_launch,
        bell_launch,
        status_light_launch,
        hmi_launch,
    ])
