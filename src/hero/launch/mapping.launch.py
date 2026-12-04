import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    hero_share = get_package_share_directory('hero')
    fastlio_share = get_package_share_directory('fast_lio')

    livox_config_path = os.path.join(
        get_package_share_directory('livox_ros_driver2'),
        'config', 'MID360_config.json'
    )
    fastlio_config_path = os.path.join(hero_share, 'config', 'fastlio_mid360.yaml')
    rviz_config_path = os.path.join(fastlio_share, 'rviz', 'fastlio.rviz')

    use_rviz = LaunchConfiguration('rviz')
    declare_rviz = DeclareLaunchArgument('rviz', default_value='true')

    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[
            {'xfer_format': 1},
            {'multi_topic': 0},
            {'data_src': 0},
            {'publish_freq': 10.0},
            {'output_data_type': 0},
            {'frame_id': 'mid360_link'},
            {'lvx_file_path': ''},
            {'user_config_path': livox_config_path},
            {'cmdline_input_bd_code': 'livox0000000001'},
        ]
    )

    fastlio_node = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='fastlio_mapping',
        output='screen',
        parameters=[fastlio_config_path, {'use_sim_time': False}],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(use_rviz),
    )

    return LaunchDescription([
        declare_rviz,
        livox_driver,
        fastlio_node,
        rviz_node,
    ])
