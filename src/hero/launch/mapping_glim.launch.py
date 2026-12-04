"""GLIM (GPU LiDAR-IMU SLAM) 기반 3D 매핑 launch.

기존 mapping.launch.py(FAST-LIO2, 루프 클로저 없음)와 별개로,
루프 클로저가 있는 GLIM으로 일관된 글로벌 맵을 생성합니다.

핵심 차이:
  - FAST-LIO : Livox xfer_format=1 (CustomMsg) 구독
  - GLIM     : sensor_msgs/PointCloud2 구독  → 여기서는 xfer_format=0 으로 띄움

사전 준비:
  1) bash src/hero/scripts/install_glim.sh        # GLIM 설치
  2) bash src/hero/scripts/setup_glim_config.sh   # ~/glim_config 생성

실행:
  ros2 launch hero mapping_glim.launch.py
  (GLIM 뷰어는 GL 디스플레이가 필요합니다. SSH면 VNC로 접속해 DISPLAY 설정 후 실행하세요.)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    livox_config_path = os.path.join(
        get_package_share_directory('livox_ros_driver2'),
        'config', 'MID360_config.json'
    )

    default_glim_config = os.path.join(os.path.expanduser('~'), 'glim_config')
    default_dump_path = os.path.join(os.path.expanduser('~'), 'glim_dump')

    declare_config = DeclareLaunchArgument(
        'config_path',
        default_value=default_glim_config,
        description='GLIM 설정 디렉토리 (setup_glim_config.sh 가 생성)',
    )
    declare_dump = DeclareLaunchArgument(
        'dump_path',
        default_value=default_dump_path,
        description='매핑 종료(Ctrl+C) 시 맵 덤프가 저장될 경로',
    )
    glim_config_path = LaunchConfiguration('config_path')
    glim_dump_path = LaunchConfiguration('dump_path')

    # Livox 드라이버: GLIM이 받을 수 있도록 PointCloud2(xfer_format=0)로 발행.
    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[
            {'xfer_format': 0},          # 0 = PointCloud2 (GLIM 입력용)
            {'multi_topic': 0},
            {'data_src': 0},
            {'publish_freq': 10.0},
            {'output_data_type': 0},
            {'frame_id': 'mid360_link'},
            {'lvx_file_path': ''},
            {'user_config_path': livox_config_path},
            {'cmdline_input_bd_code': 'livox0000000001'},
        ],
    )

    glim_node = Node(
        package='glim_ros',
        executable='glim_rosnode',
        name='glim_rosnode',
        output='screen',
        parameters=[
            {'config_path': glim_config_path},
            # 종료 시 맵을 이 경로로 저장(기본 /tmp/dump 대신).
            {'dump_path': glim_dump_path},
        ],
    )

    return LaunchDescription([
        declare_config,
        declare_dump,
        livox_driver,
        glim_node,
    ])
