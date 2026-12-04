from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from bell_call.bell_map_path import ensure_local_bell_map


def generate_launch_description():
    bell_map_arg = DeclareLaunchArgument(
        "bell_map_file", default_value=ensure_local_bell_map(),
        description="Bell ID -> 스테이션 매핑 yaml 경로 (호기별, git 밖)",
    )
    port_arg = DeclareLaunchArgument(
        "port", default_value="",
        description="수신기 시리얼 포트 (빈 값=자동 탐지)",
    )
    idle_return_arg = DeclareLaunchArgument(
        "idle_return", default_value="home",
        description="사용하지 않음. 복귀는 시퀀스에 직접 넣는다.",
    )
    serve_timeout_arg = DeclareLaunchArgument(
        "serve_timeout_sec", default_value="0.0",
        description="도착 후 자동 완료 시간(초). 0=HMI 완료 버튼만 사용",
    )

    bell_map_file = LaunchConfiguration("bell_map_file")
    port = LaunchConfiguration("port")
    idle_return = LaunchConfiguration("idle_return")
    serve_timeout = LaunchConfiguration("serve_timeout_sec")

    bell_driver = Node(
        package="bell_call",
        executable="bell_driver",
        name="bell_driver",
        output="both",
        parameters=[{
            "port": port,
            "bell_map_file": bell_map_file,
        }],
    )

    call_manager = Node(
        package="bell_call",
        executable="call_manager",
        name="call_manager",
        output="both",
        parameters=[{
            "idle_return": idle_return,
            "serve_timeout_sec": serve_timeout,
        }],
    )

    return LaunchDescription([
        bell_map_arg, port_arg, idle_return_arg, serve_timeout_arg,
        bell_driver, call_manager,
    ])
