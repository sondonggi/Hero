from typing import List

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    host_arg = DeclareLaunchArgument(
        "host", default_value="192.168.1.31",
        description="GL-9089 어댑터 IP",
    )
    out_word_arg = DeclareLaunchArgument(
        "out_word", default_value="2048",
        description="상태등이 물린 출력 이미지 워드 주소 (2048=0x0800)",
    )
    watchdog_arg = DeclareLaunchArgument(
        "watchdog_ms", default_value="2000",
        description="어댑터 워치독 타임아웃(ms). 0=비활성",
    )
    buzzer_blink_arg = DeclareLaunchArgument(
        "buzzer_blink", default_value="false",
        description="에러 시 부저를 단속음으로 울릴지 여부 (false=계속 ON)",
    )
    obstacle_arg = DeclareLaunchArgument(
        "obstacle_is_error", default_value="true",
        description="전방 장애물 차단을 에러(적색+부저)로 볼지 여부",
    )
    mission_states_arg = DeclareLaunchArgument(
        "mission_states", default_value="['navigating']",
        description="녹색/적색/부저를 낼 주행 상태. 그 외에는 청색 대기등만 켠다",
    )
    estop_channel_arg = DeclareLaunchArgument(
        "estop_channel", default_value="0",
        description="비상정지 버튼이 물린 디지털 입력 채널 (GT-12DF)",
    )
    estop_poll_arg = DeclareLaunchArgument(
        "estop_poll_period_sec", default_value="0.05",
        description="비상정지 입력 폴링 주기(초). 반응 지연을 지배한다",
    )
    estop_enabled_arg = DeclareLaunchArgument(
        "estop_enabled", default_value="true",
        description="물리 비상정지 입력 노드 실행 여부",
    )

    status_light = Node(
        package="amr_io",
        executable="status_light",
        name="status_light",
        output="both",
        parameters=[{
            "host": LaunchConfiguration("host"),
            "out_word": ParameterValue(
                LaunchConfiguration("out_word"), value_type=int
            ),
            "watchdog_ms": ParameterValue(
                LaunchConfiguration("watchdog_ms"), value_type=int
            ),
            "buzzer_blink": ParameterValue(
                LaunchConfiguration("buzzer_blink"), value_type=bool
            ),
            "obstacle_is_error": ParameterValue(
                LaunchConfiguration("obstacle_is_error"), value_type=bool
            ),
            "mission_states": ParameterValue(
                LaunchConfiguration("mission_states"), value_type=List[str]
            ),
        }],
    )

    # 전 주행 명령이 이 노드의 판정에 걸려 있으므로, 죽으면 즉시 되살린다.
    # 죽어 있는 동안에는 io/estop_engaged 가 갱신되지 않지만, 재기동 시
    # 입력을 확정하기 전까지 정지 측으로 발행하므로 안전 측으로 수렴한다.
    estop = Node(
        package="amr_io",
        executable="estop",
        name="estop",
        output="both",
        respawn=True,
        respawn_delay=1.0,
        condition=IfCondition(LaunchConfiguration("estop_enabled")),
        parameters=[{
            "host": LaunchConfiguration("host"),
            "channel": ParameterValue(
                LaunchConfiguration("estop_channel"), value_type=int
            ),
            "poll_period_sec": ParameterValue(
                LaunchConfiguration("estop_poll_period_sec"), value_type=float
            ),
        }],
    )

    return LaunchDescription([
        host_arg,
        out_word_arg,
        watchdog_arg,
        buzzer_blink_arg,
        obstacle_arg,
        mission_states_arg,
        estop_channel_arg,
        estop_poll_arg,
        estop_enabled_arg,
        estop,
        status_light,
    ])
