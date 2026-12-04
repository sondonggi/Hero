import os

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    qt_platform = os.environ.get('QT_QPA_PLATFORM')
    if not qt_platform:
        qt_platform = 'xcb' if os.environ.get('DISPLAY') else 'vnc:size=800x480'

    qt_scale_factor = os.environ.get('QT_SCALE_FACTOR')
    if not qt_scale_factor:
        qt_scale_factor = os.environ.get(
            'HERO_HMI_SCALE',
            '1.6' if os.environ.get('DISPLAY') else '1.0',
        )

    hmi_env = {
        'QT_QPA_PLATFORM': qt_platform,
        'QT_SCALE_FACTOR': qt_scale_factor,
    }
    if os.environ.get('HERO_HMI_IM', '').lower() not in (
        '1', 'true', 'yes', 'on',
    ):
        hmi_env.update({
            'QT_IM_MODULE': 'none',
            'GTK_IM_MODULE': 'none',
            'XMODIFIERS': '@im=none',
            'NO_AT_BRIDGE': '1',
        })

    return LaunchDescription([
        Node(
            package='amr_hmi',
            executable='amr_hmi',
            name='amr_hmi',
            output='both',
            additional_env=hmi_env,
        ),
    ])
