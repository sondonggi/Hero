from glob import glob
from setuptools import setup

package_name = 'amr_io'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='son',
    maintainer_email='son@todo.todo',
    description='Crevis GL-9089 (MODBUS/TCP) field I/O: status light and buzzer for the AMR.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'status_light = amr_io.status_light_node:main',
            'estop = amr_io.estop_node:main',
        ],
    },
)
