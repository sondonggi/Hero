from glob import glob
from setuptools import setup

package_name = 'bell_call'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/config', glob('config/*.yaml')),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='son',
    maintainer_email='son@todo.todo',
    description='RF call-bell receiver to navigation goal dispatcher (FIFO call queue) for the AMR.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'bell_driver = bell_call.bell_driver_node:main',
            'call_manager = bell_call.call_manager_node:main',
        ],
    },
)
