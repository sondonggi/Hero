from glob import glob
from setuptools import setup

package_name = 'amr_hmi'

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
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='son',
    maintainer_email='son@todo.todo',
    description='Local Qt HMI for AMR destination control.',
    license='TODO',
    entry_points={
        'console_scripts': [
            'amr_hmi = amr_hmi.main:main',
        ],
    },
)
