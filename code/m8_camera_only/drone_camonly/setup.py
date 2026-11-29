from glob import glob
from setuptools import setup

package_name = 'drone_camonly'

setup(
    name=package_name,
    version='0.8.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kishan Ballal',
    description='M8: camera-only drone (depth camera scan + flow sensor odometry)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'depth_to_scan = drone_camonly.depth_to_scan:main',
            'flow_odom = drone_camonly.flow_odom:main',
            'turn = drone_camonly.turn:main',
            'cam_mapper = drone_camonly.cam_mapper:main',
        ],
    },
)
