from glob import glob
from setuptools import setup

package_name = 'drone_floors'

setup(
    name=package_name,
    version='0.6.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Kishan Ballal',
    maintainer_email='kishanrajballal22@gmail.com',
    description='M6: two-floor building, stairs, flight height from the 3D map',
    license='MIT',
    entry_points={
        'console_scripts': [
            'height_bridge = drone_floors.height_bridge:main',
            'height_planner = drone_floors.height_node:main',
            'floor_manager = drone_floors.floor_manager:main',
            'map_view = drone_floors.map_view:main',
            'floor_height_map = drone_floors.floor_nodes:main_height_map',
            'floor_victims = drone_floors.floor_nodes:main_victims',
            'floor_search_route = drone_floors.floor_nodes:main_search_route',
            'scan_filter = drone_floors.scan_filter:main',
        ],
    },
)
