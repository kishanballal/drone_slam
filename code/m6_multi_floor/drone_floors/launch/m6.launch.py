"""M6: two-floor building. Start the sim + the M2b stack first (with the M6 bridge:
   ros2 launch drone_explore m2b.launch.py bridge_pkg:=drone_floors bridge_exe:=height_bridge)
then this adds:
  - height_planner     : flight height from the 3D map (lower under low ceilings, higher over rubble)
  - floor_manager      : finds the stairs, climbs/descends along them (/floors/climb, /floors/descend),
                         new 2D map per floor
  - 3D map + victims   : M3 nodes that know the current floor (floor_height_map, floor_victims)
  - search route       : M4 planner, started again on each floor (/search_route/start)
  - map_view           : see-through 3D view for RViz (roof cut away; glass mode after exploring)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    me = get_package_share_directory('drone_floors')
    route_cfg = os.path.join(get_package_share_directory('drone_search'), 'config',
                             'search_route.yaml')
    params = LaunchConfiguration('params')
    node = lambda exe, name, extra=None: Node(  # noqa: E731
        package='drone_floors', executable=exe, name=name, output='screen',
        parameters=[params] + ([extra] if extra else []))
    return LaunchDescription([
        DeclareLaunchArgument('params', default_value=os.path.join(me, 'config', 'm6_params.yaml')),
        node('floor_height_map', 'height_map_3d'),
        node('floor_victims', 'victim_detector'),
        node('height_planner', 'height_planner'),
        node('floor_manager', 'floor_manager'),
        node('map_view', 'map_view'),
        Node(package='drone_floors', executable='floor_search_route', name='search_route',
             output='screen', parameters=[route_cfg, {'fixed_tour_xy': [0.0], 'use_sim_time': True,
                                                    # 3D LiDAR blind circle under the drone:
                                                    # floor nearer than this is not 'seen' (run 3:
                                                    # a victim 1.4 m from the path was missed)
                                                    'see_min': 1.5}]),
    ])
