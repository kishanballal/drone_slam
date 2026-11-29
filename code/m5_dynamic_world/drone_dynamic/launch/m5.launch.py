"""M5: dynamic rescue site. Start the sim + M2b stack first; this only ADDS nodes.

  ros2 launch drone_dynamic m5.launch.py
  - spawns the 3 walking people into world rescue_site and makes them walk (M2c obstacle_mover)
  - tracks them in the 2D scan (M2c dynamic_tracker via people_tracker: map refreshed every 2 s,
    unknown cells + map border treated as walls)
  - removes them from the 3D cloud (cloud_people_filter) so the 3D map has no ghost trails
  - 3D height map + victim detector (M3 nodes, M5 params)
  - search-route planner (M4 node), started later with /search_route/start
  Someone else's building (see tools/prepare_custom_world.py):
  ros2 launch drone_dynamic m5.launch.py world:=custom_site people:=false params:=/tmp/custom_params.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from drone_dynamic.rescue_world import PEOPLE


def generate_launch_description():
    me = get_package_share_directory('drone_dynamic')
    people_cfg = os.path.join(me, 'config', 'people.yaml')
    m5_cfg = os.path.join(me, 'config', 'm5_params.yaml')
    route_cfg = os.path.join(get_package_share_directory('drone_search'), 'config', 'search_route.yaml')
    sdf = os.path.join(me, 'models', 'person_walker', 'model.sdf')
    world = LaunchConfiguration('world')
    walkers = IfCondition(LaunchConfiguration('people'))
    params = LaunchConfiguration('params')

    spawns = [Node(package='ros_gz_sim', executable='create', output='screen',
                   arguments=['-world', world, '-file', sdf, '-name', n,
                              '-x', str(x), '-y', str(y), '-z', '0.0'], condition=walkers)
              for n, x, y, _a, _l, _v in PEOPLE]
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='people_bridge',
                  output='screen', condition=walkers,
                  arguments=[f'/model/{n}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist'
                             for n, *_ in PEOPLE])
    mover = Node(package='drone_planning', executable='obstacle_mover', name='obstacle_mover',
                 output='screen', condition=walkers,
                 parameters=[people_cfg, {
                     'names': [p[0] for p in PEOPLE], 'starts_x': [p[1] for p in PEOPLE],
                     'starts_y': [p[2] for p in PEOPLE],
                     # axes come from people.yaml: here 'y' would be turned into a bool (YAML)
                     'lengths': [p[4] for p in PEOPLE], 'speeds': [p[5] for p in PEOPLE]}])
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='rescue_site'),
        DeclareLaunchArgument('people', default_value='true',
                              description='spawn + walk the 3 M5 people (rescue_site only)'),
        DeclareLaunchArgument('params', default_value=m5_cfg,
                              description='3D map + victim detector params'),
        Node(package='drone_dynamic', executable='people_tracker', name='dynamic_tracker',
             output='screen', parameters=[people_cfg]),
        Node(package='drone_dynamic', executable='cloud_people_filter', name='cloud_people_filter',
             output='screen', parameters=[people_cfg]),
        Node(package='slam_drone_m3', executable='height_map_node', name='height_map_3d',
             output='screen', parameters=[params]),
        Node(package='slam_drone_m3', executable='victim_detector_node', name='victim_detector',
             output='screen', parameters=[params]),
        Node(package='drone_search', executable='search_route', name='search_route',
             output='screen', parameters=[route_cfg, {'fixed_tour_xy': [0.0]}]),
        *spawns,
        bridge,
        TimerAction(period=4.0, actions=[mover]),
    ])
