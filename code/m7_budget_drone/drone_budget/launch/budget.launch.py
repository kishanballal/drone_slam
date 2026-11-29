"""M7: Build C budget drone. Depth camera -> 3D map + victims (no 3D LiDAR).

Start PX4 with the budget drone and the M2b stack first (the demo tabs do this):
  PX4_GZ_WORLD=building_victims make px4_sitl gz_x500_budget
  ros2 launch drone_explore m2b.launch.py cloud_frame:=no_lidar_3d scan_frame:=lidar_2d_link
then:
  ros2 launch drone_budget budget.launch.py

Starts camera_guard (M3v: camera bridge only while memory is safe), the camera TFs
(20 deg down tilt, same as the model), depth_to_cloud, and the unchanged M3 height map
and victim detector reading /camera/points.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TILT = '0.35'   # rad, camera pitched down (must match model.sdf)


def generate_launch_description():
    params = os.path.join(get_package_share_directory('drone_budget'), 'config', 'm7_params.yaml')
    sim = {'use_sim_time': True}
    cam = IfCondition(LaunchConfiguration('camera'))
    return LaunchDescription([
        # camera:=false when the camera is already running (M8: it is needed for flight)
        DeclareLaunchArgument('camera', default_value='true'),
        Node(package='drone_vslam', executable='camera_guard', name='camera_guard',
             output='screen', parameters=[params], condition=cam),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_cam',
             arguments=['--x', '0.15', '--z', '0.05', '--pitch', TILT,
                        '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
             parameters=[sim], condition=cam),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_cam_opt',
             arguments=['--roll', '-1.5708', '--yaw', '-1.5708', '--frame-id', 'camera_link',
                        '--child-frame-id', 'camera_optical'],
             parameters=[sim], condition=cam),
        Node(package='drone_budget', executable='depth_to_cloud', name='depth_to_cloud',
             output='screen', parameters=[params]),
        Node(package='slam_drone_m3', executable='height_map_node', name='height_map_3d',
             output='screen', parameters=[params]),
        Node(package='slam_drone_m3', executable='victim_detector_node', name='victim_detector',
             output='screen', parameters=[params]),
    ])
