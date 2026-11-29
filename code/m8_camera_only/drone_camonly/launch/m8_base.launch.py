"""M8 base stack: M2a with the camera-only drone. Used by M2b instead of m2a.launch.py:
  ros2 launch drone_explore m2b.launch.py base_pkg:=drone_camonly base_launch:=m8_base.launch.py \
      slam_params:=<yaml with max_laser_range 5.0>

Same as M2a (m1.launch.py: XRCE agent, /clock bridge, static TFs, slam_toolbox, RViz;
laser_odom_to_px4 -> EKF2 + /odom + TF), except:
  * no LiDAR: m1's scan bridge points at a topic that does not exist, and
    depth_to_scan publishes /scan from the depth camera (frame camera_scan, M1's 2D LiDAR mount)
  * no slam_toolbox mapping: cam_mapper builds /map from the camera scan + flow pose,
    TF map -> odom is a static identity
  * no rf2o: flow_odom (simulated MTF-01 flow sensor) publishes /odom_raw instead
  * the camera (camera_guard + TFs) starts here, before take-off: it is needed to fly
PX4: PX4_GZ_WORLD=building_victims make px4_sitl gz_x500_camonly
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

TILT = '0.35'   # rad, must match model.sdf and depth_to_scan cam_pitch


def generate_launch_description():
    params = os.path.join(get_package_share_directory('drone_camonly'), 'config', 'm8_params.yaml')
    m1 = os.path.join(get_package_share_directory('slam_drone'), 'launch', 'm1.launch.py')
    sim = {'use_sim_time': True}
    return LaunchDescription([
        DeclareLaunchArgument('waypoints', default_value='false'),   # M2b passes it; unused here
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(m1),
            launch_arguments={'px4_odom_tf': 'false', 'fly': 'false',
                              'gz_scan_topic': '/no_lidar/scan', 'scan_out': '/no_lidar_scan',
                              'scan_frame': 'camera_scan', 'cloud_frame': 'no_lidar_3d'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='flow_truth_bridge',
             arguments=['/m8/flow_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry'],
             parameters=[sim]),
        Node(package='drone_vslam', executable='camera_guard', name='camera_guard',
             output='screen', parameters=[params]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_cam',
             arguments=['--x', '0.15', '--z', '0.05', '--pitch', TILT,
                        '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
             parameters=[sim]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_cam_opt',
             arguments=['--roll', '-1.5708', '--yaw', '-1.5708', '--frame-id', 'camera_link',
                        '--child-frame-id', 'camera_optical'],
             parameters=[sim]),
        Node(package='drone_camonly', executable='depth_to_scan', name='depth_to_scan',
             output='screen', parameters=[params]),
        # 2D map: cam_mapper instead of slam_toolbox (which dropped the camera scans in runs 1-4;
        # tab 1 points slam_toolbox at unused topics/frames so it stays out of the way)
        Node(package='drone_camonly', executable='cam_mapper', name='cam_mapper',
             output='screen', parameters=[params]),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_map_odom',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom'], parameters=[sim]),
        TimerAction(period=5.0, actions=[
            Node(package='drone_camonly', executable='flow_odom', name='flow_odom',
                 output='screen', parameters=[params]),
            Node(package='slam_drone', executable='laser_odom_to_px4', name='laser_odom_to_px4',
                 output='screen', parameters=[params]),
        ]),
    ])
