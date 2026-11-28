"""M5 dynamic mapping: keep walking people out of the 3D map.

The M2c dynamic_tracker finds moving people in the 2D scan (/dynamic_obstacles, map frame).
This node removes every 3D LiDAR point within `radius` of a tracked person and republishes
the rest on /lidar_3d/points_static, which the M3 height map uses in M5. Without it each
walker leaves a 2 m tall 'ghost wall' trail in the 3D map wherever it walked.

  sub  /lidar_3d/points (PointCloud2), /dynamic_obstacles (PoseArray)
  pub  /lidar_3d/points_static (PointCloud2, same frame + stamp)
  log  'PEOPLE FILTER: ...' every log_period s
"""
import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from drone_dynamic.filter_core import quat_to_rot, remove_near_people


class CloudPeopleFilter(Node):
    def __init__(self):
        super().__init__('cloud_people_filter')
        p = self.declare_parameter
        self.map_frame = p('map_frame', 'map').value
        self.radius = float(p('radius', 0.7).value)
        self.max_age = float(p('max_age', 1.0).value)
        self.log_period = float(p('log_period', 15.0).value)
        self.people, self.people_t = [], -1e9
        self.n_in = self.n_out = 0
        self.max_people = 0
        self.t_log = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_subscription(PoseArray, p('people_topic', '/dynamic_obstacles').value,
                                 self.on_people, 10)
        self.create_subscription(PointCloud2, p('cloud_in', '/lidar_3d/points').value,
                                 self.on_cloud, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, p('cloud_out', '/lidar_3d/points_static').value,
                                         qos_profile_sensor_data)
        self.get_logger().info('people filter up: /lidar_3d/points -> /lidar_3d/points_static')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_people(self, msg):
        self.people = [(ps.position.x, ps.position.y) for ps in msg.poses]
        self.people_t = self.now()
        self.max_people = max(self.max_people, len(self.people))

    def on_cloud(self, msg):
        t = self.now()
        people = self.people if t - self.people_t < self.max_age else []
        if not people:
            self.pub.publish(msg)
            return
        try:
            tf = self.tf.lookup_transform(msg.header.frame_id, self.map_frame, Time())
        except TransformException:
            self.pub.publish(msg)
            return
        q, tr = tf.transform.rotation, tf.transform.translation
        pts = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
        kept, n_rm = remove_near_people(pts, people, quat_to_rot(q.x, q.y, q.z, q.w),
                                        np.array([tr.x, tr.y, tr.z]), self.radius)
        self.n_in += len(pts)
        self.n_out += n_rm
        self.pub.publish(point_cloud2.create_cloud_xyz32(msg.header, kept.astype(np.float32)))
        if self.t_log is None:
            self.t_log = t
        if t - self.t_log > self.log_period:
            self.t_log = t
            self.get_logger().info(
                f'PEOPLE FILTER: {len(people)} people in view now (max {self.max_people}), '
                f'{self.n_out} points of people kept out of the 3D map so far')


def main():
    rclpy.init()
    n = CloudPeopleFilter()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
