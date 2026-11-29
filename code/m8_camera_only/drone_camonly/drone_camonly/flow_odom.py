#!/usr/bin/env python3
"""M8: simulated MTF-01 optical flow sensor -> /odom_raw (takes rf2o's place).

Subscribes : /m8/flow_truth (nav_msgs/Odometry, true motion from Gazebo, bridged in m8_base.launch)
Publishes  : /odom_raw (nav_msgs/Odometry, frame odom -> base_link), 25 Hz

The unchanged M2a node laser_odom_to_px4 reads /odom_raw exactly as it read rf2o, sends it to
EKF2 as external vision and publishes /odom + TF odom -> base_link for slam_toolbox and Nav2.

Only the sensor's measurement is taken from the truth (body speed); the errors of a real flow
sensor are added (camonly_core.FlowOdometry), so the position drifts like on real hardware.
Every 20 s it logs the drift so far (estimate vs truth), for the report.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from drone_camonly.camonly_core import FlowOdometry


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FlowOdom(Node):
    def __init__(self):
        super().__init__('flow_odom')
        p = self.declare_parameter
        p('truth_topic', '/m8/flow_truth')
        p('out_topic', '/odom_raw')
        p('every_n', 2)                      # 50 Hz truth -> 25 Hz odometry
        p('scale_err', 0.015)                # 1.5 % speed scale error
        p('vel_noise', 0.05)                 # m/s per sample
        p('yaw_walk_deg', 0.1)               # deg/sqrt(s) gyro drift
        p('yaw_tau', 60.0)                   # s, compass pull-back
        p('seed', 3)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.f = FlowOdometry(g('scale_err'), g('vel_noise'), math.radians(g('yaw_walk_deg')),
                              g('yaw_tau'), int(g('seed')))
        self.every_n = max(1, int(g('every_n')))
        self.n = 0
        self.pub = self.create_publisher(Odometry, g('out_topic'), 10)
        self.create_subscription(Odometry, g('truth_topic'), self.on_truth, qos_profile_sensor_data)
        self.create_timer(20.0, self.report)
        self.get_logger().info(f"flow sensor: {g('truth_topic')} + errors -> {g('out_topic')} "
                               f"(scale {100 * g('scale_err'):.1f} %, noise {g('vel_noise')} m/s)")

    def on_truth(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        pp = m.pose.pose
        x, y, yaw = self.f.update(t, pp.position.x, pp.position.y, yaw_of(pp.orientation))
        self.n += 1
        if self.n % self.every_n:
            return
        o = Odometry()
        # stamp with this node's clock (/clock), not Gazebo's header: run 1 showed SLAM and RViz
        # dropping every camera scan ('earlier than all the data in the transform cache'),
        # i.e. these TF stamps and the camera stamps were not on the same time line
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = 'odom'
        o.child_frame_id = 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        o.twist.twist.linear.x, o.twist.twist.linear.y = map(float, self.f.v_body)
        self.pub.publish(o)

    def report(self):
        if self.f.origin is None:
            self.get_logger().warn('no /m8/flow_truth yet (Gazebo bridge?)')
            return
        d, yaw = self.f.error()
        self.get_logger().info(f'FLOW DRIFT so far: {d:.2f} m, heading {yaw:+.1f} deg')


def main():
    rclpy.init()
    n = FlowOdom()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
