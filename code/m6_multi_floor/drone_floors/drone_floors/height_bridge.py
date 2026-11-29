#!/usr/bin/env python3
"""M6: the M2b cmd_vel -> PX4 bridge, but its flight height can change in the air.

Same node as drone_explore/cmd_vel_bridge (arming, takeoff to `altitude`, /cmd_vel, landing),
plus: after takeoff it follows std_msgs/Float32 on /drone/altitude_target (map z, metres), which
the height planner (height_node) and the stair climber (floor_manager) publish.
Started by m2b.launch.py bridge_pkg:=drone_floors bridge_exe:=height_bridge
"""
import rclpy
from std_msgs.msg import Float32

from drone_explore.cmd_vel_bridge import CmdVelBridge

FLYING_STATES_BLOCKED = (None, 'WAIT_PX4', 'ARMING', 'TAKEOFF', 'LANDING', 'MANUAL')


class HeightBridge(CmdVelBridge):
    def __init__(self):
        super().__init__()
        self.alt_min = float(self.declare_parameter('altitude_min', 0.6).value)
        self.alt_max = float(self.declare_parameter('altitude_max', 6.0).value)
        self.last_logged = self.alt
        self.create_subscription(Float32, '/drone/altitude_target', self.on_alt, 10)

    def on_alt(self, msg):
        if self.state in FLYING_STATES_BLOCKED:
            return                      # takeoff/landing keep their own height logic
        z = min(max(float(msg.data), self.alt_min), self.alt_max)
        self.alt = z
        if abs(z - self.last_logged) >= 0.25:
            self.get_logger().info(f'ALTITUDE now {z:.2f} m')
            self.last_logged = z


def main():
    rclpy.init()
    node = HeightBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
