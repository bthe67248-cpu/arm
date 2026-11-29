"""servo_bridge.py - ROS 2 node between ros2_control and the servo bus.

Listens:   /servo/joint_commands  (sensor_msgs/JointState, radians)
Publishes: /servo/joint_states    (sensor_msgs/JointState, radians)
These must NOT be /joint_states: joint_state_broadcaster already publishes that.
"""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from arm_driver.feetech_bus import FeetechBus, ServoError, ADDR_PRESENT_POSITION
from arm_driver import joint_map as jm


class ServoBridge(Node):
    def __init__(self):
        super().__init__("servo_bridge")
        port = self.declare_parameter("port", "/dev/ttyUSB0").value
        rate = self.declare_parameter("rate_hz", 50.0).value
        self.bus = FeetechBus(port)
        self.names = list(jm.JOINTS)                      # joint names = URDF names
        self.ids = [c.id for cfgs in jm.JOINTS.values() for c in cfgs]
        missing = [i for i in self.ids if not self.bus.ping(i)]
        if missing:
            raise RuntimeError(f"servos not answering: {missing}")
        for sid in self.ids:
            self.bus.hold_here(sid)          # torque on where it stands, no jump
        self.pub = self.create_publisher(JointState, "/servo/joint_states", 10)
        self.create_subscription(JointState, "/servo/joint_commands", self.on_command, 10)
        self.create_timer(1.0 / rate, self.on_timer)
        self.get_logger().info(f"bridge up: {len(self.ids)} servos on {port}")

    def on_command(self, msg: JointState):
        # Before the controllers start, ros2_control can send NaN for joints with
        # no initial_value. Skip those: a NaN must never reach the servos.
        q = {n: p for n, p in zip(msg.name, msg.position)
             if n in jm.JOINTS and math.isfinite(p)}
        if not q:
            return
        try:
            self.bus.move_many(jm.joints_to_targets(q))
        except ServoError as e:
            self.get_logger().warn(f"command failed: {e}", throttle_duration_sec=1.0)

    def on_timer(self):
        try:
            raw = self.bus.sync_read(ADDR_PRESENT_POSITION, 2, self.ids)
        except ServoError as e:
            self.get_logger().warn(f"read failed: {e}", throttle_duration_sec=1.0)
            return
        ticks = {sid: b[0] | (b[1] << 8) for sid, b in raw.items()}
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.names
        msg.position = [jm.joint_angle_from_ticks(n, ticks) for n in self.names]
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ServoBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for sid in node.ids:            # go limp on ANY exit, crash included; support the arm first!
            try:
                node.bus.set_torque(sid, False)
            except ServoError:
                pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
