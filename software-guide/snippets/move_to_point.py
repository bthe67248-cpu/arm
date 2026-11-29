"""move_to_point.py - solve IK yourself, then ask arm_controller to go there.

Run (with bringup running): ros2 run arm_driver move_to_point
"""
import math
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from arm_driver.arm_kinematics import ik

ARM_JOINTS = ["base_yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll"]


def main():
    rclpy.init()
    node = Node("move_to_point")
    client = ActionClient(node, FollowJointTrajectory,
                          "/arm_controller/follow_joint_trajectory")
    q = ik(0.20, 0.05, 0.05, phi=-math.pi / 2)   # 20 cm out, 5 cm up, pointing down
    if q is None:
        node.get_logger().error("target out of reach")
        return
    point = JointTrajectoryPoint()
    point.positions = [float(a) for a in q] + [0.0]       # wrist roll = 0
    point.time_from_start = Duration(sec=3)                # take 3 s: gentle
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = ARM_JOINTS
    goal.trajectory.points = [point]

    client.wait_for_server()
    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future)
    handle = send_future.result()
    if not handle.accepted:
        node.get_logger().error("goal rejected (check joint limits and names)")
        return
    result_future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    node.get_logger().info(f"done, error_code={result_future.result().result.error_code}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
