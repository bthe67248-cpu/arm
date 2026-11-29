# bringup.launch.py - robot_state_publisher + ros2_control + controllers + RViz
# Run: ros2 launch arm_description bringup.launch.py hw:=mock   (or hw:=real)
# Add rviz:=false when MoveIt brings its own RViz. For Gazebo use sim.launch.py.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hw = LaunchConfiguration("hw")
    pkg = FindPackageShare("arm_description")
    xacro_file = PathJoinSubstitution([pkg, "urdf", "arm.urdf.xacro"])
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " hw:=", hw]), value_type=str)
    controllers = PathJoinSubstitution([pkg, "config", "controllers.yaml"])

    return LaunchDescription([
        DeclareLaunchArgument("hw", default_value="mock",
                              description="mock or real (use sim.launch.py for Gazebo)"),
        DeclareLaunchArgument("rviz", default_value="true",
                              description="start RViz here (false when MoveIt starts its own)"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers],
             remappings=[("~/robot_description", "/robot_description")],
             output="screen"),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller"]),
        Node(package="rviz2", executable="rviz2",
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
