"""Benchmark KDL vs TRAC-IK on random reachable poses of a chain.

Example (UR arm):
  ros2 launch trac_ik_examples ik_tests.launch.py \
    urdf_file:=$(ros2 pkg prefix ur_description)/share/ur_description/urdf/ur.urdf.xacro \
    xacro_args:="ur_type:=ur5e name:=ur" chain_start:=base_link chain_end:=tool0
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_urdf = PathJoinSubstitution(
        [FindPackageShare("moveit_resources_panda_description"), "urdf", "panda.urdf"])

    args = [
        DeclareLaunchArgument("urdf_file", default_value=default_urdf,
                              description="URDF or xacro file of the robot"),
        DeclareLaunchArgument("xacro_args", default_value="",
                              description="Extra xacro arguments, e.g. 'ur_type:=ur5e name:=ur'"),
        DeclareLaunchArgument("chain_start", default_value="panda_link0"),
        DeclareLaunchArgument("chain_end", default_value="panda_link8"),
        DeclareLaunchArgument("num_samples", default_value="1000"),
        DeclareLaunchArgument("timeout", default_value="0.005"),
    ]

    robot_description = ParameterValue(
        Command(["xacro ", LaunchConfiguration("urdf_file"), " ", LaunchConfiguration("xacro_args")]),
        value_type=str)

    node = Node(
        package="trac_ik_examples",
        executable="ik_tests",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "chain_start": LaunchConfiguration("chain_start"),
            "chain_end": LaunchConfiguration("chain_end"),
            "num_samples": ParameterValue(LaunchConfiguration("num_samples"), value_type=int),
            "timeout": ParameterValue(LaunchConfiguration("timeout"), value_type=float),
            "urdf_param": "robot_description",
        }],
    )
    return LaunchDescription(args + [node])
