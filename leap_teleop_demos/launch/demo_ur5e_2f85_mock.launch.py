"""Demo: drive a UR5e with a Robotiq 2F-85 on ros2_control mock hardware with the Leap controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

from leap_teleop_demos import ur5e_2f85


def robot(context):
    robot_description = ur5e_2f85.robot_description("mock")
    return [
        *ur5e_2f85.robot_nodes(robot_description),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[ur5e_2f85.config_path("controllers.yaml")],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            ur5e_2f85.params_file_argument(),
            # Mock hardware has no viewer of its own: RViz is the only way to see the arm.
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start leap_teleop_viz and an RViz window with the arm and markers.",
            ),
            OpaqueFunction(function=robot),
            *ur5e_2f85.startup_actions(),
            ur5e_2f85.teleop(),
        ]
    )
