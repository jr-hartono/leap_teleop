"""Demo: drive a UR5e with a Robotiq 2F-85 in a MuJoCo pick-and-place scene with the Leap controller."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch_ros.actions import Node

from leap_teleop_demos import ur5e_2f85


def robot(context):
    robot_description = ur5e_2f85.robot_description("mujoco")
    return [
        *ur5e_2f85.robot_nodes(robot_description, use_sim_time=True),
        # Controller manager and simulation in one process. It opens the MuJoCo viewer and publishes
        # /clock and the camera images.
        Node(
            package="mujoco_ros2_control",
            executable="ros2_control_node",
            parameters=[
                {"use_sim_time": True},
                ur5e_2f85.config_path("controllers.yaml"),
                ur5e_2f85.config_path("mujoco_plugins.yaml"),
            ],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
            # Closing the viewer ends the demo.
            on_exit=Shutdown(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            ur5e_2f85.params_file_argument(),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Start leap_teleop_viz and an RViz window with the arm, the markers "
                "and the camera images.",
            ),
            OpaqueFunction(function=robot),
            *ur5e_2f85.startup_actions(),
            ur5e_2f85.teleop(
                use_sim_time=True,
                rviz_config=ur5e_2f85.share_path("rviz", "ur5e_2f85_mujoco.rviz"),
            ),
        ]
    )
