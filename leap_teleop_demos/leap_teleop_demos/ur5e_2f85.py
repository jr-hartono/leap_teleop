"""Launch pieces shared by the UR5e + Robotiq 2F-85 demos.

Each demo launch file adds its own ros2_control hardware to these.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

CONTROLLER = "joint_trajectory_controller"
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
# Elbow bent, tool pointing down: away from the singularities of UR's default pose.
START_POSE = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]


def share_path(*parts):
    return os.path.join(get_package_share_directory("leap_teleop_demos"), *parts)


def config_path(name):
    return share_path("config", "demo_ur5e_2f85", name)


def load_yaml(path):
    with open(path) as file:
        return yaml.safe_load(file)


def robot_description(hardware):
    """URDF with the ros2_control hardware given: mock | mujoco."""
    import xacro

    return xacro.process_file(
        config_path("robot.urdf.xacro"), mappings={"hardware": hardware}
    ).toxml()


def robot_nodes(robot_description, use_sim_time=False):
    """robot_state_publisher, controller spawner and Servo: every node but the controller manager."""
    import xacro

    robot_description_semantic = xacro.process_file(
        config_path("robot.srdf.xacro")
    ).toxml()
    # Arm kinematics and acceleration limits come with the UR MoveIt config.
    ur_moveit_config = os.path.join(
        get_package_share_directory("ur_moveit_config"), "config"
    )
    servo_parameters = {
        "use_sim_time": use_sim_time,
        "robot_description": robot_description,
        "robot_description_semantic": robot_description_semantic,
        "robot_description_kinematics": load_yaml(
            os.path.join(ur_moveit_config, "kinematics.yaml")
        ),
        "robot_description_planning": load_yaml(
            os.path.join(ur_moveit_config, "joint_limits.yaml")
        ),
        "moveit_servo": load_yaml(config_path("servo.yaml")),
    }
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[
                {"robot_description": robot_description, "use_sim_time": use_sim_time}
            ],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                CONTROLLER,
                "gripper_controller",
                "--controller-manager",
                "/controller_manager",
            ],
        ),
        Node(
            package="moveit_servo",
            executable="servo_node",
            parameters=[servo_parameters],
            output="screen",
        ),
    ]


def startup_actions():
    """Switch Servo to twist commands, then move the arm to its start pose."""
    # Servo ignores command_in_type from YAML and must be switched to TWIST (1) at runtime.
    # The call blocks until Servo is up.
    switch_to_twist = ExecuteProcess(
        cmd=[
            "ros2",
            "service",
            "call",
            "/servo_node/switch_command_type",
            "moveit_msgs/srv/ServoCommandType",
            "{command_type: 1}",
        ]
    )
    # Servo waits until the joint state changes, which a still mock arm never does on its own.
    move_to_start_pose = ExecuteProcess(
        cmd=[
            "ros2",
            "action",
            "send_goal",
            f"/{CONTROLLER}/follow_joint_trajectory",
            "control_msgs/action/FollowJointTrajectory",
            yaml.safe_dump(
                {
                    "trajectory": {
                        "joint_names": JOINTS,
                        "points": [
                            {"positions": START_POSE, "time_from_start": {"sec": 2}}
                        ],
                    }
                },
                default_flow_style=True,
            ),
        ]
    )
    return [
        switch_to_twist,
        RegisterEventHandler(
            OnProcessExit(target_action=switch_to_twist, on_exit=[move_to_start_pose])
        ),
    ]


def params_file_argument():
    return DeclareLaunchArgument(
        "params_file",
        default_value=config_path("leap_teleop.yaml"),
        description="leap_teleop parameter file. A copy should keep the demo's "
        "tool frames and gripper range.",
    )


def teleop(use_sim_time=False, rviz_config=None):
    """leap_teleop with the Servo and gripper bridges live.

    The demo launch file declares the rviz argument with its own default. Without rviz_config,
    RViz opens leap_teleop_viz's own config.
    """
    launch_arguments = {
        "dry_run": "false",
        "gripper": "true",
        "params_file": LaunchConfiguration("params_file"),
        "rviz": LaunchConfiguration("rviz"),
        "use_sim_time": str(use_sim_time).lower(),
    }
    if rviz_config:
        launch_arguments["rviz_config"] = rviz_config
    return IncludeLaunchDescription(
        [FindPackageShare("leap_teleop_bringup"), "/launch/teleop.launch.py"],
        launch_arguments=launch_arguments.items(),
    )
