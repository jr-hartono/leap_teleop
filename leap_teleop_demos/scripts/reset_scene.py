#!/usr/bin/env python3
"""Put the MuJoCo demo's arm, gripper and objects back to their start poses.

The controllers are restarted around the reset, since they would otherwise keep commanding
their pre-reset positions.
"""

import sys

import rclpy
from controller_manager_msgs.srv import SwitchController
from mujoco_ros2_control_msgs.srv import ResetWorld

CONTROLLERS = ["joint_trajectory_controller", "gripper_controller"]
SWITCH_SERVICE = "/controller_manager/switch_controller"
RESET_SERVICE = "/mujoco_ros2_control_node/reset_world"
TIMEOUT = 5.0


def call(node, client, request):
    if not client.wait_for_service(timeout_sec=TIMEOUT):
        raise RuntimeError(
            f"{client.srv_name} not available; is the MuJoCo demo running?"
        )
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=TIMEOUT)
    if future.result() is None:
        raise RuntimeError(f"{client.srv_name} did not answer")
    return future.result()


def switch(node, client, activate):
    request = SwitchController.Request()
    if activate:
        request.activate_controllers = CONTROLLERS
    else:
        request.deactivate_controllers = CONTROLLERS
    request.strictness = SwitchController.Request.STRICT
    if not call(node, client, request).ok:
        verb = "activate" if activate else "deactivate"
        raise RuntimeError(f"cannot {verb} {', '.join(CONTROLLERS)}")


def main():
    rclpy.init()
    node = rclpy.create_node("reset_scene")
    switch_client = node.create_client(SwitchController, SWITCH_SERVICE)
    reset_client = node.create_client(ResetWorld, RESET_SERVICE)
    try:
        switch(node, switch_client, activate=False)
        try:
            response = call(node, reset_client, ResetWorld.Request())
            if not response.success:
                raise RuntimeError(response.message)
        finally:
            # Active controllers hold the pose they start in.
            switch(node, switch_client, activate=True)
        node.get_logger().info("scene reset")
        return 0
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
