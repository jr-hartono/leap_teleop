# leap_teleop

Teleoperate a robot arm with your hand, using the original Leap Motion Controller and ROS 2.

Hold a key, move your hand, and the end effector follows. Release the key and the arm stops.

https://github.com/user-attachments/assets/e4c4ae80-b113-4bdc-a6f2-7dc940439933

## How it works

```
      Leap Motion               Keyboard
           │                        │
           ▼                        ▼
      leap_driver          leap_teleop_deadman
           │                        │
           └───────────┬────────────┘
                       ▼
              leap_teleop_mapper
                       │
                       ▼
leap_moveit_servo_bridge / leap_gripper_bridge
                       │
                       ▼
       MoveIt Servo / gripper controller
```

- `leap_driver` publishes the hands that the Ultraleap service tracks.
- `leap_teleop_deadman` reports whether the deadman key is held.
- `leap_teleop_mapper` filters the palm pose and the pinch. It latches the hand pose on the key
  press and, while the key is held, publishes how far each hand has moved since, scaled by
  `translation_scale` and `rotation_scale`, and the gripper closure from the pinch.
- `leap_moveit_servo_bridge` latches the tool pose on the same press and drives any arm with a
  MoveIt Servo setup toward the tool pose plus that motion, within the speed caps. The optional
  `leap_gripper_bridge` turns the closure into gripper commands.

| State | When | Motion |
|---|---|---|
| `idle` | key up | no |
| `engaged` | key held, hand tracked | yes |
| `hold` | key held, tracking lost or just recovered | no, until release and press |

When the key is released, the bridge stops publishing and Servo's `incoming_command_timeout`
halts the arm. Each press re-latches both poses, so the arm never jumps to where the hand went
while it was untracked.

| Package | Contents |
|---|---|
| `leap_teleop_msgs` | Message definitions |
| `leap_teleop_core` | Driver, deadman key and mapper nodes |
| `leap_teleop_bridge` | Servo and gripper bridges |
| `leap_teleop_viz` | RViz markers |
| `leap_teleop_bringup` | Launch file and default configuration |
| `leap_teleop_demos` | Simulated UR5e demos; optional |

| Topic | Type | Content |
|---|---|---|
| `/leap_teleop/hands` | `TrackingFrame` | Tracked hands from the device |
| `/leap_teleop/teleop_hand/<side>` | `TeleopHand` | Filtered hand pose and closure |
| `/leap_teleop/deadman` | `DeadmanState` | Whether the deadman key is held |
| `/leap_teleop/pose_delta/<side>` | `TeleopDelta` | Hand motion since the key press |
| `/leap_teleop/gripper/<side>` | `TeleopGripper` | Gripper closure from the pinch |
| `/leap_teleop/state/<side>` | `TeleopState` | `idle`, `engaged` or `hold` |
| `/leap_teleop/command/<side>` | `geometry_msgs/TwistStamped` | Twist sent to Servo |
| `/leap_teleop/markers` | `visualization_msgs/MarkerArray` | RViz markers |

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy
- Leap Motion Controller, tested with firmware v1.7.0
- Ultraleap Hand Tracking Service v5.17.1

## Install

1. Install the Ultraleap Hand Tracking Service v5.17.1.

   Ultraleap's apt repository, which hosted v5.17.1, is no longer available, so download it from the
   [Internet Archive](https://web.archive.org/web/20260124060130id_/https://repo.ultraleap.com/apt/pool/main/u/ultraleap-hand-tracking-service/ultraleap-hand-tracking-service_5.17.1.0-a9f25232-1.0_amd64.deb)
   and install it:

   ```bash
   sudo apt install ./ultraleap-hand-tracking-service_5.17.1.0-a9f25232-1.0_amd64.deb
   ```

   Optional: the Ultraleap Control Panel provides a GUI for viewing the camera feed and configuring
   the device. It came from the same repository and is also on the
   [Internet Archive](https://web.archive.org/web/20260124060130if_/https://repo.ultraleap.com/apt/pool/main/u/ultraleap-hand-tracking-control-panel/ultraleap-hand-tracking-control-panel_1125862.deb).

   Note: Ultraleap's download page offers a newer version, v6.2.0, but it does not work reliably
   with the device. That version reads the device's serial number over USB on every frame, and the
   device's firmware cannot keep up. After a few minutes the device either stops sending images,
   or drops off the service, and only a replug brings it back. Version 5.17.1 sends far fewer of
   these requests, but the device can still freeze, so step 4 installs a fix.

2. Allow your user to read the keyboard for the deadman key, then log out and back in:

   ```bash
   sudo usermod -aG input $USER
   ```

3. Clone into the `src` directory of a colcon workspace and build from the workspace root:

   ```bash
   source /opt/ros/jazzy/setup.bash
   git clone https://github.com/jr-hartono/leap_teleop.git src/leap_teleop
   rosdep install --from-paths src --ignore-src -y
   colcon build
   source install/setup.bash
   ```

4. Install the fix for the device freeze bug ([details](tools/leapd_fix/README.md)):

   ```bash
   sudo src/leap_teleop/tools/leapd_fix/install.sh
   ```

5. Check the setup. Each failed check prints its fix.

   ```bash
   src/leap_teleop/tools/check_setup.sh
   ```

## Install with Docker

This runs the Ultraleap service on any Linux distribution. You need Docker with Compose on an
x86_64 host, and the Ultraleap service must not run on the host.

1. Build the images. This downloads the service and includes the freeze fix:

   ```bash
   docker compose build
   ```

2. Start the service and accept the Ultraleap EULA once:

   ```bash
   docker compose up -d leapd
   docker compose exec leapd leapctl eula
   ```

3. Start a shell in the workspace:

   ```bash
   docker compose run --rm demos
   ```

   Run the commands from [Try the demo](#try-the-demo) in this shell.

To build the driver in your own image, build `leapd` first, then add these lines to your
Dockerfile to copy LeapC from it:

```dockerfile
COPY --from=leap_teleop/leapd /usr/include/LeapC.h /usr/include/
COPY --from=leap_teleop/leapd /usr/lib/ultraleap-hand-tracking-service/ /usr/lib/ultraleap-hand-tracking-service/
COPY --from=leap_teleop/leapd /usr/lib/x86_64-linux-gnu/cmake/LeapSDK/ /usr/lib/x86_64-linux-gnu/cmake/LeapSDK/
RUN ln -s /usr/lib/ultraleap-hand-tracking-service/libLeapC.so.5 /usr/lib/x86_64-linux-gnu/libLeapC.so.5 \
  && ln -s /usr/lib/ultraleap-hand-tracking-service/libLeapC.so /usr/lib/x86_64-linux-gnu/libLeapC.so
```

## Try the demo

The demos drive a simulated UR5e with a Robotiq 2F-85 gripper, so no robot is needed.

Hold **left Ctrl**, move your right hand above the device, and the arm follows. Pinch your
thumb and index finger to close the gripper. Release the key to stop. To re-centre, release,
move your hand back, and press again.

To run the arm on mock hardware, shown in RViz:

```bash
ros2 launch leap_teleop_demos demo_ur5e_2f85_mock.launch.py
```

To pick and place objects in a MuJoCo simulation:

```bash
ros2 launch leap_teleop_demos demo_ur5e_2f85_mujoco.launch.py
```

To reset the scene, release the key and run:

```bash
ros2 run leap_teleop_demos reset_scene
```

https://github.com/user-attachments/assets/34978feb-bf69-41a1-9aa5-f2b21584b10e

## Use it with your robot

1. Start your robot's MoveIt Servo, with conservative velocity and acceleration limits.
2. Copy [leap_teleop_defaults.yaml](leap_teleop_bringup/config/leap_teleop_defaults.yaml) and set:
   - `base_frame`, `tool_frame` and `planning_frame`. `tool_frame` must be the real TCP, because
     rotations pivot about it.
   - `cartesian_command_topic`, matching Servo's `cartesian_command_in_topic`.
   - `yaw`: 0 when the robot and the operator face the same way, 180 when they face each other.
3. Launch. `dry_run` defaults to true, which logs commands instead of sending them:

   ```bash
   ros2 launch leap_teleop_bringup teleop.launch.py params_file:=/path/to/my_arm.yaml
   ```

   Optional launch arguments:
   - `side`: `right` (default) or `left`, the hand that drives the arm.
   - `tracking_mode`: `desktop` (default) or `head_mounted`.
   - `gripper`: `true` starts the gripper bridge. Set `command_topic` to your gripper's
     `forward_command_controller`, and `open_position` and `closed_position` to its joint
     positions.
   - `rviz`: `true` opens RViz with the robot and the markers.

   The driver must share a network with the Ultraleap service. If the robot stack runs in a
   container, give it the host network, or run the driver and deadman on the host.

4. Switch Servo to twist input. Do this after every Servo start:

   ```bash
   ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
   ```

5. Watch `ros2 topic echo /leap_teleop/state/right`. Holding the key should give `engaged`, and
   losing the hand `hold` until you release and press again.
6. Relaunch with `dry_run:=false`. The arm should now move in response to the hand's motion. Check that
   releasing the key stops the arm.

## Visualization

Launching with `rviz:=true` opens an RViz window with the robot and the `leap_teleop_viz` markers.
- Grey axes: the tool pose when the key was pressed.
- Solid axes: the target the arm drives to.
- Yellow and magenta arrows: the linear and angular velocity.
- Hands: the tracked skeleton, with a ball from white (open) to black (closed) for the gripper.

## Tuning

Tune in simulation first and change one parameter at a time. All of these can be changed with
`ros2 param set` or via `rqt_reconfigure` while running.

| Symptom | Parameter | Change |
|---|---|---|
| Jitter | `filter_min_cutoff` | Decrease |
| Lag on all motion | `filter_min_cutoff` | Increase |
| Lag on fast motion only | `filter_beta` | Increase |
| Drift while the hand is still | `deadband_translation`, `deadband_rotation` | Increase |
| Gripper does not fully close or open | `pinch_closed_mm`, `pinch_open_mm` | Adjust to your hand |
| Arm travels too little or too much | `translation_scale`, `rotation_scale` | Adjust |
| Sluggish or twitchy response | `kp_linear`, `kp_angular` | Increase or decrease |
| Motion too fast | `max_linear_velocity`, `max_angular_velocity` | Decrease |

## Develop

```bash
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

Building `leap_driver` requires the Ultraleap service to be installed. Parameters
are defined with `generate_parameter_library` in each package's `config/*_parameters.yaml`.
C++ is formatted with [.clang-format](.clang-format), and Python with `ruff format`.

## License

Apache-2.0
