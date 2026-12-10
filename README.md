# leap_teleop

Teleoperate a robot arm with your hand, using the original Leap Motion Controller and ROS 2.

Hold a key, move your hand, and the end effector follows. Release the key and the arm stops.

```
Leap → leap_driver → leap_teleop_mapper → leap_moveit_servo_bridge → MoveIt Servo
        raw hands   filtering + pose delta  robot-specific twist
```

Only the bridges know about the robot. `leap_moveit_servo_bridge` drives any arm that has a
MoveIt Servo setup. The optional `leap_gripper_bridge` drives a gripper from the pinch, through a
`forward_command_controller`.

| Package | Contents |
|---|---|
| `leap_teleop_msgs` | Message definitions |
| `leap_teleop_core` | `leap_driver`, `leap_teleop_deadman`, `leap_teleop_mapper` nodes |
| `leap_teleop_bridge` | `leap_moveit_servo_bridge` and `leap_gripper_bridge` nodes |
| `leap_teleop_viz` | `leap_teleop_viz` node, RViz markers |
| `leap_teleop_bringup` | Launch file and default configuration |
| `leap_teleop_demos` | Demos with a simulated UR5e and Robotiq 2F-85; optional |

| Topic | Type | From | Content |
|---|---|---|---|
| `/leap_teleop/hands` | `TrackingFrame` | driver | All tracked hands as `ultraleap-hand-tracking-service` reports them, in the device frame, with pinch and grab values, and the tracking mode; the mapper's input |
| `/leap_teleop/teleop_hand/<side>` | `TeleopHand` | mapper | Filtered palm pose in the operator frame and filtered closure, while the hand is visible |
| `/leap_teleop/deadman` | `DeadmanState` | deadman | Whether the deadman key is held |
| `/leap_teleop/pose_delta/<side>` | `TeleopDelta` | mapper | Pose change since engagement; the bridge's input |
| `/leap_teleop/gripper/<side>` | `TeleopGripper` | mapper | Gripper closure from 0 (open) to 1 (closed), from the pinch; published only while engaged; the gripper bridge's input |
| `/leap_teleop/state/<side>` | `TeleopState` | mapper | `idle`, `engaged` or `hold`, with the reason |
| `/leap_teleop/command/<side>` | `geometry_msgs/TwistStamped` | bridge | Twist the bridge computed, also in dry run |
| `/leap_teleop/markers` | `visualization_msgs/MarkerArray` | viz | RViz markers of the command and the hands |

The Servo bridge publishes `geometry_msgs/TwistStamped` on `cartesian_command_topic`
(default `/servo_node/delta_twist_cmds`). The gripper bridge publishes `std_msgs/Float64MultiArray`
with one joint position on `command_topic` (default `/gripper_controller/commands`).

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

2. Allow your user to read the keyboard, which is used as the deadman key. Log out and back in
   afterwards.

   ```bash
   sudo usermod -aG input $USER
   ```

3. Clone into the `src` directory of a colcon workspace, then build from the workspace root:

   ```bash
   source /opt/ros/jazzy/setup.bash
   git clone https://github.com/jr-hartono/leap_teleop.git src/leap_teleop
   rosdep install --from-paths src --ignore-src -y
   colcon build
   source install/setup.bash
   ```

4. Install the fix for the device freeze from the workspace root. The device's firmware can freeze
   when the service asks for its name while it streams video. See
   [tools/leapd_fix](tools/leapd_fix/README.md) for the details.

   ```bash
   sudo src/leap_teleop/tools/leapd_fix/install.sh
   ```

5. Check the setup from the workspace root. Each failed check prints its fix.

   ```bash
   src/leap_teleop/tools/check_setup.sh
   ```

## Try the demo

The demos drive a simulated UR5e with a Robotiq 2F-85 gripper, so no robot is needed. The first
runs on ros2_control mock hardware:

```bash
ros2 launch leap_teleop_demos demo_ur5e_2f85_mock.launch.py
```



https://github.com/user-attachments/assets/e4c4ae80-b113-4bdc-a6f2-7dc940439933



The second runs in MuJoCo, with some objects to try pick and place:

```bash
ros2 launch leap_teleop_demos demo_ur5e_2f85_mujoco.launch.py
```



https://github.com/user-attachments/assets/34978feb-bf69-41a1-9aa5-f2b21584b10e



The MuJoCo viewer opens beside RViz; closing it ends the demo. A wrist camera and a front camera
publish colour images on `/wrist_camera/color/image_raw` and `/front_camera/color/image_raw`, and
RViz shows both.

To put the arm, gripper and objects back to their start poses, release the deadman key and run:

```bash
ros2 run leap_teleop_demos reset_scene
```

The demos' robot, controllers and Servo setup are in
[config/demo_ur5e_2f85](leap_teleop_demos/config/demo_ur5e_2f85), and the MuJoCo scene is in
[mujoco](leap_teleop_demos/mujoco).

Hold **left Ctrl**, move your right hand above the device, and the arm follows. Pinch your
thumb and index finger to close the gripper. Release the key to stop; the gripper keeps its last
position. To re-centre, release, move your hand back, and press again.

The deadman listens on every keyboard it can read; the log lists them as `listening on
keyboard ...`. To use only one, copy the demo's
[leap_teleop.yaml](leap_teleop_demos/config/demo_ur5e_2f85/leap_teleop.yaml), set `device` to
its `/dev/input/by-id/...-event-kbd` path, and add `params_file:=/path/to/copy.yaml` to the launch
command.

## Use it with your robot

1. Start your robot's MoveIt Servo, with conservative velocity and acceleration limits.
2. Copy [leap_teleop_defaults.yaml](leap_teleop_bringup/config/leap_teleop_defaults.yaml) and set:
   - `base_frame`, `tool_frame` and `planning_frame`. `tool_frame` must be the real TCP, because
     rotations pivot about its origin.
   - `cartesian_command_topic`, matching Servo's `cartesian_command_in_topic`.
   - `yaw`: 0 when the robot and the operator face the same way, 180 when the arm faces the
     operator across the desk.
3. Launch. `dry_run` defaults to true, which logs commands instead of sending them to Servo:

   ```bash
   ros2 launch leap_teleop_bringup teleop.launch.py params_file:=/path/to/my_arm.yaml
   ```

   These launch arguments set values for the nodes:
   - `side`: `right` (default) or `left`, the hand the bridges and the viz's arm markers follow.
     The mapper processes both hands.
   - `tracking_mode`: the mode the driver requests from `ultraleap-hand-tracking-service`,
     `desktop` (default) with the cameras facing up and LED facing the operator, or
     `head_mounted` with cameras facing forward and the LED facing down. Only the driver reads
     it; the mapper takes the mode the service reports from the tracking frame.
   - `gripper`: `true` starts `leap_gripper_bridge`; default `false`. Set `command_topic` to
     your gripper's `forward_command_controller`, and `open_position` and `closed_position` to
     its joint positions at closure 0 and 1. The bridge maps the closure linearly between them.
     `max_velocity` caps how fast the command moves toward the target, 0.5 joint units per
     second by default. Set it to 0 if your gripper's controller already limits its speed.
     `dry_run` applies to it too.

4. Select Servo's twist input. Servo ignores `command_in_type` in YAML, so do this after every
   Servo start. Also make sure the controller behind Servo's `command_out_topic` is active.

   ```bash
   ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
   ```

5. Check the states with `ros2 topic echo /leap_teleop/state/right` (`left` for the other hand):

   | Do | Expect |
   |---|---|
   | Hand in view, key up | `state: idle`, `hand_present: true` |
   | Hold the key | `state: engaged` |
   | Pull the hand away, key held | `state: hold` |
   | Return the hand, key held | still `hold`, `reason: retrigger_required` |
   | Release and press again | `state: engaged` |

6. Hold the key, move, and release. The bridge log stops printing `dry_run twist: ...`.
7. Only then relaunch with `dry_run:=false` and repeat step 6. Releasing the key must stop the
   arm. Keep the operator outside the arm's reach.
8. Raise the speed caps in small steps while running, checking each time that release stops the
   arm:

   ```bash
   ros2 param set /leap_teleop/leap_moveit_servo_bridge max_linear_velocity 0.1
   ```

## Visualization

Add `rviz:=true` to `teleop.launch.py` (the demos set it by default) to open an RViz window with the robot and the
`leap_teleop_viz` markers.

- Grey axes: the tool pose latched on the key press.
- Solid axes: the target the bridge drives to.
- Faded axes: the target without `translation_scale` and `rotation_scale`.
- Yellow and magenta arrows at the tool: the linear and angular twist.
- Hands, drawn at `leap_operator_frame_offset`: faded axes and a white skeleton raw from the
  controller, labelled L or R, and solid axes after filtering, with a ball from white (open) to
  black (closed) showing the gripper closure.

## Tuning

Tune in dry run first and change one parameter at a time. All of these can be changed with
`ros2 param set` while running; `ros2 param describe <node> <param>` shows the range.

| Symptom | Parameter | Change |
|---|---|---|
| Jitter | `filter_min_cutoff` | Decrease |
| Lag on all motion | `filter_min_cutoff` | Increase |
| Lag on fast motion only | `filter_beta` | Increase |
| Drift while the hand is still | `deadband_translation`, `deadband_rotation` | Increase |
| Chatter at the edge of the deadband | `deadband_hysteresis` | Increase |
| Gripper does not fully close or open | `pinch_closed_mm`, `pinch_open_mm` | Adjust to your hand |
| Gripper target jitters or lags | `gripper_filter_min_cutoff`, `gripper_filter_beta`, `gripper_deadband` | Adjust |
| Gripper closes the wrong way or overshoots its range | `open_position`, `closed_position` | Match your gripper joint |
| Arm travels too little or too much | `translation_scale`, `rotation_scale` | Adjust |
| Sluggish or twitchy response | `kp_linear`, `kp_angular` | Increase or decrease |
| Motion too fast | `max_linear_velocity`, `max_angular_velocity` | Decrease |

A wrong `yaw` gives wrong directions, which no gain fixes. Palm orientation is noisiest when the
palm is edge-on to the camera.

## How it works

The driver only relays what `ultraleap-hand-tracking-service` reports, in the device frame,
together with the tracking mode the service reports; its `tracking_mode` only selects the mode it
requests. The mapper processes both hands, each with its own filters and state; one deadman key
engages both. For each hand it maps the palm into an operator frame following
[REP 103](https://www.ros.org/reps/rep-0103.html) (x forward, y left, z up), which depends on the
reported tracking mode, and filters the pose and the pinch closure. It publishes the result as
`teleop_hand/<side>`, rotates the pose into the robot's base axes by `yaw`, and gates the gripper
closure with `gripper_deadband` while engaged; the gripper bridge maps each closure it sends
onto the joint range. When the key is pressed, it latches the hand pose
and publishes the change since then, with the translation multiplied by `translation_scale` and
the rotation angle multiplied by `rotation_scale`. The bridge latches the tool pose from TF on the
same press, adds the translation, applies the rotation about the tool origin, and drives Servo
with a P controller clamped to the speed caps. If the tracking mode changes while running, for
example because another application sets it, the mapper drops both hands and goes to hold; press
the key again to resume.

| State | When | Motion |
|---|---|---|
| `idle` | key up, or `hold_timeout` expired | no |
| `engaged` | key held, hand tracked and fresh | yes |
| `hold` | key held, tracking lost or just recovered | no, until release and press |

Releasing the key stops the deltas. The bridge then stops publishing and Servo's
`incoming_command_timeout` halts the arm. A new press re-latches both poses, so the arm never
jumps to where the hand went while it was untracked.

The bridge stops publishing 0.1 s after the last fresh delta, so Servo's
`incoming_command_timeout` must be at least 0.1 s, which is its default.

LeapC talks to `ultraleap-hand-tracking-service` on the same host. If the robot stack runs in a
container, run the driver and deadman on the host and the rest in the container.

## Planned

- Gripper latching: on engage, the gripper waits until the finger closure crosses the last
  commanded closure before it follows, instead of jumping to the current closure.
- Dual-arm control: the left and right hands each drive one arm.
- Demo with the arms of a Unitree G1 humanoid.

## Develop

```bash
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

The workspace builds without the Ultraleap service. Only `leap_driver` is skipped.

Each node's parameters are defined in its package's `config/*_parameters.yaml`, which sets types,
defaults, ranges and whether a parameter can change at runtime. CI checks
`leap_teleop_defaults.yaml` and the demo's `leap_teleop.yaml` against these definitions with `generate_parameter_library_validate --strict`; see
[the workflow](.github/workflows/build-and-test.yml) for the command.

C++ is formatted with the repo's [.clang-format](.clang-format), and Python with `ruff format`.

## License

Apache-2.0
