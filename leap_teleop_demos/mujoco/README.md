# MuJoCo models

`universal_robots_ur5e/` and `robotiq_2f85/` are copied from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) at commit
`526cc497b73413ecd990200b926be9357c6e6b26`: the model XML, the meshes in `assets/` and
the LICENSE.

Changes to the copies:

- `ur5e.xml`: mounts the gripper on `wrist_3_link`, at `attachment_site`, with the prefix
  `robotiq_85_`. Adds a mock wrist camera. Adds the keyframe `start`, the demo's start pose, as keyframe 0. Stiffens the arm's
  actuators to reduce lag.
- `2f85.xml`: renames `left_driver_joint` to `left_knuckle_joint`, so with the prefix it matches the
  URDF's `robotiq_85_left_knuckle_joint`. Renames `fingers_actuator` to the same joint name, which
  `mujoco_ros2_control` requires for a tendon actuator, and changes its control from 0–255 to the joint
  angle 0–0.8 rad. The force is unchanged.
