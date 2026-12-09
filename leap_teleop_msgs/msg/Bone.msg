# One bone of a tracked hand, in leap_device_frame.

geometry_msgs/Point prev_joint  # m, the end nearer the elbow
geometry_msgs/Point next_joint  # m, the end nearer the fingertip
float32 width  # m, average width of the flesh around the bone
# z points from next_joint to prev_joint, y out of the back of the hand, x across the bone
geometry_msgs/Quaternion orientation
