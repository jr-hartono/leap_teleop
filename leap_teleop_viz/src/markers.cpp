#include "leap_teleop_viz/markers.hpp"

#include "leap_teleop_core/frames.hpp"

namespace leap_teleop::viz {

std_msgs::msg::ColorRGBA color(float r, float g, float b, float a) {
  std_msgs::msg::ColorRGBA rgba;
  rgba.r = r;
  rgba.g = g;
  rgba.b = b;
  rgba.a = a;
  return rgba;
}

TransformDelta unscale_delta(const TransformDelta& delta, double translation_scale,
                             double rotation_scale) {
  TransformDelta unscaled = delta;
  if (translation_scale > 0.0) {
    unscaled.translation = delta.translation / translation_scale;
  }
  if (rotation_scale > 0.0) {
    unscaled.rotation = quaternion_power(delta.rotation, 1.0 / rotation_scale);
  }
  return unscaled;
}

visualization_msgs::msg::Marker arrow(const Eigen::Vector3d& start, const Eigen::Vector3d& vector,
                                      double diameter, const std_msgs::msg::ColorRGBA& rgba) {
  visualization_msgs::msg::Marker marker;
  marker.type = visualization_msgs::msg::Marker::ARROW;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.points.push_back(point_to_msg(start));
  marker.points.push_back(point_to_msg(start + vector));
  // With points: shaft diameter, head diameter, head length.
  marker.scale.x = diameter;
  marker.scale.y = 2.0 * diameter;
  marker.scale.z = 3.0 * diameter;
  marker.color = rgba;
  return marker;
}

namespace {

std::array<visualization_msgs::msg::Marker, 3> axes_with_colors(
    const geometry_msgs::msg::Pose& pose, double length, double diameter,
    const std::array<std_msgs::msg::ColorRGBA, 3>& colors) {
  const Eigen::Vector3d origin = point_from_msg(pose.position);
  const Eigen::Matrix3d rotation = quaternion_from_msg(pose.orientation).toRotationMatrix();
  std::array<visualization_msgs::msg::Marker, 3> markers;
  for (int axis = 0; axis < 3; ++axis) {
    markers[axis] = arrow(origin, length * rotation.col(axis), diameter, colors[axis]);
  }
  return markers;
}

}  // namespace

std::array<visualization_msgs::msg::Marker, 3> axes(const geometry_msgs::msg::Pose& pose,
                                                    double length, double diameter, float alpha) {
  return axes_with_colors(pose, length, diameter,
                          {color(1.0F, 0.0F, 0.0F, alpha), color(0.0F, 1.0F, 0.0F, alpha),
                           color(0.0F, 0.0F, 1.0F, alpha)});
}

std::array<visualization_msgs::msg::Marker, 3> axes(const geometry_msgs::msg::Pose& pose,
                                                    double length, double diameter,
                                                    const std_msgs::msg::ColorRGBA& rgba) {
  return axes_with_colors(pose, length, diameter, {rgba, rgba, rgba});
}

std::array<visualization_msgs::msg::Marker, 2> skeleton(const leap_teleop_msgs::msg::Hand& hand,
                                                        double line_width, double joint_diameter,
                                                        const std_msgs::msg::ColorRGBA& rgba) {
  visualization_msgs::msg::Marker lines;
  lines.type = visualization_msgs::msg::Marker::LINE_LIST;
  lines.action = visualization_msgs::msg::Marker::ADD;
  lines.pose.orientation.w = 1.0;
  lines.scale.x = line_width;
  lines.color = rgba;
  visualization_msgs::msg::Marker joints = lines;
  joints.type = visualization_msgs::msg::Marker::SPHERE_LIST;
  joints.scale.x = joints.scale.y = joints.scale.z = joint_diameter;

  const auto segment = [&lines](const geometry_msgs::msg::Point& from,
                                const geometry_msgs::msg::Point& to) {
    lines.points.push_back(from);
    lines.points.push_back(to);
  };
  // Like Ultraleap's Capsule Hand: a sphere at the far end of each bone, except that the thumb
  // starts at the base of the index metacarpal. The palm's outline is the index metacarpal, the
  // knuckles, the pinky metacarpal and the base of the palm.
  std::array<std::array<geometry_msgs::msg::Point, 4>, 5> spheres;
  for (std::size_t finger = 0; finger < hand.digits.size(); ++finger) {
    for (std::size_t bone = 0; bone < 4; ++bone) {
      spheres[finger][bone] = hand.digits[finger].bones[bone].next_joint;
    }
  }
  const auto& index_base = hand.digits[1].bones[0].prev_joint;
  const auto& pinky_base = hand.digits[4].bones[0].prev_joint;
  spheres[0][0] = index_base;
  for (const auto& finger : spheres) {
    joints.points.insert(joints.points.end(), finger.begin(), finger.end());
    for (std::size_t joint = 0; joint + 1 < finger.size(); ++joint) {
      segment(finger[joint], finger[joint + 1]);
    }
  }
  joints.points.push_back(pinky_base);
  segment(index_base, spheres[1][0]);
  for (std::size_t finger = 1; finger + 1 < spheres.size(); ++finger) {
    segment(spheres[finger][0], spheres[finger + 1][0]);
  }
  segment(pinky_base, spheres[4][0]);
  segment(pinky_base, index_base);
  // The forearm as a box 0.7 times the arm's width, its wrist end pulled back 5% of its length,
  // like the Capsule Hand. The bone's x axis points across the arm.
  const Eigen::Vector3d half_width =
      0.35 * hand.arm.width *
      (quaternion_from_msg(hand.arm.orientation) * Eigen::Vector3d::UnitX());
  const Eigen::Vector3d elbow = point_from_msg(hand.arm.prev_joint);
  const Eigen::Vector3d wrist =
      point_from_msg(hand.arm.next_joint) - 0.05 * (point_from_msg(hand.arm.next_joint) - elbow);
  const std::array<geometry_msgs::msg::Point, 4> corners = {
      point_to_msg(elbow - half_width), point_to_msg(wrist - half_width),
      point_to_msg(wrist + half_width), point_to_msg(elbow + half_width)};
  for (std::size_t corner = 0; corner < corners.size(); ++corner) {
    segment(corners[corner], corners[(corner + 1) % corners.size()]);
    joints.points.push_back(corners[corner]);
  }
  return {lines, joints};
}

geometry_msgs::msg::Transform base_to_operator(double yaw_deg, const Eigen::Vector3d& offset) {
  geometry_msgs::msg::Transform transform;
  transform.translation = vector_to_msg(offset);
  transform.rotation = quaternion_to_msg(Eigen::Quaterniond(yaw_rotation(yaw_deg)));
  return transform;
}

}  // namespace leap_teleop::viz
