#ifndef SCENIC_INTERPRETER__COLLISION_FOOTPRINT_HPP_
#define SCENIC_INTERPRETER__COLLISION_FOOTPRINT_HPP_

#include <algorithm>
#include <array>
#include <cmath>

#include <geometry_msgs/msg/pose.hpp>
#include <traffic_simulator_msgs/msg/bounding_box.hpp>

namespace scenic_interpreter::collision_detection {

struct Vector2d {
  double x;
  double y;
};

struct OrientedFootprint2d {
  Vector2d center;
  Vector2d longitudinal_axis;
  Vector2d lateral_axis;
  double half_length;
  double half_width;
};

inline double dot(const Vector2d &lhs, const Vector2d &rhs) {
  return lhs.x * rhs.x + lhs.y * rhs.y;
}

inline double approximateCollisionRadius(const double length, const double width,
                                         const double fallback_radius) {
  if (length <= 0.0 || width <= 0.0) {
    return fallback_radius;
  }
  return 0.5 * std::hypot(length, width);
}

inline double headingFromQuaternion(
    const geometry_msgs::msg::Quaternion &orientation) {
  const double siny_cosp =
      2.0 * ((orientation.w * orientation.z) + (orientation.x * orientation.y));
  const double cosy_cosp =
      1.0 - 2.0 * ((orientation.y * orientation.y) +
                   (orientation.z * orientation.z));
  return std::atan2(siny_cosp, cosy_cosp);
}

inline OrientedFootprint2d
makeFootprint2d(const geometry_msgs::msg::Pose &pose,
                const traffic_simulator_msgs::msg::BoundingBox &bounding_box,
                const double fallback_radius) {
  const double length = bounding_box.dimensions.x > 0.0
                            ? bounding_box.dimensions.x
                            : fallback_radius * 2.0;
  const double width = bounding_box.dimensions.y > 0.0
                           ? bounding_box.dimensions.y
                           : fallback_radius * 2.0;

  const double heading = headingFromQuaternion(pose.orientation);
  const double cos_heading = std::cos(heading);
  const double sin_heading = std::sin(heading);
  const Vector2d longitudinal_axis = {.x = cos_heading, .y = sin_heading};
  const Vector2d lateral_axis = {.x = -sin_heading, .y = cos_heading};

  // Bounding-box center is expressed in the entity local frame. Vehicles use a
  // rear-axle reference, so we must shift the collision footprint forward.
  const Vector2d center = {
      .x = pose.position.x +
           bounding_box.center.x * longitudinal_axis.x +
           bounding_box.center.y * lateral_axis.x,
      .y = pose.position.y +
           bounding_box.center.x * longitudinal_axis.y +
           bounding_box.center.y * lateral_axis.y,
  };

  return OrientedFootprint2d{
      .center = center,
      .longitudinal_axis = longitudinal_axis,
      .lateral_axis = lateral_axis,
      .half_length = length * 0.5,
      .half_width = width * 0.5,
  };
}

inline double projectionRadius(const OrientedFootprint2d &footprint,
                               const Vector2d &axis) {
  return footprint.half_length *
             std::abs(dot(axis, footprint.longitudinal_axis)) +
         footprint.half_width * std::abs(dot(axis, footprint.lateral_axis));
}

inline bool footprintsOverlap(const OrientedFootprint2d &lhs,
                              const OrientedFootprint2d &rhs) {
  const Vector2d center_delta = {
      .x = rhs.center.x - lhs.center.x,
      .y = rhs.center.y - lhs.center.y,
  };
  const std::array<Vector2d, 4> separating_axes = {
      lhs.longitudinal_axis,
      lhs.lateral_axis,
      rhs.longitudinal_axis,
      rhs.lateral_axis,
  };

  for (const auto &axis : separating_axes) {
    const double center_projection = std::abs(dot(center_delta, axis));
    const double support = projectionRadius(lhs, axis) +
                           projectionRadius(rhs, axis);
    if (center_projection > support) {
      return false;
    }
  }
  return true;
}

} // namespace scenic_interpreter::collision_detection

#endif // SCENIC_INTERPRETER__COLLISION_FOOTPRINT_HPP_
