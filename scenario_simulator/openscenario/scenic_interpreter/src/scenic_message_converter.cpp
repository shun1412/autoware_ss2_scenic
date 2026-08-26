// Copyright 2025 Shun Lab. All rights reserved.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <scenic_interpreter/scenic_message_converter.hpp>

#include <cmath>

namespace scenic_interpreter {

geometry_msgs::msg::Pose ScenicMessageConverter::fromProto(
    const scenic_api_schema::Pose &proto_pose) const {
  geometry_msgs::msg::Pose pose;

  // Position
  pose.position.x = proto_pose.position().x();
  pose.position.y = proto_pose.position().y();
  pose.position.z = proto_pose.position().z();

  // Orientation (normalize quaternion)
  pose.orientation = normalizeQuaternion(proto_pose.orientation());

  return pose;
}

traffic_simulator_msgs::msg::VehicleParameters
ScenicMessageConverter::fromProtoVehicle(
    const scenic_api_schema::VehicleParameters &proto) const {
  traffic_simulator_msgs::msg::VehicleParameters params;

  params.name = proto.name();

  // Bounding box
  if (proto.length() > 0.0) {
    params.bounding_box.dimensions.x = proto.length();
  } else {
    params.bounding_box.dimensions.x = 4.5; // Default vehicle length
  }
  if (proto.width() > 0.0) {
    params.bounding_box.dimensions.y = proto.width();
  } else {
    params.bounding_box.dimensions.y = 1.8; // Default vehicle width
  }
  if (proto.height() > 0.0) {
    params.bounding_box.dimensions.z = proto.height();
  } else {
    params.bounding_box.dimensions.z = 1.5; // Default vehicle height
  }

  // Center offset (center of bounding box relative to reference point)
  params.bounding_box.center.x = params.bounding_box.dimensions.x / 2.0;
  params.bounding_box.center.y = 0.0;
  params.bounding_box.center.z = params.bounding_box.dimensions.z / 2.0;

  // Performance (default values)
  params.performance.max_speed = 50.0;       // m/s
  params.performance.max_acceleration = 3.0; // m/s^2
  params.performance.max_deceleration = 5.0; // m/s^2

  return params;
}

traffic_simulator_msgs::msg::PedestrianParameters
ScenicMessageConverter::fromProtoPedestrian(
    const scenic_api_schema::PedestrianParameters &proto) const {
  traffic_simulator_msgs::msg::PedestrianParameters params;

  params.name = proto.name();

  // Bounding box for pedestrian (approximated as cylinder)
  if (proto.radius() > 0.0) {
    params.bounding_box.dimensions.x = proto.radius() * 2.0;
    params.bounding_box.dimensions.y = proto.radius() * 2.0;
  } else {
    params.bounding_box.dimensions.x = 0.5; // Default pedestrian diameter
    params.bounding_box.dimensions.y = 0.5;
  }
  if (proto.height() > 0.0) {
    params.bounding_box.dimensions.z = proto.height();
  } else {
    params.bounding_box.dimensions.z = 1.7; // Default pedestrian height
  }

  // Center offset
  params.bounding_box.center.x = 0.0;
  params.bounding_box.center.y = 0.0;
  params.bounding_box.center.z = params.bounding_box.dimensions.z / 2.0;

  return params;
}

std::vector<geometry_msgs::msg::Pose>
ScenicMessageConverter::fromProtoTrajectory(
    const scenic_api_schema::FollowTrajectoryAction &proto) const {
  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.reserve(proto.waypoints_size());

  for (const auto &wp : proto.waypoints()) {
    waypoints.push_back(fromProto(wp));
  }

  return waypoints;
}

scenic_api_schema::Pose
ScenicMessageConverter::toProto(const geometry_msgs::msg::Pose &pose) const {
  scenic_api_schema::Pose proto_pose;

  proto_pose.mutable_position()->set_x(pose.position.x);
  proto_pose.mutable_position()->set_y(pose.position.y);
  proto_pose.mutable_position()->set_z(pose.position.z);

  proto_pose.mutable_orientation()->set_x(pose.orientation.x);
  proto_pose.mutable_orientation()->set_y(pose.orientation.y);
  proto_pose.mutable_orientation()->set_z(pose.orientation.z);
  proto_pose.mutable_orientation()->set_w(pose.orientation.w);

  return proto_pose;
}

scenic_api_schema::Twist
ScenicMessageConverter::toProto(const geometry_msgs::msg::Twist &twist) const {
  scenic_api_schema::Twist proto_twist;

  proto_twist.mutable_linear()->set_x(twist.linear.x);
  proto_twist.mutable_linear()->set_y(twist.linear.y);
  proto_twist.mutable_linear()->set_z(twist.linear.z);

  proto_twist.mutable_angular()->set_x(twist.angular.x);
  proto_twist.mutable_angular()->set_y(twist.angular.y);
  proto_twist.mutable_angular()->set_z(twist.angular.z);

  return proto_twist;
}

scenic_api_schema::EntityState ScenicMessageConverter::toProtoEntityState(
    const std::string &name, scenic_api_schema::EntityType type,
    const geometry_msgs::msg::Pose &pose,
    const geometry_msgs::msg::Twist &twist,
    const std::string &autoware_state,
    const geometry_msgs::msg::Vector3 &acceleration,
    double bounding_box_length, double bounding_box_width,
    double bounding_box_height, int64_t lanelet_id, bool on_lane,
    double route_progress) const {
  scenic_api_schema::EntityState state;

  state.set_name(name);
  state.set_type(type);
  *state.mutable_pose() = toProto(pose);
  *state.mutable_twist() = toProto(twist);
  state.mutable_acceleration()->set_x(acceleration.x);
  state.mutable_acceleration()->set_y(acceleration.y);
  state.mutable_acceleration()->set_z(acceleration.z);
  state.mutable_bounding_box()->set_length(bounding_box_length);
  state.mutable_bounding_box()->set_width(bounding_box_width);
  state.mutable_bounding_box()->set_height(bounding_box_height);
  state.set_lanelet_id(lanelet_id);
  state.set_on_lane(on_lane);
  state.set_route_progress(route_progress);

  if (!autoware_state.empty()) {
    state.set_autoware_state(autoware_state);
  }

  return state;
}

scenic_api_schema::TrafficLightState
ScenicMessageConverter::toProtoTrafficLight(
    int64_t lanelet_id, const std::string &state_string) const {
  scenic_api_schema::TrafficLightState state;
  state.set_lanelet_id(lanelet_id);
  state.set_state_string(state_string);

  // Parse color from state string
  if (state_string.find("green") != std::string::npos ||
      state_string.find("Green") != std::string::npos) {
    state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_GREEN);
  } else if (state_string.find("yellow") != std::string::npos ||
             state_string.find("Yellow") != std::string::npos ||
             state_string.find("amber") != std::string::npos) {
    state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_YELLOW);
  } else if (state_string.find("red") != std::string::npos ||
             state_string.find("Red") != std::string::npos) {
    state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_RED);
  } else {
    state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_UNSPECIFIED);
  }

  return state;
}

std::string ScenicMessageConverter::trafficLightStateToString(
    const scenic_api_schema::TrafficLightState &state) const {
  // If state_string is provided, use it directly
  if (!state.state_string().empty()) {
    return state.state_string();
  }

  // Otherwise, convert from color enum
  // Format: "<color> <status> <shape>" where:
  //   - color: green, yellow, red, white
  //   - status: solidOn, solidOff, flashing, unknown (camelCase!)
  //   - shape: circle, cross, left, right, up, down, etc.
  switch (state.color()) {
  case scenic_api_schema::TRAFFIC_LIGHT_COLOR_GREEN:
    return "green solidOn circle";
  case scenic_api_schema::TRAFFIC_LIGHT_COLOR_YELLOW:
    return "yellow solidOn circle";
  case scenic_api_schema::TRAFFIC_LIGHT_COLOR_RED:
    return "red solidOn circle";
  default:
    return "unknown";
  }
}

geometry_msgs::msg::Quaternion ScenicMessageConverter::normalizeQuaternion(
    const scenic_api_schema::Quaternion &q) const {
  geometry_msgs::msg::Quaternion quat;

  double norm =
      std::sqrt(q.x() * q.x() + q.y() * q.y() + q.z() * q.z() + q.w() * q.w());
  if (norm < 1e-10) {
    // Invalid quaternion → identity quaternion
    quat.x = 0.0;
    quat.y = 0.0;
    quat.z = 0.0;
    quat.w = 1.0;
  } else {
    quat.x = q.x() / norm;
    quat.y = q.y() / norm;
    quat.z = q.z() / norm;
    quat.w = q.w() / norm;
  }

  return quat;
}

} // namespace scenic_interpreter
