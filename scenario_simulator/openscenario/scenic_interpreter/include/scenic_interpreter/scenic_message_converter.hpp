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

#ifndef SCENIC_INTERPRETER__SCENIC_MESSAGE_CONVERTER_HPP_
#define SCENIC_INTERPRETER__SCENIC_MESSAGE_CONVERTER_HPP_

#include <scenic_api_schema.pb.h>

#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <traffic_simulator_msgs/msg/pedestrian_parameters.hpp>
#include <traffic_simulator_msgs/msg/vehicle_parameters.hpp>

#include <memory>
#include <string>
#include <vector>

namespace scenic_interpreter {

/**
 * @brief Converter between Protobuf messages and ROS2/traffic_simulator types.
 */
class ScenicMessageConverter {
public:
  ScenicMessageConverter() = default;

  // ===== Protobuf → ROS =====

  /**
   * @brief Convert Protobuf Pose to ROS Pose.
   *
   * @param proto_pose Protobuf pose message.
   * @return geometry_msgs::msg::Pose ROS pose.
   */
  geometry_msgs::msg::Pose
  fromProto(const scenic_api_schema::Pose &proto_pose) const;

  /**
   * @brief Convert Protobuf VehicleParameters to traffic_simulator
   * VehicleParameters.
   *
   * @param proto Protobuf vehicle parameters.
   * @return traffic_simulator_msgs::msg::VehicleParameters
   */
  traffic_simulator_msgs::msg::VehicleParameters
  fromProtoVehicle(const scenic_api_schema::VehicleParameters &proto) const;

  /**
   * @brief Convert Protobuf PedestrianParameters to traffic_simulator
   * PedestrianParameters.
   *
   * @param proto Protobuf pedestrian parameters.
   * @return traffic_simulator_msgs::msg::PedestrianParameters
   */
  traffic_simulator_msgs::msg::PedestrianParameters fromProtoPedestrian(
      const scenic_api_schema::PedestrianParameters &proto) const;

  /**
   * @brief Convert Protobuf FollowTrajectoryAction to waypoints.
   *
   * @param proto Protobuf follow trajectory action.
   * @return std::vector<geometry_msgs::msg::Pose> Waypoints.
   */
  std::vector<geometry_msgs::msg::Pose> fromProtoTrajectory(
      const scenic_api_schema::FollowTrajectoryAction &proto) const;

  // ===== ROS → Protobuf =====

  /**
   * @brief Convert ROS Pose to Protobuf Pose.
   *
   * @param pose ROS pose.
   * @return scenic_api_schema::Pose Protobuf pose.
   */
  scenic_api_schema::Pose toProto(const geometry_msgs::msg::Pose &pose) const;

  /**
   * @brief Convert ROS Twist to Protobuf Twist.
   *
   * @param twist ROS twist.
   * @return scenic_api_schema::Twist Protobuf twist.
   */
  scenic_api_schema::Twist
  toProto(const geometry_msgs::msg::Twist &twist) const;

  /**
   * @brief Create EntityState from entity data.
   *
   * @param name Entity name.
   * @param type Entity type.
   * @param pose Entity pose.
   * @param twist Entity velocity.
   * @param autoware_state Autoware state (for Ego only).
   * @return scenic_api_schema::EntityState
   */
  scenic_api_schema::EntityState
  toProtoEntityState(const std::string &name,
                     scenic_api_schema::EntityType type,
                     const geometry_msgs::msg::Pose &pose,
                     const geometry_msgs::msg::Twist &twist,
                     const std::string &autoware_state = "",
                     const geometry_msgs::msg::Vector3 &acceleration =
                         geometry_msgs::msg::Vector3(),
                     double bounding_box_length = 0.0,
                     double bounding_box_width = 0.0,
                     double bounding_box_height = 0.0,
                     int64_t lanelet_id = 0,
                     bool on_lane = false,
                     double route_progress = -1.0) const;

  /**
   * @brief Create TrafficLightState from lanelet ID and state string.
   *
   * @param lanelet_id Lanelet ID of the traffic light.
   * @param state_string State string (e.g., "green", "red").
   * @return scenic_api_schema::TrafficLightState
   */
  scenic_api_schema::TrafficLightState
  toProtoTrafficLight(int64_t lanelet_id,
                      const std::string &state_string) const;

  // ===== Utility =====

  /**
   * @brief Convert Protobuf TrafficLightState to state string.
   *
   * @param state Protobuf traffic light state.
   * @return std::string State string for traffic_simulator.
   */
  std::string trafficLightStateToString(
      const scenic_api_schema::TrafficLightState &state) const;

private:
  /**
   * @brief Normalize quaternion to unit length.
   *
   * @param q Protobuf quaternion.
   * @return geometry_msgs::msg::Quaternion Normalized ROS quaternion.
   */
  geometry_msgs::msg::Quaternion
  normalizeQuaternion(const scenic_api_schema::Quaternion &q) const;
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__SCENIC_MESSAGE_CONVERTER_HPP_
