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

#include <gtest/gtest.h>

#include <scenic_interpreter/collision_footprint.hpp>
#include <scenic_interpreter/scenic_message_converter.hpp>

#include <cmath>

namespace scenic_interpreter {

class ScenicMessageConverterTest : public ::testing::Test {
protected:
  ScenicMessageConverter converter_;
};

namespace {

geometry_msgs::msg::Quaternion makeQuaternionFromYaw(const double yaw) {
  geometry_msgs::msg::Quaternion quaternion;
  quaternion.z = std::sin(yaw * 0.5);
  quaternion.w = std::cos(yaw * 0.5);
  return quaternion;
}

} // namespace

// ===== fromProto(Pose) Tests =====

TEST_F(ScenicMessageConverterTest, FromProtoConvertsPosition) {
  scenic_api_schema::Pose proto_pose;
  proto_pose.mutable_position()->set_x(10.5);
  proto_pose.mutable_position()->set_y(20.3);
  proto_pose.mutable_position()->set_z(5.0);
  proto_pose.mutable_orientation()->set_x(0.0);
  proto_pose.mutable_orientation()->set_y(0.0);
  proto_pose.mutable_orientation()->set_z(0.0);
  proto_pose.mutable_orientation()->set_w(1.0);

  auto ros_pose = converter_.fromProto(proto_pose);

  EXPECT_DOUBLE_EQ(ros_pose.position.x, 10.5);
  EXPECT_DOUBLE_EQ(ros_pose.position.y, 20.3);
  EXPECT_DOUBLE_EQ(ros_pose.position.z, 5.0);
}

TEST_F(ScenicMessageConverterTest, FromProtoConvertsOrientation) {
  scenic_api_schema::Pose proto_pose;
  proto_pose.mutable_position()->set_x(0.0);
  proto_pose.mutable_position()->set_y(0.0);
  proto_pose.mutable_position()->set_z(0.0);
  proto_pose.mutable_orientation()->set_x(0.0);
  proto_pose.mutable_orientation()->set_y(0.0);
  proto_pose.mutable_orientation()->set_z(0.707);
  proto_pose.mutable_orientation()->set_w(0.707);

  auto ros_pose = converter_.fromProto(proto_pose);

  // Check that quaternion is normalized (unit length)
  double norm = std::sqrt(ros_pose.orientation.x * ros_pose.orientation.x +
                          ros_pose.orientation.y * ros_pose.orientation.y +
                          ros_pose.orientation.z * ros_pose.orientation.z +
                          ros_pose.orientation.w * ros_pose.orientation.w);
  EXPECT_NEAR(norm, 1.0, 1e-6);
}

TEST_F(ScenicMessageConverterTest, FromProtoNormalizesZeroQuaternion) {
  scenic_api_schema::Pose proto_pose;
  proto_pose.mutable_position()->set_x(0.0);
  proto_pose.mutable_position()->set_y(0.0);
  proto_pose.mutable_position()->set_z(0.0);
  // Zero quaternion (invalid)
  proto_pose.mutable_orientation()->set_x(0.0);
  proto_pose.mutable_orientation()->set_y(0.0);
  proto_pose.mutable_orientation()->set_z(0.0);
  proto_pose.mutable_orientation()->set_w(0.0);

  auto ros_pose = converter_.fromProto(proto_pose);

  // Should return identity quaternion
  EXPECT_DOUBLE_EQ(ros_pose.orientation.x, 0.0);
  EXPECT_DOUBLE_EQ(ros_pose.orientation.y, 0.0);
  EXPECT_DOUBLE_EQ(ros_pose.orientation.z, 0.0);
  EXPECT_DOUBLE_EQ(ros_pose.orientation.w, 1.0);
}

// ===== fromProtoVehicle Tests =====

TEST_F(ScenicMessageConverterTest, FromProtoVehicleConvertsName) {
  scenic_api_schema::VehicleParameters proto;
  proto.set_name("test_vehicle");
  proto.set_asset_key("lexus_rx450h");

  auto ros_params = converter_.fromProtoVehicle(proto);

  EXPECT_EQ(ros_params.name, "test_vehicle");
}

TEST_F(ScenicMessageConverterTest, FromProtoVehicleConvertsDimensions) {
  scenic_api_schema::VehicleParameters proto;
  proto.set_name("test_vehicle");
  proto.set_length(5.0);
  proto.set_width(2.0);
  proto.set_height(1.8);

  auto ros_params = converter_.fromProtoVehicle(proto);

  EXPECT_DOUBLE_EQ(ros_params.bounding_box.dimensions.x, 5.0);
  EXPECT_DOUBLE_EQ(ros_params.bounding_box.dimensions.y, 2.0);
  EXPECT_DOUBLE_EQ(ros_params.bounding_box.dimensions.z, 1.8);
}

TEST_F(ScenicMessageConverterTest, FromProtoVehicleUsesDefaultsWhenZero) {
  scenic_api_schema::VehicleParameters proto;
  proto.set_name("test_vehicle");
  // Dimensions not set (default 0)

  auto ros_params = converter_.fromProtoVehicle(proto);

  // Should use default values
  EXPECT_GT(ros_params.bounding_box.dimensions.x, 0.0);
  EXPECT_GT(ros_params.bounding_box.dimensions.y, 0.0);
  EXPECT_GT(ros_params.bounding_box.dimensions.z, 0.0);
}

TEST_F(ScenicMessageConverterTest,
       CollisionFootprintUsesBoundingBoxCenterOffset) {
  const double half_pi = std::acos(-1.0) * 0.5;

  geometry_msgs::msg::Pose pose;
  pose.position.x = 10.0;
  pose.position.y = 20.0;
  pose.orientation = makeQuaternionFromYaw(half_pi);

  traffic_simulator_msgs::msg::BoundingBox bounding_box;
  bounding_box.dimensions.x = 4.0;
  bounding_box.dimensions.y = 2.0;
  bounding_box.center.x = 2.0;

  const auto footprint = collision_detection::makeFootprint2d(
      pose, bounding_box, /* fallback_radius = */ 2.5);

  EXPECT_NEAR(footprint.center.x, 10.0, 1e-6);
  EXPECT_NEAR(footprint.center.y, 22.0, 1e-6);
  EXPECT_NEAR(footprint.half_length, 2.0, 1e-6);
  EXPECT_NEAR(footprint.half_width, 1.0, 1e-6);
}

TEST_F(ScenicMessageConverterTest,
       CollisionFootprintDetectsContactWithRearAxleReferencedVehicles) {
  geometry_msgs::msg::Pose ego_pose;
  ego_pose.orientation.w = 1.0;

  traffic_simulator_msgs::msg::BoundingBox ego_bounding_box;
  ego_bounding_box.dimensions.x = 4.0;
  ego_bounding_box.dimensions.y = 2.0;
  ego_bounding_box.center.x = 2.0;

  geometry_msgs::msg::Pose npc_pose;
  npc_pose.position.x = 3.5;
  npc_pose.orientation.w = 1.0;

  traffic_simulator_msgs::msg::BoundingBox npc_bounding_box;
  npc_bounding_box.dimensions.x = 1.0;
  npc_bounding_box.dimensions.y = 1.0;
  npc_bounding_box.center.x = 0.5;

  const auto ego_footprint = collision_detection::makeFootprint2d(
      ego_pose, ego_bounding_box, /* fallback_radius = */ 2.5);
  const auto npc_footprint = collision_detection::makeFootprint2d(
      npc_pose, npc_bounding_box, /* fallback_radius = */ 0.5);

  EXPECT_TRUE(
      collision_detection::footprintsOverlap(ego_footprint, npc_footprint));
}

// ===== fromProtoPedestrian Tests =====

TEST_F(ScenicMessageConverterTest, FromProtoPedestrianConvertsName) {
  scenic_api_schema::PedestrianParameters proto;
  proto.set_name("pedestrian_1");
  proto.set_asset_key("human_male_1");

  auto ros_params = converter_.fromProtoPedestrian(proto);

  EXPECT_EQ(ros_params.name, "pedestrian_1");
}

TEST_F(ScenicMessageConverterTest, FromProtoPedestrianConvertsDimensions) {
  scenic_api_schema::PedestrianParameters proto;
  proto.set_name("pedestrian_1");
  proto.set_height(1.75);
  proto.set_radius(0.3);

  auto ros_params = converter_.fromProtoPedestrian(proto);

  EXPECT_DOUBLE_EQ(ros_params.bounding_box.dimensions.z, 1.75);
  EXPECT_DOUBLE_EQ(ros_params.bounding_box.dimensions.x,
                   0.6); // diameter = 2 * radius
}

// ===== toProto(Pose) Tests =====

TEST_F(ScenicMessageConverterTest, ToProtoConvertsPosition) {
  geometry_msgs::msg::Pose ros_pose;
  ros_pose.position.x = 100.0;
  ros_pose.position.y = 200.0;
  ros_pose.position.z = 50.0;
  ros_pose.orientation.w = 1.0;

  auto proto_pose = converter_.toProto(ros_pose);

  EXPECT_DOUBLE_EQ(proto_pose.position().x(), 100.0);
  EXPECT_DOUBLE_EQ(proto_pose.position().y(), 200.0);
  EXPECT_DOUBLE_EQ(proto_pose.position().z(), 50.0);
}

TEST_F(ScenicMessageConverterTest, ToProtoConvertsOrientation) {
  geometry_msgs::msg::Pose ros_pose;
  ros_pose.position.x = 0.0;
  ros_pose.position.y = 0.0;
  ros_pose.position.z = 0.0;
  ros_pose.orientation.x = 0.1;
  ros_pose.orientation.y = 0.2;
  ros_pose.orientation.z = 0.3;
  ros_pose.orientation.w = 0.9;

  auto proto_pose = converter_.toProto(ros_pose);

  EXPECT_DOUBLE_EQ(proto_pose.orientation().x(), 0.1);
  EXPECT_DOUBLE_EQ(proto_pose.orientation().y(), 0.2);
  EXPECT_DOUBLE_EQ(proto_pose.orientation().z(), 0.3);
  EXPECT_DOUBLE_EQ(proto_pose.orientation().w(), 0.9);
}

// ===== toProto(Twist) Tests =====

TEST_F(ScenicMessageConverterTest, ToProtoConvertsTwist) {
  geometry_msgs::msg::Twist ros_twist;
  ros_twist.linear.x = 10.0;
  ros_twist.linear.y = 5.0;
  ros_twist.linear.z = 0.0;
  ros_twist.angular.x = 0.0;
  ros_twist.angular.y = 0.0;
  ros_twist.angular.z = 0.5;

  auto proto_twist = converter_.toProto(ros_twist);

  EXPECT_DOUBLE_EQ(proto_twist.linear().x(), 10.0);
  EXPECT_DOUBLE_EQ(proto_twist.linear().y(), 5.0);
  EXPECT_DOUBLE_EQ(proto_twist.angular().z(), 0.5);
}

// ===== toProtoEntityState Tests =====

TEST_F(ScenicMessageConverterTest, ToProtoEntityStateConvertsAllFields) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = 1.0;
  pose.position.y = 2.0;
  pose.position.z = 3.0;
  pose.orientation.w = 1.0;

  geometry_msgs::msg::Twist twist;
  twist.linear.x = 5.0;

  geometry_msgs::msg::Vector3 acceleration;
  acceleration.x = 0.4;
  acceleration.y = 0.1;
  acceleration.z = 0.0;

  auto state = converter_.toProtoEntityState("ego_vehicle",
                                             scenic_api_schema::ENTITY_TYPE_EGO,
                                             pose, twist, "DRIVING",
                                             acceleration, 4.89, 1.895, 1.71,
                                             255, true, 0.25);

  EXPECT_EQ(state.name(), "ego_vehicle");
  EXPECT_EQ(state.type(), scenic_api_schema::ENTITY_TYPE_EGO);
  EXPECT_DOUBLE_EQ(state.pose().position().x(), 1.0);
  EXPECT_DOUBLE_EQ(state.twist().linear().x(), 5.0);
  EXPECT_EQ(state.autoware_state(), "DRIVING");
  EXPECT_DOUBLE_EQ(state.acceleration().x(), 0.4);
  EXPECT_DOUBLE_EQ(state.bounding_box().length(), 4.89);
  EXPECT_DOUBLE_EQ(state.bounding_box().width(), 1.895);
  EXPECT_DOUBLE_EQ(state.bounding_box().height(), 1.71);
  EXPECT_EQ(state.lanelet_id(), 255);
  EXPECT_TRUE(state.on_lane());
  EXPECT_DOUBLE_EQ(state.route_progress(), 0.25);
}

// ===== trafficLightStateToString Tests =====

TEST_F(ScenicMessageConverterTest, TrafficLightStateToStringUsesStateString) {
  scenic_api_schema::TrafficLightState state;
  state.set_state_string("green solid on");

  auto result = converter_.trafficLightStateToString(state);

  EXPECT_EQ(result, "green solid on");
}

TEST_F(ScenicMessageConverterTest, TrafficLightStateToStringConvertsGreen) {
  scenic_api_schema::TrafficLightState state;
  state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_GREEN);
  // state_string not set

  auto result = converter_.trafficLightStateToString(state);

  EXPECT_EQ(result, "green solidOn circle");
}

TEST_F(ScenicMessageConverterTest, TrafficLightStateToStringConvertsRed) {
  scenic_api_schema::TrafficLightState state;
  state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_RED);

  auto result = converter_.trafficLightStateToString(state);

  EXPECT_EQ(result, "red solidOn circle");
}

TEST_F(ScenicMessageConverterTest, TrafficLightStateToStringConvertsYellow) {
  scenic_api_schema::TrafficLightState state;
  state.set_color(scenic_api_schema::TRAFFIC_LIGHT_COLOR_YELLOW);

  auto result = converter_.trafficLightStateToString(state);

  EXPECT_EQ(result, "yellow solidOn circle");
}

// ===== toProtoTrafficLight Tests =====

TEST_F(ScenicMessageConverterTest, ToProtoTrafficLightParsesGreen) {
  auto state = converter_.toProtoTrafficLight(12345, "green solid on");

  EXPECT_EQ(state.lanelet_id(), 12345);
  EXPECT_EQ(state.color(), scenic_api_schema::TRAFFIC_LIGHT_COLOR_GREEN);
  EXPECT_EQ(state.state_string(), "green solid on");
}

TEST_F(ScenicMessageConverterTest, ToProtoTrafficLightParsesRed) {
  auto state = converter_.toProtoTrafficLight(67890, "Red flashing");

  EXPECT_EQ(state.lanelet_id(), 67890);
  EXPECT_EQ(state.color(), scenic_api_schema::TRAFFIC_LIGHT_COLOR_RED);
}

TEST_F(ScenicMessageConverterTest, ToProtoTrafficLightParsesYellow) {
  auto state = converter_.toProtoTrafficLight(11111, "amber blinking");

  EXPECT_EQ(state.color(), scenic_api_schema::TRAFFIC_LIGHT_COLOR_YELLOW);
}

// ===== Roundtrip Tests =====

TEST_F(ScenicMessageConverterTest, PoseRoundtripPreservesValues) {
  geometry_msgs::msg::Pose original;
  original.position.x = 123.456;
  original.position.y = 789.012;
  original.position.z = 345.678;
  // Use already normalized quaternion (unit length)
  original.orientation.x = 0.0;
  original.orientation.y = 0.0;
  original.orientation.z = 0.7071067811865476; // exactly sqrt(2)/2
  original.orientation.w = 0.7071067811865476;

  // ROS → Proto → ROS
  auto proto = converter_.toProto(original);
  auto roundtrip = converter_.fromProto(proto);

  EXPECT_DOUBLE_EQ(roundtrip.position.x, original.position.x);
  EXPECT_DOUBLE_EQ(roundtrip.position.y, original.position.y);
  EXPECT_DOUBLE_EQ(roundtrip.position.z, original.position.z);
  // Use looser tolerance for quaternion due to normalization
  EXPECT_NEAR(roundtrip.orientation.z, original.orientation.z, 1e-4);
  EXPECT_NEAR(roundtrip.orientation.w, original.orientation.w, 1e-4);
}

} // namespace scenic_interpreter

int main(int argc, char **argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
