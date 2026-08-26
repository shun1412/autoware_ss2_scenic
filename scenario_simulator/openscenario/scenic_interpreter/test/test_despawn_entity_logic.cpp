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

#include <scenic_interpreter/despawn_entity_logic.hpp>

#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace scenic_interpreter {

namespace {

auto makeRequest(const std::string & entity_name, const std::string & reason = "")
    -> scenic_api_schema::DespawnEntityRequest {
  scenic_api_schema::DespawnEntityRequest request;
  request.set_entity_name(entity_name);
  request.set_reason(reason);
  return request;
}

}  // namespace

TEST(DespawnEntityLogicTest, RejectsRequestWhenApiIsNotInitialized) {
  auto response = handleDespawnEntityRequest(
      makeRequest("npc_1"),
      DespawnEntityLogicContext{
          .api_initialized = false,
      });

  EXPECT_FALSE(response.result().success());
  EXPECT_EQ(response.result().description(),
            "traffic_simulator::API is not initialized");
}

TEST(DespawnEntityLogicTest, RejectsMissingEntityName) {
  auto response = handleDespawnEntityRequest(
      makeRequest(""),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .get_entity_names = []() { return std::vector<std::string>{}; },
          .despawn = [](const std::string &) { return true; },
      });

  EXPECT_FALSE(response.result().success());
  EXPECT_EQ(response.result().description(), "entity_name is required");
}

TEST(DespawnEntityLogicTest, RejectsDynamicDespawnOfEgo) {
  const std::string ego_entity_name = "ego";

  auto response = handleDespawnEntityRequest(
      makeRequest("ego"),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .ego_entity_name = &ego_entity_name,
          .get_entity_names = []() { return std::vector<std::string>{"ego"}; },
          .despawn = [](const std::string &) { return true; },
      });

  EXPECT_FALSE(response.result().success());
  EXPECT_EQ(response.result().description(),
            "Dynamic despawn of the Ego vehicle is not supported");
}

TEST(DespawnEntityLogicTest, SucceedsWhenEntityIsAlreadyAbsent) {
  bool despawn_called = false;

  auto response = handleDespawnEntityRequest(
      makeRequest("npc_missing"),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .get_entity_names = []() { return std::vector<std::string>{"npc_other"}; },
          .despawn = [&despawn_called](const std::string &) {
            despawn_called = true;
            return true;
          },
      });

  EXPECT_TRUE(response.result().success());
  EXPECT_FALSE(response.entity_existed());
  EXPECT_EQ(response.result().description(), "Entity already absent");
  EXPECT_FALSE(despawn_called);
}

TEST(DespawnEntityLogicTest, CleansUpTrackingStateAfterSuccessfulDespawn) {
  std::unordered_set<std::string> pedestrian_names = {"pedestrian_1", "pedestrian_2"};
  std::unordered_map<std::string, size_t> trajectory_waypoint_index = {
      {"pedestrian_1", 3}, {"vehicle_1", 7}};
  bool despawn_called = false;

  auto response = handleDespawnEntityRequest(
      makeRequest("pedestrian_1", "cleanup"),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .pedestrian_names = &pedestrian_names,
          .trajectory_waypoint_index = &trajectory_waypoint_index,
          .get_entity_names = []() {
            return std::vector<std::string>{"pedestrian_1", "vehicle_1"};
          },
          .despawn = [&despawn_called](const std::string & entity_name) {
            despawn_called = entity_name == "pedestrian_1";
            return true;
          },
      });

  EXPECT_TRUE(response.result().success());
  EXPECT_TRUE(response.entity_existed());
  EXPECT_EQ(response.result().description(), "Entity despawned");
  EXPECT_TRUE(despawn_called);
  EXPECT_EQ(pedestrian_names.count("pedestrian_1"), 0U);
  EXPECT_EQ(trajectory_waypoint_index.count("pedestrian_1"), 0U);
  EXPECT_EQ(trajectory_waypoint_index.count("vehicle_1"), 1U);
}

TEST(DespawnEntityLogicTest, ReportsFailureWhenApiDespawnReturnsFalse) {
  auto response = handleDespawnEntityRequest(
      makeRequest("npc_1"),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .get_entity_names = []() { return std::vector<std::string>{"npc_1"}; },
          .despawn = [](const std::string &) { return false; },
      });

  EXPECT_FALSE(response.result().success());
  EXPECT_TRUE(response.entity_existed());
  EXPECT_EQ(response.result().description(),
            "traffic_simulator::API despawn failed");
}

TEST(DespawnEntityLogicTest, ReportsExceptionFromEntityEnumeration) {
  auto response = handleDespawnEntityRequest(
      makeRequest("npc_1"),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .get_entity_names = []() -> std::vector<std::string> {
            throw std::runtime_error("enumeration failed");
          },
          .despawn = [](const std::string &) { return true; },
      });

  EXPECT_FALSE(response.result().success());
  EXPECT_EQ(response.result().description(), "enumeration failed");
}

TEST(DespawnEntityLogicTest, ReportsExceptionFromDespawnCall) {
  auto response = handleDespawnEntityRequest(
      makeRequest("npc_1"),
      DespawnEntityLogicContext{
          .api_initialized = true,
          .get_entity_names = []() { return std::vector<std::string>{"npc_1"}; },
          .despawn = [](const std::string &) -> bool {
            throw std::runtime_error("despawn exception");
          },
      });

  EXPECT_FALSE(response.result().success());
  EXPECT_TRUE(response.entity_existed());
  EXPECT_EQ(response.result().description(), "despawn exception");
}

}  // namespace scenic_interpreter
