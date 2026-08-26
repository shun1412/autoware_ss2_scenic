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

#include <scenic_interpreter/reset_simulation_session_logic.hpp>

#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace scenic_interpreter {

TEST(ResetSimulationSessionLogicTest, ResetsTrackedStateWithoutApi) {
  bool ego_spawned = true;
  std::string ego_entity_name = "ego";
  double scenario_start_time = 42.0;
  bool engage_sent = true;
  bool run_active = true;
  std::vector<scenic_api_schema::SimulationEvent> pending_events(1);
  std::unordered_set<std::string> emitted_event_keys = {"event"};
  std::unordered_set<std::string> pedestrian_names = {"pedestrian_1"};
  std::unordered_set<int64_t> tracked_traffic_light_ids = {1234};
  std::unordered_map<std::string, size_t> trajectory_waypoint_index = {
      {"npc_1", 2}};
  bool goal_reached_logged = true;
  bool near_miss_logged = true;
  bool collision_logged = true;
  bool driving_started = true;
  double driving_start_time = 8.0;
  double min_distance_to_npc = 0.25;
  bool route_progress_reset = false;

  const auto reset_error = resetSimulationSessionState(
      ResetSimulationSessionContext{
          .api_initialized = false,
          .ego_spawned = &ego_spawned,
          .ego_entity_name = &ego_entity_name,
          .scenario_start_time = &scenario_start_time,
          .engage_sent = &engage_sent,
          .run_active = &run_active,
          .pending_simulation_events = &pending_events,
          .emitted_simulation_event_keys = &emitted_event_keys,
          .pedestrian_names = &pedestrian_names,
          .tracked_traffic_light_ids = &tracked_traffic_light_ids,
          .trajectory_waypoint_index = &trajectory_waypoint_index,
          .goal_reached_logged = &goal_reached_logged,
          .near_miss_logged = &near_miss_logged,
          .collision_logged = &collision_logged,
          .driving_started = &driving_started,
          .driving_start_time = &driving_start_time,
          .min_distance_to_npc = &min_distance_to_npc,
          .reset_route_progress_tracker =
              [&route_progress_reset]() { route_progress_reset = true; },
      });

  EXPECT_TRUE(reset_error.empty());
  EXPECT_FALSE(ego_spawned);
  EXPECT_TRUE(ego_entity_name.empty());
  EXPECT_EQ(scenario_start_time, -1.0);
  EXPECT_FALSE(engage_sent);
  EXPECT_FALSE(run_active);
  EXPECT_TRUE(pending_events.empty());
  EXPECT_TRUE(emitted_event_keys.empty());
  EXPECT_TRUE(pedestrian_names.empty());
  EXPECT_TRUE(tracked_traffic_light_ids.empty());
  EXPECT_TRUE(trajectory_waypoint_index.empty());
  EXPECT_FALSE(goal_reached_logged);
  EXPECT_FALSE(near_miss_logged);
  EXPECT_FALSE(collision_logged);
  EXPECT_FALSE(driving_started);
  EXPECT_EQ(driving_start_time, -1.0);
  EXPECT_EQ(min_distance_to_npc, std::numeric_limits<double>::max());
  EXPECT_TRUE(route_progress_reset);
}

TEST(ResetSimulationSessionLogicTest, InvokesApiCleanupCallbacksInOrder) {
  bool ego_spawned = true;
  std::vector<std::string> callback_order;

  const auto reset_error = resetSimulationSessionState(
      ResetSimulationSessionContext{
          .api_initialized = true,
          .despawn_entities = [&callback_order]() {
            callback_order.push_back("despawn");
          },
          .close_zmq_connection = [&callback_order]() {
            callback_order.push_back("close");
          },
          .reset_api = [&callback_order]() { callback_order.push_back("reset"); },
          .ego_spawned = &ego_spawned,
      });

  EXPECT_TRUE(reset_error.empty());
  EXPECT_EQ(callback_order,
            (std::vector<std::string>{"despawn", "close", "reset"}));
  EXPECT_FALSE(ego_spawned);
}

TEST(ResetSimulationSessionLogicTest,
     ContinuesResetWhenCleanupCallbackThrows) {
  bool run_active = true;
  bool route_progress_reset = false;
  std::vector<std::string> callback_order;

  const auto reset_error = resetSimulationSessionState(
      ResetSimulationSessionContext{
          .api_initialized = true,
          .despawn_entities = [&callback_order]() {
            callback_order.push_back("despawn");
            throw std::runtime_error("despawn failure");
          },
          .close_zmq_connection = [&callback_order]() {
            callback_order.push_back("close");
          },
          .reset_api = [&callback_order]() { callback_order.push_back("reset"); },
          .run_active = &run_active,
          .reset_route_progress_tracker =
              [&route_progress_reset]() { route_progress_reset = true; },
      });

  EXPECT_EQ(reset_error, "despawn failure");
  EXPECT_EQ(callback_order,
            (std::vector<std::string>{"despawn", "close", "reset"}));
  EXPECT_FALSE(run_active);
  EXPECT_TRUE(route_progress_reset);
}

} // namespace scenic_interpreter
