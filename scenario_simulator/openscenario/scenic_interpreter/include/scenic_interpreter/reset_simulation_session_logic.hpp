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

#ifndef SCENIC_INTERPRETER__RESET_SIMULATION_SESSION_LOGIC_HPP_
#define SCENIC_INTERPRETER__RESET_SIMULATION_SESSION_LOGIC_HPP_

#include <scenic_api_schema.pb.h>

#include <exception>
#include <functional>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace scenic_interpreter {

struct ResetSimulationSessionContext {
  bool api_initialized{false};
  std::function<void()> despawn_entities;
  std::function<void()> close_zmq_connection;
  std::function<void()> reset_api;
  bool *ego_spawned{nullptr};
  std::string *ego_entity_name{nullptr};
  double *scenario_start_time{nullptr};
  bool *engage_sent{nullptr};
  bool *run_active{nullptr};
  std::vector<scenic_api_schema::SimulationEvent> *pending_simulation_events{
      nullptr};
  std::unordered_set<std::string> *emitted_simulation_event_keys{nullptr};
  std::unordered_set<std::string> *pedestrian_names{nullptr};
  std::unordered_set<int64_t> *tracked_traffic_light_ids{nullptr};
  std::unordered_map<std::string, size_t> *trajectory_waypoint_index{nullptr};
  bool *goal_reached_logged{nullptr};
  bool *near_miss_logged{nullptr};
  bool *collision_logged{nullptr};
  bool *driving_started{nullptr};
  double *driving_start_time{nullptr};
  double *min_distance_to_npc{nullptr};
  std::function<void()> reset_route_progress_tracker;
};

inline auto resetSimulationSessionState(
    ResetSimulationSessionContext context) -> std::string {
  std::string first_error;
  const auto remember_error = [&first_error](const std::string &message) {
    if (first_error.empty()) {
      first_error = message;
    }
  };

  if (context.api_initialized) {
    if (context.despawn_entities) {
      try {
        context.despawn_entities();
      } catch (const std::exception &e) {
        remember_error(e.what());
      }
    }
    if (context.close_zmq_connection) {
      try {
        context.close_zmq_connection();
      } catch (const std::exception &e) {
        remember_error(e.what());
      }
    }
    if (context.reset_api) {
      try {
        context.reset_api();
      } catch (const std::exception &e) {
        remember_error(e.what());
      }
    }
  }

  if (context.ego_spawned != nullptr) {
    *context.ego_spawned = false;
  }
  if (context.ego_entity_name != nullptr) {
    context.ego_entity_name->clear();
  }
  if (context.scenario_start_time != nullptr) {
    *context.scenario_start_time = -1.0;
  }
  if (context.engage_sent != nullptr) {
    *context.engage_sent = false;
  }
  if (context.run_active != nullptr) {
    *context.run_active = false;
  }
  if (context.pending_simulation_events != nullptr) {
    context.pending_simulation_events->clear();
  }
  if (context.emitted_simulation_event_keys != nullptr) {
    context.emitted_simulation_event_keys->clear();
  }
  if (context.pedestrian_names != nullptr) {
    context.pedestrian_names->clear();
  }
  if (context.tracked_traffic_light_ids != nullptr) {
    context.tracked_traffic_light_ids->clear();
  }
  if (context.trajectory_waypoint_index != nullptr) {
    context.trajectory_waypoint_index->clear();
  }
  if (context.goal_reached_logged != nullptr) {
    *context.goal_reached_logged = false;
  }
  if (context.near_miss_logged != nullptr) {
    *context.near_miss_logged = false;
  }
  if (context.collision_logged != nullptr) {
    *context.collision_logged = false;
  }
  if (context.driving_started != nullptr) {
    *context.driving_started = false;
  }
  if (context.driving_start_time != nullptr) {
    *context.driving_start_time = -1.0;
  }
  if (context.min_distance_to_npc != nullptr) {
    *context.min_distance_to_npc = std::numeric_limits<double>::max();
  }
  if (context.reset_route_progress_tracker) {
    context.reset_route_progress_tracker();
  }

  return first_error;
}

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__RESET_SIMULATION_SESSION_LOGIC_HPP_
