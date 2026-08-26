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

#ifndef SCENIC_INTERPRETER__DESPAWN_ENTITY_LOGIC_HPP_
#define SCENIC_INTERPRETER__DESPAWN_ENTITY_LOGIC_HPP_

#include <scenic_api_schema.pb.h>

#include <algorithm>
#include <functional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace scenic_interpreter {

struct DespawnEntityLogicContext {
  bool api_initialized{false};
  const std::string * ego_entity_name{nullptr};
  std::unordered_set<std::string> * pedestrian_names{nullptr};
  std::unordered_map<std::string, size_t> * trajectory_waypoint_index{nullptr};
  std::function<std::vector<std::string>()> get_entity_names;
  std::function<bool(const std::string &)> despawn;
};

inline scenic_api_schema::DespawnEntityResponse handleDespawnEntityRequest(
    const scenic_api_schema::DespawnEntityRequest & request,
    DespawnEntityLogicContext context) {
  scenic_api_schema::DespawnEntityResponse response;

  if (!context.api_initialized) {
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(
        "traffic_simulator::API is not initialized");
    return response;
  }

  if (request.entity_name().empty()) {
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description("entity_name is required");
    return response;
  }

  if (context.ego_entity_name != nullptr &&
      request.entity_name() == *context.ego_entity_name) {
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(
        "Dynamic despawn of the Ego vehicle is not supported");
    return response;
  }

  try {
    const auto entity_names = context.get_entity_names();
    const auto iter =
        std::find(entity_names.begin(), entity_names.end(), request.entity_name());
    const bool entity_existed = iter != entity_names.end();
    response.set_entity_existed(entity_existed);

    if (!entity_existed) {
      response.mutable_result()->set_success(true);
      response.mutable_result()->set_description("Entity already absent");
      return response;
    }

    if (!context.despawn(request.entity_name())) {
      response.mutable_result()->set_success(false);
      response.mutable_result()->set_description(
          "traffic_simulator::API despawn failed");
      return response;
    }

    if (context.pedestrian_names != nullptr) {
      context.pedestrian_names->erase(request.entity_name());
    }
    if (context.trajectory_waypoint_index != nullptr) {
      context.trajectory_waypoint_index->erase(request.entity_name());
    }

    response.mutable_result()->set_success(true);
    response.mutable_result()->set_description("Entity despawned");
  } catch (const std::exception & e) {
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

}  // namespace scenic_interpreter

#endif  // SCENIC_INTERPRETER__DESPAWN_ENTITY_LOGIC_HPP_
