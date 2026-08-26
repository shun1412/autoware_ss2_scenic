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

#ifndef SCENIC_INTERPRETER__ENGAGE_TRANSITION_LOGIC_HPP_
#define SCENIC_INTERPRETER__ENGAGE_TRANSITION_LOGIC_HPP_

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>

#include <cstdint>
#include <optional>

namespace scenic_interpreter {

enum class EngageTransitionAction {
  kNone,
  kMarkEngaged,
  kSendLegacyEngage,
  kRequestChangeToAutonomous,
  kRequestEnableAutowareControl,
};

struct EngageTransitionState {
  bool engage_sent{false};
  bool ego_is_engaged{false};
  bool ego_is_engageable{false};
  std::optional<uint16_t> route_state;
  std::optional<uint8_t> operation_mode;
  std::optional<bool> autoware_control_enabled;
};

inline auto decideEngageTransitionAction(const EngageTransitionState &state)
    -> EngageTransitionAction {
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;
  using RouteState = autoware_adapi_v1_msgs::msg::RouteState;

  if (state.engage_sent) {
    return EngageTransitionAction::kNone;
  }

  if (state.ego_is_engaged) {
    return EngageTransitionAction::kMarkEngaged;
  }

  if (state.ego_is_engageable) {
    return EngageTransitionAction::kSendLegacyEngage;
  }

  if (!state.route_state.has_value()) {
    return EngageTransitionAction::kNone;
  }

  if (*state.route_state != RouteState::SET &&
      *state.route_state != RouteState::CHANGING) {
    return EngageTransitionAction::kNone;
  }

  if (!state.operation_mode.has_value()) {
    return EngageTransitionAction::kNone;
  }

  if (*state.operation_mode == OperationModeState::STOP) {
    return EngageTransitionAction::kRequestChangeToAutonomous;
  }

  if (*state.operation_mode == OperationModeState::AUTONOMOUS &&
      state.autoware_control_enabled.has_value() &&
      !state.autoware_control_enabled.value()) {
    return EngageTransitionAction::kRequestEnableAutowareControl;
  }

  return EngageTransitionAction::kNone;
}

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__ENGAGE_TRANSITION_LOGIC_HPP_
