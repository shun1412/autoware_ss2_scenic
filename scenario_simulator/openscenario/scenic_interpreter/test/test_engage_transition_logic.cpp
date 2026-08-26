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

#include <scenic_interpreter/engage_transition_logic.hpp>

namespace scenic_interpreter {

TEST(EngageTransitionLogicTest, MarksEngagedWhenEgoIsAlreadyDriving) {
  const EngageTransitionState state{
      .ego_is_engaged = true,
  };

  EXPECT_EQ(decideEngageTransitionAction(state),
            EngageTransitionAction::kMarkEngaged);
}

TEST(EngageTransitionLogicTest, SendsLegacyEngageWhenAutowareIsEngageable) {
  const EngageTransitionState state{
      .ego_is_engageable = true,
  };

  EXPECT_EQ(decideEngageTransitionAction(state),
            EngageTransitionAction::kSendLegacyEngage);
}

TEST(EngageTransitionLogicTest,
     RequestsAutonomousModeWhenRouteExistsButModeStaysStopped) {
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;
  using RouteState = autoware_adapi_v1_msgs::msg::RouteState;

  const EngageTransitionState state{
      .route_state = RouteState::SET,
      .operation_mode = OperationModeState::STOP,
      .autoware_control_enabled = false,
  };

  EXPECT_EQ(decideEngageTransitionAction(state),
            EngageTransitionAction::kRequestChangeToAutonomous);
}

TEST(EngageTransitionLogicTest,
     EnablesAutowareControlAfterAutonomousModeTransition) {
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;
  using RouteState = autoware_adapi_v1_msgs::msg::RouteState;

  const EngageTransitionState state{
      .route_state = RouteState::CHANGING,
      .operation_mode = OperationModeState::AUTONOMOUS,
      .autoware_control_enabled = false,
  };

  EXPECT_EQ(decideEngageTransitionAction(state),
            EngageTransitionAction::kRequestEnableAutowareControl);
}

TEST(EngageTransitionLogicTest, DoesNothingWithoutRouteReadiness) {
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;
  using RouteState = autoware_adapi_v1_msgs::msg::RouteState;

  const EngageTransitionState state{
      .route_state = RouteState::UNSET,
      .operation_mode = OperationModeState::STOP,
  };

  EXPECT_EQ(decideEngageTransitionAction(state), EngageTransitionAction::kNone);
}

} // namespace scenic_interpreter
