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

#include <scenic_interpreter/ego_route_progress_tracker.hpp>

namespace scenic_interpreter {
namespace {

using RouteState = EgoRouteProgressTracker::RouteState;

TEST(EgoRouteProgressTrackerTest, ReturnsUnknownWithoutActiveRoute) {
  EgoRouteProgressTracker tracker;
  tracker.observeRemainingDistance(50.0);

  EXPECT_DOUBLE_EQ(tracker.currentProgress(), -1.0);
}

TEST(EgoRouteProgressTrackerTest, TracksProgressFromRemainingDistance) {
  EgoRouteProgressTracker tracker;
  tracker.observeRouteState(RouteState::SET);
  tracker.observeRemainingDistance(100.0);
  EXPECT_DOUBLE_EQ(tracker.currentProgress(), 0.0);

  tracker.observeRemainingDistance(25.0);
  EXPECT_DOUBLE_EQ(tracker.currentProgress(), 0.75);
}

TEST(EgoRouteProgressTrackerTest, ResetsWhenRouteIsUnset) {
  EgoRouteProgressTracker tracker;
  tracker.observeRouteState(RouteState::SET);
  tracker.observeRemainingDistance(100.0);
  tracker.observeRemainingDistance(40.0);
  EXPECT_DOUBLE_EQ(tracker.currentProgress(), 0.6);

  tracker.observeRouteState(RouteState::UNSET);
  EXPECT_DOUBLE_EQ(tracker.currentProgress(), -1.0);
}

TEST(EgoRouteProgressTrackerTest, ReportsArrivedAsComplete) {
  EgoRouteProgressTracker tracker;
  tracker.observeRouteState(RouteState::SET);
  tracker.observeRemainingDistance(10.0);

  tracker.observeRouteState(RouteState::ARRIVED);
  EXPECT_DOUBLE_EQ(tracker.currentProgress(), 1.0);
}

TEST(EgoRouteProgressTrackerTest, IgnoresInvalidRemainingDistanceSamples) {
  EgoRouteProgressTracker tracker;
  tracker.observeRouteState(RouteState::SET);
  tracker.observeRemainingDistance(20.0);
  tracker.observeRemainingDistance(-5.0);

  EXPECT_DOUBLE_EQ(tracker.currentProgress(), 0.0);
}

} // namespace
} // namespace scenic_interpreter
