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

#include <scenic_interpreter/ego_route_progress_tracker.hpp>

#include <algorithm>
#include <cmath>

namespace {

constexpr double kUnknownRouteProgress = -1.0;
constexpr double kDistanceEpsilon = 1.0e-6;

} // namespace

namespace scenic_interpreter {

void EgoRouteProgressTracker::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  route_state_ = RouteState::UNKNOWN;
  current_remaining_distance_.reset();
  max_remaining_distance_.reset();
}

void EgoRouteProgressTracker::observeRouteState(const RouteState state) {
  std::lock_guard<std::mutex> lock(mutex_);

  switch (state) {
  case RouteState::UNKNOWN:
  case RouteState::UNSET:
    route_state_ = state;
    current_remaining_distance_.reset();
    max_remaining_distance_.reset();
    return;
  case RouteState::ARRIVED:
    route_state_ = state;
    current_remaining_distance_ = 0.0;
    if (!max_remaining_distance_) {
      max_remaining_distance_ = 0.0;
    }
    return;
  case RouteState::SET:
  case RouteState::CHANGING:
    if (route_state_ == RouteState::UNKNOWN ||
        route_state_ == RouteState::UNSET ||
        route_state_ == RouteState::ARRIVED) {
      current_remaining_distance_.reset();
      max_remaining_distance_.reset();
    }
    route_state_ = state;
    return;
  }
}

void EgoRouteProgressTracker::observeRemainingDistance(
    const double remaining_distance) {
  if (!std::isfinite(remaining_distance) || remaining_distance < 0.0) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  const double sanitized_remaining = std::max(0.0, remaining_distance);
  current_remaining_distance_ = sanitized_remaining;
  if (!max_remaining_distance_ ||
      sanitized_remaining > max_remaining_distance_.value()) {
    max_remaining_distance_ = sanitized_remaining;
  }
}

double EgoRouteProgressTracker::currentProgress() const {
  std::lock_guard<std::mutex> lock(mutex_);

  if (route_state_ == RouteState::ARRIVED) {
    return 1.0;
  }
  if (route_state_ != RouteState::SET && route_state_ != RouteState::CHANGING) {
    return kUnknownRouteProgress;
  }
  if (!current_remaining_distance_) {
    return kUnknownRouteProgress;
  }

  const double total_distance = std::max(
      max_remaining_distance_.value_or(current_remaining_distance_.value()),
      current_remaining_distance_.value());
  if (total_distance <= kDistanceEpsilon) {
    return 1.0;
  }

  return std::clamp(1.0 - current_remaining_distance_.value() / total_distance,
                    0.0, 1.0);
}

} // namespace scenic_interpreter
