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

#ifndef SCENIC_INTERPRETER__EGO_ROUTE_PROGRESS_TRACKER_HPP_
#define SCENIC_INTERPRETER__EGO_ROUTE_PROGRESS_TRACKER_HPP_

#include <mutex>
#include <optional>

namespace scenic_interpreter {

class EgoRouteProgressTracker {
public:
  enum class RouteState { UNKNOWN, UNSET, SET, CHANGING, ARRIVED };

  void reset();

  void observeRouteState(RouteState state);

  void observeRemainingDistance(double remaining_distance);

  double currentProgress() const;

private:
  mutable std::mutex mutex_;
  RouteState route_state_{RouteState::UNKNOWN};
  std::optional<double> current_remaining_distance_;
  std::optional<double> max_remaining_distance_;
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__EGO_ROUTE_PROGRESS_TRACKER_HPP_
