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

#ifndef SCENIC_INTERPRETER__SCENIC_V2X_BRIDGE_NODE_HPP_
#define SCENIC_INTERPRETER__SCENIC_V2X_BRIDGE_NODE_HPP_

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

namespace scenic_interpreter {

class ScenicV2xBridgeNode : public rclcpp::Node {
public:
  explicit ScenicV2xBridgeNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~ScenicV2xBridgeNode() override = default;

  void runOnce();

private:
  enum class V2xMode {
    kOff,
    kObserveOnly,
    kOn,
  };

  struct HttpResponse {
    long status_code{0};
    std::string body;
    std::string error_detail;

    [[nodiscard]] bool ok() const {
      return error_detail.empty() && status_code >= 200 && status_code < 300;
    }
  };

  void onTimer();
  void onKinematicState(const nav_msgs::msg::Odometry::SharedPtr msg);
  void onClock(const rosgraph_msgs::msg::Clock::SharedPtr msg);
  void onCanonicalObjects(
      const autoware_perception_msgs::msg::PredictedObjects::SharedPtr msg);

  [[nodiscard]] HttpResponse postJson(const std::string &path,
                                      const std::string &body) const;
  [[nodiscard]] builtin_interfaces::msg::Time currentStamp();
  [[nodiscard]] double currentSimulationTime();
  [[nodiscard]] V2xMode parseMode(const std::string &mode) const;

  autoware_perception_msgs::msg::PredictedObjects
  makeEmptyObjectsMessage(const builtin_interfaces::msg::Time &stamp) const;
  autoware_perception_msgs::msg::TrafficLightGroupArray
  makeEmptyTrafficSignalsMessage(
      const builtin_interfaces::msg::Time &stamp) const;

  void publishMessages(
      const autoware_perception_msgs::msg::PredictedObjects &objects_msg,
      const autoware_perception_msgs::msg::TrafficLightGroupArray
          &traffic_signals_msg);
  void logQueryFailure(const char *query_name, const HttpResponse &response);

  std::string run_id_;
  std::string query_url_;
  std::string v2x_mode_name_;
  V2xMode v2x_mode_{V2xMode::kObserveOnly};
  double query_hz_{10.0};
  int max_age_ms_{200};
  double radius_m_{500.0};
  bool first_odom_logged_{false};
  bool first_nearby_query_success_logged_{false};
  bool first_canonical_objects_logged_{false};
  std::optional<size_t> last_published_object_count_;

  mutable std::mutex state_mutex_;
  std::optional<nav_msgs::msg::Odometry> latest_kinematic_state_;
  std::optional<builtin_interfaces::msg::Time> latest_clock_;
  std::optional<autoware_perception_msgs::msg::PredictedObjects>
      latest_canonical_objects_;
  std::optional<std::chrono::steady_clock::time_point>
      latest_canonical_objects_received_at_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_kinematic_;
  rclcpp::Subscription<rosgraph_msgs::msg::Clock>::SharedPtr sub_clock_;
  rclcpp::Subscription<autoware_perception_msgs::msg::PredictedObjects>::
      SharedPtr sub_canonical_objects_;
  rclcpp::Publisher<autoware_perception_msgs::msg::TrafficLightGroupArray>::
      SharedPtr pub_traffic_signals_;
  rclcpp::Publisher<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr
      pub_objects_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__SCENIC_V2X_BRIDGE_NODE_HPP_
