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

#ifndef SCENIC_INTERPRETER__SCENIC_V2X_OBJECT_MERGER_NODE_HPP_
#define SCENIC_INTERPRETER__SCENIC_V2X_OBJECT_MERGER_NODE_HPP_

#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <optional>
#include <string>

namespace scenic_interpreter {

class ScenicV2xObjectMergerNode : public rclcpp::Node {
public:
  explicit ScenicV2xObjectMergerNode(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~ScenicV2xObjectMergerNode() override = default;

private:
  enum class V2xMode {
    kOff,
    kObserveOnly,
    kOn,
  };

  void onInternalObjects(
      const autoware_perception_msgs::msg::PredictedObjects::SharedPtr msg);
  void onExternalObjects(
      const autoware_perception_msgs::msg::PredictedObjects::SharedPtr msg);
  void onFallbackTimer();
  void publishExternalOnly();

  [[nodiscard]] V2xMode parseMode(const std::string &mode) const;

  std::string v2x_mode_name_;
  V2xMode v2x_mode_{V2xMode::kObserveOnly};
  double query_hz_{10.0};
  int external_object_stale_ms_{500};

  std::mutex cache_mutex_;
  std::optional<rclcpp::Time> external_received_time_;
  autoware_perception_msgs::msg::PredictedObjects external_cache_;

  std::optional<rclcpp::Time> last_internal_time_;

  rclcpp::Subscription<
      autoware_perception_msgs::msg::PredictedObjects>::SharedPtr sub_internal_;
  rclcpp::Subscription<
      autoware_perception_msgs::msg::PredictedObjects>::SharedPtr sub_external_;
  rclcpp::Publisher<autoware_perception_msgs::msg::PredictedObjects>::SharedPtr
      pub_fused_;
  rclcpp::TimerBase::SharedPtr fallback_timer_;
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__SCENIC_V2X_OBJECT_MERGER_NODE_HPP_
