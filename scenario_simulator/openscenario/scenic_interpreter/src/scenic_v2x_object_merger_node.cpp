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

#include <scenic_interpreter/scenic_v2x_object_merger_node.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>

namespace scenic_interpreter {

namespace {

constexpr double kDefaultQueryHz = 10.0;
constexpr double kStaleWindowPeriods = 3.0;
constexpr int kMinExternalObjectStaleMs = 500;
constexpr int kFallbackTimerMs = 200;

auto computeDefaultExternalObjectStaleMs(double query_hz) -> int {
  const auto sanitized_query_hz = query_hz > 0.0 ? query_hz : kDefaultQueryHz;
  const auto query_period_ms = 1000.0 / sanitized_query_hz;
  return std::max(
      kMinExternalObjectStaleMs,
      static_cast<int>(std::ceil(query_period_ms * kStaleWindowPeriods)));
}

} // namespace

ScenicV2xObjectMergerNode::ScenicV2xObjectMergerNode(
    const rclcpp::NodeOptions &options)
    : rclcpp::Node("scenic_v2x_object_merger_node", options) {
  v2x_mode_name_ = declare_parameter("scenic_dynamic_map_v2x_mode",
                                     std::string("observe_only"));
  v2x_mode_ = parseMode(v2x_mode_name_);
  query_hz_ = declare_parameter("scenic_dynamic_map_query_hz", kDefaultQueryHz);
  if (query_hz_ <= 0.0) {
    RCLCPP_WARN(get_logger(),
                "scenic_dynamic_map_query_hz must be positive. Falling back to "
                "%.1f Hz.",
                kDefaultQueryHz);
    query_hz_ = kDefaultQueryHz;
  }
  external_object_stale_ms_ =
      declare_parameter("scenic_dynamic_map_external_object_stale_ms",
                        computeDefaultExternalObjectStaleMs(query_hz_));

  if (external_object_stale_ms_ < 0) {
    RCLCPP_WARN(get_logger(),
                "scenic_dynamic_map_external_object_stale_ms must be "
                "non-negative. Falling back to %d ms.",
                computeDefaultExternalObjectStaleMs(query_hz_));
    external_object_stale_ms_ = computeDefaultExternalObjectStaleMs(query_hz_);
  }

  sub_internal_ =
      create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
          "/perception/object_recognition/objects", rclcpp::QoS(10),
          std::bind(&ScenicV2xObjectMergerNode::onInternalObjects, this,
                    std::placeholders::_1));
  sub_external_ =
      create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
          "/external/v2x/objects", rclcpp::QoS(10),
          std::bind(&ScenicV2xObjectMergerNode::onExternalObjects, this,
                    std::placeholders::_1));
  pub_fused_ =
      create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
          "/perception/object_recognition/objects_fused", rclcpp::QoS(10));

  if (v2x_mode_ == V2xMode::kOn) {
    fallback_timer_ = create_wall_timer(
        std::chrono::milliseconds(kFallbackTimerMs),
        std::bind(&ScenicV2xObjectMergerNode::onFallbackTimer, this));
  }

  RCLCPP_INFO(get_logger(),
              "Configured scenic_v2x_object_merger_node: v2x_mode=%s, "
              "query_hz=%.2f, external_object_stale_ms=%d, "
              "fallback_timer_ms=%d",
              v2x_mode_name_.c_str(), query_hz_, external_object_stale_ms_,
              v2x_mode_ == V2xMode::kOn ? kFallbackTimerMs : 0);
}

void ScenicV2xObjectMergerNode::onInternalObjects(
    const autoware_perception_msgs::msg::PredictedObjects::SharedPtr msg) {
  if (v2x_mode_ != V2xMode::kOn) {
    pub_fused_->publish(*msg);
    return;
  }

  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    last_internal_time_ = this->now();
  }

  auto fused = *msg;
  const auto now = this->now();

  autoware_perception_msgs::msg::PredictedObjects external_snapshot;
  bool has_fresh_external = false;
  size_t appended_external_count = 0;

  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    if (external_received_time_.has_value()) {
      const auto age_ms =
          (now - *external_received_time_).nanoseconds() / 1'000'000;
      if (age_ms <= external_object_stale_ms_) {
        external_snapshot = external_cache_;
        has_fresh_external = true;
        appended_external_count = external_snapshot.objects.size();
      } else {
        external_cache_.objects.clear();
        external_received_time_.reset();
      }
    }
  }

  if (has_fresh_external) {
    fused.objects.reserve(fused.objects.size() +
                          external_snapshot.objects.size());
    for (const auto &external_object : external_snapshot.objects) {
      fused.objects.push_back(external_object);
    }
  }

  RCLCPP_INFO(get_logger(),
              "Fused object cycle: internal=%zu, appended_external=%zu, "
              "published=%zu",
              msg->objects.size(), appended_external_count,
              fused.objects.size());
  pub_fused_->publish(fused);
}

void ScenicV2xObjectMergerNode::onExternalObjects(
    const autoware_perception_msgs::msg::PredictedObjects::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(cache_mutex_);
  external_cache_ = *msg;
  external_received_time_ = this->now();
}

void ScenicV2xObjectMergerNode::onFallbackTimer() {
  if (v2x_mode_ != V2xMode::kOn) {
    return;
  }

  const auto now = this->now();
  bool should_fallback = false;
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    if (!last_internal_time_.has_value()) {
      // Internal objects have never been received — use fallback.
      should_fallback = true;
    } else {
      const auto since_internal_ms =
          (now - *last_internal_time_).nanoseconds() / 1'000'000;
      if (since_internal_ms > external_object_stale_ms_) {
        should_fallback = true;
      }
    }
  }

  if (should_fallback) {
    publishExternalOnly();
  }
}

void ScenicV2xObjectMergerNode::publishExternalOnly() {
  const auto now = this->now();

  autoware_perception_msgs::msg::PredictedObjects fused;
  fused.header.stamp = now;
  fused.header.frame_id = "map";

  size_t appended_external_count = 0;
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    if (external_received_time_.has_value()) {
      const auto age_ms =
          (now - *external_received_time_).nanoseconds() / 1'000'000;
      if (age_ms <= external_object_stale_ms_) {
        for (const auto &external_object : external_cache_.objects) {
          fused.objects.push_back(external_object);
        }
        appended_external_count = external_cache_.objects.size();
      }
    }
  }

  if (appended_external_count > 0) {
    RCLCPP_INFO(get_logger(),
                "Fallback publish: external_only=%zu, published=%zu",
                appended_external_count, fused.objects.size());
    pub_fused_->publish(fused);
  }
}

auto ScenicV2xObjectMergerNode::parseMode(const std::string &mode) const
    -> V2xMode {
  if (mode == "off") {
    return V2xMode::kOff;
  }
  if (mode == "observe_only") {
    return V2xMode::kObserveOnly;
  }
  if (mode == "on") {
    return V2xMode::kOn;
  }

  RCLCPP_WARN(get_logger(),
              "Unknown scenic_dynamic_map_v2x_mode '%s'. Treating it as off.",
              mode.c_str());
  return V2xMode::kOff;
}

} // namespace scenic_interpreter
