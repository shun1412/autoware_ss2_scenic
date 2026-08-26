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

#include <dlfcn.h>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <initializer_list>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <scenic_interpreter/scenic_v2x_object_merger_node.hpp>
#include <stdexcept>
#include <string>
#include <thread>

namespace {

struct TopicCapture {
  std::optional<autoware_perception_msgs::msg::PredictedObjects> fused_msg;
  size_t fused_count{0};
};

class ScenicV2xObjectMergerNodeTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    const auto workspace_root =
        std::filesystem::current_path().parent_path().parent_path();
    const auto introspection_lib =
        workspace_root / "install" / "autoware_perception_msgs" / "lib" /
        "libautoware_perception_msgs__rosidl_typesupport_introspection_cpp.so";
    type_support_handle_ =
        ::dlopen(introspection_lib.c_str(), RTLD_LAZY | RTLD_GLOBAL);
    if (type_support_handle_ == nullptr) {
      throw std::runtime_error(std::string("failed to dlopen ") +
                               introspection_lib.string() + ": " + ::dlerror());
    }
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    if (type_support_handle_ != nullptr) {
      ::dlclose(type_support_handle_);
      type_support_handle_ = nullptr;
    }
  }

  static void spinExecutor(rclcpp::executors::SingleThreadedExecutor &executor,
                           std::chrono::milliseconds duration) {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  static auto makeMergerNode(const std::string &mode,
                             std::optional<int> stale_ms = std::nullopt,
                             double query_hz = 10.0)
      -> std::shared_ptr<scenic_interpreter::ScenicV2xObjectMergerNode> {
    rclcpp::NodeOptions options;
    options.append_parameter_override("scenic_dynamic_map_v2x_mode", mode);
    options.append_parameter_override("scenic_dynamic_map_query_hz", query_hz);
    if (stale_ms.has_value()) {
      options.append_parameter_override(
          "scenic_dynamic_map_external_object_stale_ms", *stale_ms);
    }
    return std::make_shared<scenic_interpreter::ScenicV2xObjectMergerNode>(
        options);
  }

  static auto makeObjectsMessage(const std::initializer_list<uint8_t> &ids)
      -> autoware_perception_msgs::msg::PredictedObjects {
    autoware_perception_msgs::msg::PredictedObjects msg;
    msg.header.frame_id = "map";

    for (const auto id : ids) {
      autoware_perception_msgs::msg::PredictedObject object;
      object.object_id.uuid[15] = id;

      autoware_perception_msgs::msg::ObjectClassification classification;
      classification.label =
          autoware_perception_msgs::msg::ObjectClassification::CAR;
      classification.probability = 1.0F;
      object.classification.push_back(classification);
      object.existence_probability = 1.0F;
      msg.objects.push_back(object);
    }

    return msg;
  }

  static inline void *type_support_handle_{nullptr};
};

TEST_F(ScenicV2xObjectMergerNodeTest, ObserveOnlyPassesThroughInternalObjects) {
  auto merger = makeMergerNode("observe_only");
  auto io_node =
      std::make_shared<rclcpp::Node>("object_merger_observe_only_io");
  TopicCapture capture;

  auto internal_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/perception/object_recognition/objects", 10);
  auto external_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/external/v2x/objects", 10);
  auto fused_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/perception/object_recognition/objects_fused", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.fused_msg = *msg;
        ++capture.fused_count;
      });
  (void)fused_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(merger);
  executor.add_node(io_node);

  external_pub->publish(makeObjectsMessage({9}));
  spinExecutor(executor, std::chrono::milliseconds(50));

  internal_pub->publish(makeObjectsMessage({1}));
  spinExecutor(executor, std::chrono::milliseconds(100));

  ASSERT_TRUE(capture.fused_msg.has_value());
  ASSERT_EQ(capture.fused_count, 1U);
  ASSERT_EQ(capture.fused_msg->objects.size(), 1U);
  EXPECT_EQ(capture.fused_msg->objects.front().object_id.uuid[15], 1U);
}

TEST_F(ScenicV2xObjectMergerNodeTest, OnModeAppendsFreshExternalObjects) {
  auto merger = makeMergerNode("on");
  auto io_node = std::make_shared<rclcpp::Node>("object_merger_on_mode_io");
  TopicCapture capture;

  auto internal_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/perception/object_recognition/objects", 10);
  auto external_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/external/v2x/objects", 10);
  auto fused_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/perception/object_recognition/objects_fused", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.fused_msg = *msg;
        ++capture.fused_count;
      });
  (void)fused_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(merger);
  executor.add_node(io_node);

  external_pub->publish(makeObjectsMessage({7, 8}));
  spinExecutor(executor, std::chrono::milliseconds(50));

  internal_pub->publish(makeObjectsMessage({1, 2}));
  spinExecutor(executor, std::chrono::milliseconds(100));

  ASSERT_TRUE(capture.fused_msg.has_value());
  ASSERT_EQ(capture.fused_count, 1U);
  ASSERT_EQ(capture.fused_msg->objects.size(), 4U);
  EXPECT_EQ(capture.fused_msg->objects[0].object_id.uuid[15], 1U);
  EXPECT_EQ(capture.fused_msg->objects[1].object_id.uuid[15], 2U);
  EXPECT_EQ(capture.fused_msg->objects[2].object_id.uuid[15], 7U);
  EXPECT_EQ(capture.fused_msg->objects[3].object_id.uuid[15], 8U);
}

TEST_F(ScenicV2xObjectMergerNodeTest,
       OnModeDefaultToleranceKeepsRecentExternalObjects) {
  auto merger = makeMergerNode("on");
  auto io_node =
      std::make_shared<rclcpp::Node>("object_merger_default_stale_io");
  TopicCapture capture;

  auto internal_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/perception/object_recognition/objects", 10);
  auto external_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/external/v2x/objects", 10);
  auto fused_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/perception/object_recognition/objects_fused", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.fused_msg = *msg;
        ++capture.fused_count;
      });
  (void)fused_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(merger);
  executor.add_node(io_node);

  external_pub->publish(makeObjectsMessage({5}));
  spinExecutor(executor, std::chrono::milliseconds(30));
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  internal_pub->publish(makeObjectsMessage({1}));
  spinExecutor(executor, std::chrono::milliseconds(100));

  ASSERT_TRUE(capture.fused_msg.has_value());
  ASSERT_EQ(capture.fused_count, 1U);
  ASSERT_EQ(capture.fused_msg->objects.size(), 2U);
  EXPECT_EQ(capture.fused_msg->objects[0].object_id.uuid[15], 1U);
  EXPECT_EQ(capture.fused_msg->objects[1].object_id.uuid[15], 5U);
}

TEST_F(ScenicV2xObjectMergerNodeTest, OnModeDropsStaleExternalObjects) {
  auto merger = makeMergerNode("on", 10);
  auto io_node = std::make_shared<rclcpp::Node>("object_merger_stale_io");
  TopicCapture capture;

  auto internal_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/perception/object_recognition/objects", 10);
  auto external_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/external/v2x/objects", 10);
  auto fused_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/perception/object_recognition/objects_fused", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.fused_msg = *msg;
        ++capture.fused_count;
      });
  (void)fused_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(merger);
  executor.add_node(io_node);

  external_pub->publish(makeObjectsMessage({5}));
  spinExecutor(executor, std::chrono::milliseconds(30));
  std::this_thread::sleep_for(std::chrono::milliseconds(30));

  internal_pub->publish(makeObjectsMessage({1}));
  spinExecutor(executor, std::chrono::milliseconds(100));

  ASSERT_TRUE(capture.fused_msg.has_value());
  ASSERT_EQ(capture.fused_count, 1U);
  ASSERT_EQ(capture.fused_msg->objects.size(), 1U);
  EXPECT_EQ(capture.fused_msg->objects.front().object_id.uuid[15], 1U);
}

} // namespace
