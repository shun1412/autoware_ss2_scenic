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

#include <arpa/inet.h>
#include <dlfcn.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_perception_msgs/msg/traffic_light_element.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <scenic_interpreter/scenic_v2x_bridge_node.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <nav_msgs/msg/odometry.hpp>

namespace {

struct ObservedRequest {
  std::string request_line;
  std::string path;
  std::string body;
};

struct ResponseSpec {
  int status_code{200};
  std::string body{"{}"};
  std::string content_type{"application/json"};
};

auto extractContentLength(const std::string &headers) -> size_t {
  std::istringstream stream(headers);
  std::string line;
  while (std::getline(stream, line)) {
    if (!line.empty() && line.back() == '\r') {
      line.pop_back();
    }
    constexpr char kHeaderName[] = "Content-Length:";
    if (line.rfind(kHeaderName, 0) == 0) {
      return static_cast<size_t>(
          std::stoul(line.substr(sizeof(kHeaderName) - 1)));
    }
  }
  return 0;
}

class FakeQueryServer {
public:
  FakeQueryServer() {
    server_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (server_fd_ < 0) {
      throw std::runtime_error("socket creation failed");
    }

    int reuse = 1;
    ::setsockopt(server_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    if (::bind(server_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) !=
        0) {
      ::close(server_fd_);
      throw std::runtime_error("bind failed");
    }
    if (::listen(server_fd_, 8) != 0) {
      ::close(server_fd_);
      throw std::runtime_error("listen failed");
    }

    socklen_t addr_len = sizeof(addr);
    if (::getsockname(server_fd_, reinterpret_cast<sockaddr *>(&addr),
                      &addr_len) != 0) {
      ::close(server_fd_);
      throw std::runtime_error("getsockname failed");
    }
    port_ = ntohs(addr.sin_port);
    server_thread_ = std::thread([this]() { serveLoop(); });
  }

  ~FakeQueryServer() {
    stop_.store(true);
    if (server_fd_ >= 0) {
      ::shutdown(server_fd_, SHUT_RDWR);
      ::close(server_fd_);
      server_fd_ = -1;
    }
    if (server_thread_.joinable()) {
      server_thread_.join();
    }
  }

  auto port() const -> int { return port_; }

  void enqueueJsonResponse(const std::string &path, int status_code,
                           const nlohmann::json &payload) {
    enqueueResponse(
        path, ResponseSpec{status_code, payload.dump(), "application/json"});
  }

  void enqueueTextResponse(const std::string &path, int status_code,
                           const std::string &body) {
    enqueueResponse(path, ResponseSpec{status_code, body, "text/plain"});
  }

  auto waitForRequestCount(size_t count, std::chrono::milliseconds timeout)
      -> bool {
    std::unique_lock<std::mutex> lock(mutex_);
    return cv_.wait_for(lock, timeout, [this, count]() {
      return observed_requests_.size() >= count;
    });
  }

  auto observedRequests() const -> std::vector<ObservedRequest> {
    std::lock_guard<std::mutex> lock(mutex_);
    return observed_requests_;
  }

private:
  void enqueueResponse(const std::string &path, ResponseSpec response) {
    std::lock_guard<std::mutex> lock(mutex_);
    responses_[path].push_back(std::move(response));
  }

  void serveLoop() {
    while (!stop_.load()) {
      sockaddr_in client_addr{};
      socklen_t client_len = sizeof(client_addr);
      const int client_fd = ::accept(
          server_fd_, reinterpret_cast<sockaddr *>(&client_addr), &client_len);
      if (client_fd < 0) {
        if (stop_.load()) {
          return;
        }
        continue;
      }
      serveConnection(client_fd);
    }
  }

  void serveConnection(int client_fd) {
    std::string request;
    char buffer[4096];
    size_t header_end = std::string::npos;
    size_t content_length = 0;

    while (true) {
      const ssize_t bytes_read = ::recv(client_fd, buffer, sizeof(buffer), 0);
      if (bytes_read <= 0) {
        break;
      }
      request.append(buffer, static_cast<size_t>(bytes_read));
      header_end = request.find("\r\n\r\n");
      if (header_end != std::string::npos) {
        content_length =
            extractContentLength(request.substr(0, header_end + 2));
        const size_t body_offset = header_end + 4;
        if (request.size() >= body_offset + content_length) {
          break;
        }
      }
    }

    ObservedRequest observed;
    if (header_end != std::string::npos) {
      const auto request_line_end = request.find("\r\n");
      if (request_line_end != std::string::npos) {
        observed.request_line = request.substr(0, request_line_end);
      }
      const auto body_offset = header_end + 4;
      observed.body = request.substr(body_offset, content_length);

      std::istringstream line_stream(observed.request_line);
      std::string method;
      line_stream >> method >> observed.path;
    }

    ResponseSpec response;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      observed_requests_.push_back(observed);
      auto it = responses_.find(observed.path);
      if (it != responses_.end() && !it->second.empty()) {
        response = std::move(it->second.front());
        it->second.pop_front();
      } else {
        response = ResponseSpec{
            404,
            R"({"error":"not_found","detail":"unexpected request"})",
            "application/json",
        };
      }
    }
    cv_.notify_all();

    const std::string header =
        "HTTP/1.1 " + std::to_string(response.status_code) +
        " Test\r\nContent-Type: " + response.content_type +
        "\r\nContent-Length: " + std::to_string(response.body.size()) +
        "\r\nConnection: close\r\n\r\n";
    ::send(client_fd, header.data(), header.size(), 0);
    ::send(client_fd, response.body.data(), response.body.size(), 0);
    ::close(client_fd);
  }

  int server_fd_{-1};
  int port_{0};
  std::atomic<bool> stop_{false};
  std::thread server_thread_;

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  std::vector<ObservedRequest> observed_requests_;
  std::unordered_map<std::string, std::deque<ResponseSpec>> responses_;
};

struct TopicCapture {
  std::optional<autoware_perception_msgs::msg::PredictedObjects> objects_msg;
  std::optional<autoware_perception_msgs::msg::TrafficLightGroupArray>
      traffic_msg;
  size_t objects_count{0};
  size_t traffic_count{0};
};

class ScenicV2xBridgeNodeTest : public ::testing::Test {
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

  static auto makeClock(double seconds) -> rosgraph_msgs::msg::Clock {
    rosgraph_msgs::msg::Clock clock;
    const auto sec_part = static_cast<int32_t>(seconds);
    const auto nanosec_part =
        static_cast<uint32_t>((seconds - static_cast<double>(sec_part)) * 1e9);
    clock.clock.sec = sec_part;
    clock.clock.nanosec = nanosec_part;
    return clock;
  }

  static auto makeOdometry(double x, double y) -> nav_msgs::msg::Odometry {
    nav_msgs::msg::Odometry odom;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation.w = 1.0;
    return odom;
  }

  static auto makeCanonicalObjects(double x, double y, double vx, double vy,
                                   double seconds)
      -> autoware_perception_msgs::msg::PredictedObjects {
    autoware_perception_msgs::msg::PredictedObjects objects;
    objects.header.frame_id = "map";
    objects.header.stamp = makeClock(seconds).clock;

    autoware_perception_msgs::msg::PredictedObject object;
    object.existence_probability = 1.0F;
    object.kinematics.initial_pose_with_covariance.pose.position.x = x;
    object.kinematics.initial_pose_with_covariance.pose.position.y = y;
    object.kinematics.initial_pose_with_covariance.pose.orientation.w = 1.0;
    object.kinematics.initial_twist_with_covariance.twist.linear.x = vx;
    object.kinematics.initial_twist_with_covariance.twist.linear.y = vy;
    object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
    object.shape.dimensions.x = 4.2;
    object.shape.dimensions.y = 1.9;
    object.shape.dimensions.z = 1.5;
    objects.objects.push_back(std::move(object));
    return objects;
  }

  static auto makeBridgeNode(int port, const std::string &mode,
                             const std::string &run_id = "run-test")
      -> std::shared_ptr<scenic_interpreter::ScenicV2xBridgeNode> {
    rclcpp::NodeOptions options;
    options.append_parameter_override("scenic_dynamic_map_run_id", run_id);
    options.append_parameter_override("scenic_dynamic_map_query_url",
                                      std::string("http://127.0.0.1:") +
                                          std::to_string(port));
    options.append_parameter_override("scenic_dynamic_map_v2x_mode", mode);
    options.append_parameter_override("scenic_dynamic_map_query_hz", 0.1);
    options.append_parameter_override("scenic_dynamic_map_max_age_ms", 200);
    options.append_parameter_override("scenic_dynamic_map_radius_m", 80.0);
    return std::make_shared<scenic_interpreter::ScenicV2xBridgeNode>(options);
  }

  static inline void *type_support_handle_{nullptr};
};

TEST_F(ScenicV2xBridgeNodeTest, PublishesObjectsAndTrafficSignalsInOnMode) {
  FakeQueryServer server;
  server.enqueueJsonResponse(
      "/v1/query/nearby-objects", 200,
      {{"objects",
        {{{"entity_id", "npc_1"},
          {"entity_role", "npc"},
          {"pose",
           {{"position", {{"x", 12.0}, {"y", 8.0}, {"z", 0.0}}},
            {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}}},
          {"twist",
           {{"linear", {{"x", 3.0}, {"y", 0.0}, {"z", 0.0}}},
            {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
          {"acceleration",
           {{"linear", {{"x", 0.5}, {"y", 0.0}, {"z", 0.0}}},
            {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
          {"bounding_box",
           {{"dimensions", {{"x", 4.2}, {"y", 1.9}, {"z", 1.5}}}}},
          {"distance_m", 3.0},
          {"lanelet_id", 101},
          {"on_lane", true},
          {"route_progress", 2.5},
          {"last_update_sim_time", 12.3},
          {"source_raw_available", true},
          {"source_ss2_available", true}}}}});
  server.enqueueJsonResponse("/v1/query/traffic-signals", 200,
                             {{"traffic_signals",
                               {{{"signal_id", "sig-1001"},
                                 {"way_id", 1001},
                                 {"relation_ids", {1, 2}},
                                 {"color", "green"},
                                 {"state_string", "green solidOn circle"},
                                 {"last_update_sim_time", 12.3}}}}});

  auto bridge = makeBridgeNode(server.port(), "on");
  auto io_node = std::make_shared<rclcpp::Node>("bridge_test_io_node");
  TopicCapture capture;

  auto odom_pub = io_node->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", 1);
  auto clock_pub = io_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  auto objects_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/external/v2x/objects", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.objects_msg = *msg;
        ++capture.objects_count;
      });
  auto traffic_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::TrafficLightGroupArray>(
      "/external/traffic_signals", 10,
      [&capture](
          const autoware_perception_msgs::msg::TrafficLightGroupArray::SharedPtr
              msg) {
        capture.traffic_msg = *msg;
        ++capture.traffic_count;
      });
  (void)objects_sub;
  (void)traffic_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(io_node);

  odom_pub->publish(makeOdometry(10.0, 20.0));
  clock_pub->publish(makeClock(12.3));
  spinExecutor(executor, std::chrono::milliseconds(100));

  bridge->runOnce();
  ASSERT_TRUE(server.waitForRequestCount(2, std::chrono::milliseconds(3000)));
  spinExecutor(executor, std::chrono::milliseconds(100));

  ASSERT_TRUE(capture.objects_msg.has_value());
  ASSERT_TRUE(capture.traffic_msg.has_value());
  ASSERT_EQ(capture.objects_msg->objects.size(), 1U);
  ASSERT_EQ(capture.traffic_msg->traffic_light_groups.size(), 1U);

  const auto &object = capture.objects_msg->objects.front();
  EXPECT_EQ(capture.objects_msg->header.frame_id, "map");
  ASSERT_EQ(object.classification.size(), 1U);
  EXPECT_EQ(object.classification.front().label,
            autoware_perception_msgs::msg::ObjectClassification::CAR);
  EXPECT_FLOAT_EQ(object.existence_probability, 1.0F);
  EXPECT_EQ(object.shape.type,
            autoware_perception_msgs::msg::Shape::BOUNDING_BOX);
  EXPECT_DOUBLE_EQ(object.shape.dimensions.x, 4.2);
  EXPECT_EQ(object.object_id.uuid,
            (std::array<uint8_t, 16>{182, 230, 214, 111, 122, 187, 92, 254, 141,
                                     24, 151, 164, 55, 33, 164, 208}));

  // Verify predicted_paths is populated (prevents SIGSEGV in
  // behavior_path_planner)
  ASSERT_FALSE(object.kinematics.predicted_paths.empty());
  const auto &pred_path = object.kinematics.predicted_paths.front();
  EXPECT_FLOAT_EQ(pred_path.confidence, 1.0F);
  EXPECT_FALSE(pred_path.path.empty());
  // First waypoint should match the object's initial pose
  EXPECT_DOUBLE_EQ(pred_path.path.front().position.x, 12.0);
  EXPECT_DOUBLE_EQ(pred_path.path.front().position.y, 8.0);

  const auto &traffic_group = capture.traffic_msg->traffic_light_groups.front();
  EXPECT_EQ(traffic_group.traffic_light_group_id, 1001);
  ASSERT_EQ(traffic_group.elements.size(), 1U);
  EXPECT_EQ(traffic_group.elements.front().color,
            autoware_perception_msgs::msg::TrafficLightElement::GREEN);
  EXPECT_EQ(traffic_group.elements.front().shape,
            autoware_perception_msgs::msg::TrafficLightElement::CIRCLE);
  EXPECT_EQ(traffic_group.elements.front().status,
            autoware_perception_msgs::msg::TrafficLightElement::SOLID_ON);

  const auto requests = server.observedRequests();
  ASSERT_EQ(requests.size(), 2U);
  const auto nearby_request = nlohmann::json::parse(requests[0].body);
  EXPECT_EQ(nearby_request.at("run_id").get<std::string>(), "run-test");
  EXPECT_DOUBLE_EQ(
      nearby_request.at("center_pose").at("position").at("x").get<double>(),
      10.0);
}

TEST_F(ScenicV2xBridgeNodeTest, ObserveOnlyQueriesWithoutPublishing) {
  FakeQueryServer server;
  server.enqueueJsonResponse("/v1/query/nearby-objects", 200,
                             {{"objects", nlohmann::json::array()}});
  server.enqueueJsonResponse("/v1/query/traffic-signals", 200,
                             {{"traffic_signals", nlohmann::json::array()}});

  auto bridge = makeBridgeNode(server.port(), "observe_only");
  auto io_node = std::make_shared<rclcpp::Node>("bridge_test_observe_only_io");
  TopicCapture capture;

  auto odom_pub = io_node->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", 1);
  auto clock_pub = io_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  auto objects_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/external/v2x/objects", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr) {
        ++capture.objects_count;
      });
  auto traffic_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::TrafficLightGroupArray>(
      "/external/traffic_signals", 10,
      [&capture](const autoware_perception_msgs::msg::TrafficLightGroupArray::
                     SharedPtr) { ++capture.traffic_count; });
  (void)objects_sub;
  (void)traffic_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(io_node);

  odom_pub->publish(makeOdometry(0.0, 0.0));
  clock_pub->publish(makeClock(1.0));
  spinExecutor(executor, std::chrono::milliseconds(100));

  bridge->runOnce();
  ASSERT_TRUE(server.waitForRequestCount(2, std::chrono::milliseconds(3000)));
  spinExecutor(executor, std::chrono::milliseconds(100));

  EXPECT_EQ(capture.objects_count, 0U);
  EXPECT_EQ(capture.traffic_count, 0U);
}

TEST_F(ScenicV2xBridgeNodeTest,
       UsesCanonicalObjectsTopicBeforeNearbyObjectsQuery) {
  FakeQueryServer server;
  server.enqueueJsonResponse("/v1/query/traffic-signals", 200,
                             {{"traffic_signals", nlohmann::json::array()}});

  auto bridge = makeBridgeNode(server.port(), "on");
  auto io_node =
      std::make_shared<rclcpp::Node>("bridge_test_canonical_objects_io");
  TopicCapture capture;

  auto clock_pub = io_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  auto canonical_objects_pub =
      io_node
          ->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
              "/scenic/v2x/canonical_objects", 1);
  auto objects_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/external/v2x/objects", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.objects_msg = *msg;
        ++capture.objects_count;
      });
  auto traffic_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::TrafficLightGroupArray>(
      "/external/traffic_signals", 10,
      [&capture](
          const autoware_perception_msgs::msg::TrafficLightGroupArray::SharedPtr
              msg) {
        capture.traffic_msg = *msg;
        ++capture.traffic_count;
      });
  (void)objects_sub;
  (void)traffic_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(io_node);

  clock_pub->publish(makeClock(7.5));
  canonical_objects_pub->publish(
      makeCanonicalObjects(42.0, -3.0, 2.0, 0.0, 7.5));
  spinExecutor(executor, std::chrono::milliseconds(100));

  bridge->runOnce();
  ASSERT_TRUE(server.waitForRequestCount(1, std::chrono::milliseconds(3000)));
  spinExecutor(executor, std::chrono::milliseconds(100));

  const auto requests = server.observedRequests();
  ASSERT_EQ(requests.size(), 1U);
  EXPECT_EQ(requests.front().path, "/v1/query/traffic-signals");

  ASSERT_TRUE(capture.objects_msg.has_value());
  ASSERT_TRUE(capture.traffic_msg.has_value());
  ASSERT_EQ(capture.objects_msg->objects.size(), 1U);
  EXPECT_DOUBLE_EQ(capture.objects_msg->objects.front()
                       .kinematics.initial_pose_with_covariance.pose.position.x,
                   42.0);
  EXPECT_DOUBLE_EQ(capture.objects_msg->objects.front()
                       .kinematics.initial_pose_with_covariance.pose.position.y,
                   -3.0);
}

TEST_F(ScenicV2xBridgeNodeTest, OffModeSkipsQueriesAndPublish) {
  FakeQueryServer server;
  auto bridge = makeBridgeNode(server.port(), "off");
  auto io_node = std::make_shared<rclcpp::Node>("bridge_test_off_mode_io");
  TopicCapture capture;

  auto odom_pub = io_node->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", 1);
  auto clock_pub = io_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  auto objects_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/external/v2x/objects", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr) {
        ++capture.objects_count;
      });
  auto traffic_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::TrafficLightGroupArray>(
      "/external/traffic_signals", 10,
      [&capture](const autoware_perception_msgs::msg::TrafficLightGroupArray::
                     SharedPtr) { ++capture.traffic_count; });
  (void)objects_sub;
  (void)traffic_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(io_node);

  odom_pub->publish(makeOdometry(0.0, 0.0));
  clock_pub->publish(makeClock(1.0));
  spinExecutor(executor, std::chrono::milliseconds(100));

  bridge->runOnce();
  spinExecutor(executor, std::chrono::milliseconds(100));

  EXPECT_TRUE(server.observedRequests().empty());
  EXPECT_EQ(capture.objects_count, 0U);
  EXPECT_EQ(capture.traffic_count, 0U);
}

TEST_F(ScenicV2xBridgeNodeTest,
       MissingEgoPosePublishesEmptyObjectsAndTrafficSignals) {
  FakeQueryServer server;
  // Fix 4: bridge now queries nearby-objects with fallback origin even
  // when ego odometry is unavailable.
  server.enqueueJsonResponse("/v1/query/nearby-objects", 200,
                             {{"objects", nlohmann::json::array()}});
  server.enqueueJsonResponse("/v1/query/traffic-signals", 200,
                             {{"traffic_signals",
                               {{{"signal_id", "sig-2001"},
                                 {"way_id", 2001},
                                 {"relation_ids", nlohmann::json::array()},
                                 {"color", "RED"},
                                 {"state_string", "RED"},
                                 {"last_update_sim_time", 5.0}}}}});

  auto bridge = makeBridgeNode(server.port(), "on");
  auto io_node = std::make_shared<rclcpp::Node>("bridge_test_missing_ego_io");
  TopicCapture capture;

  auto clock_pub = io_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  auto objects_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/external/v2x/objects", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.objects_msg = *msg;
        ++capture.objects_count;
      });
  auto traffic_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::TrafficLightGroupArray>(
      "/external/traffic_signals", 10,
      [&capture](
          const autoware_perception_msgs::msg::TrafficLightGroupArray::SharedPtr
              msg) {
        capture.traffic_msg = *msg;
        ++capture.traffic_count;
      });
  (void)objects_sub;
  (void)traffic_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(io_node);

  clock_pub->publish(makeClock(5.0));
  spinExecutor(executor, std::chrono::milliseconds(100));

  bridge->runOnce();
  // Now expects 2 requests: nearby-objects (fallback) + traffic-signals
  ASSERT_TRUE(server.waitForRequestCount(2, std::chrono::milliseconds(3000)));
  spinExecutor(executor, std::chrono::milliseconds(100));

  const auto requests = server.observedRequests();
  ASSERT_EQ(requests.size(), 2U);
  // First request: nearby-objects with fallback origin (0,0,0) radius 10000
  EXPECT_EQ(requests[0].path, "/v1/query/nearby-objects");
  const auto nearby_request = nlohmann::json::parse(requests[0].body);
  EXPECT_DOUBLE_EQ(
      nearby_request.at("center_pose").at("position").at("x").get<double>(),
      0.0);
  EXPECT_DOUBLE_EQ(nearby_request.at("radius_m").get<double>(), 10000.0);
  EXPECT_EQ(requests[1].path, "/v1/query/traffic-signals");

  ASSERT_TRUE(capture.objects_msg.has_value());
  ASSERT_TRUE(capture.traffic_msg.has_value());
  EXPECT_TRUE(capture.objects_msg->objects.empty());
  ASSERT_EQ(capture.traffic_msg->traffic_light_groups.size(), 1U);
  ASSERT_EQ(capture.traffic_msg->traffic_light_groups.front().elements.size(),
            1U);
  EXPECT_EQ(
      capture.traffic_msg->traffic_light_groups.front().elements.front().color,
      autoware_perception_msgs::msg::TrafficLightElement::RED);
}
TEST_F(ScenicV2xBridgeNodeTest, QueryFailureClearsPreviouslyPublishedData) {
  FakeQueryServer server;
  server.enqueueJsonResponse(
      "/v1/query/nearby-objects", 200,
      {{"objects",
        {{{"entity_id", "ped_1"},
          {"entity_role", "pedestrian"},
          {"pose",
           {{"position", {{"x", 2.0}, {"y", 3.0}, {"z", 0.0}}},
            {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}}},
          {"twist",
           {{"linear", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}},
            {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
          {"acceleration", nullptr},
          {"dimensions", {{"x", 0.5}, {"y", 0.5}, {"z", 1.7}}},
          {"distance_m", 1.0},
          {"lanelet_id", 10},
          {"on_lane", true},
          {"route_progress", 1.0},
          {"last_update_sim_time", 10.0},
          {"source_raw_available", true},
          {"source_ss2_available", true}}}}});
  server.enqueueJsonResponse("/v1/query/traffic-signals", 200,
                             {{"traffic_signals",
                               {{{"signal_id", "sig-3001"},
                                 {"way_id", 3001},
                                 {"relation_ids", nlohmann::json::array()},
                                 {"color", "yellow"},
                                 {"state_string", "yellow solidOn circle"},
                                 {"last_update_sim_time", 10.0}}}}});
  server.enqueueTextResponse("/v1/query/nearby-objects", 500, "backend failed");
  server.enqueueTextResponse("/v1/query/traffic-signals", 500,
                             "backend failed");

  auto bridge = makeBridgeNode(server.port(), "on");
  auto io_node = std::make_shared<rclcpp::Node>("bridge_test_query_failure_io");
  TopicCapture capture;

  auto odom_pub = io_node->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", 1);
  auto clock_pub = io_node->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort());
  auto objects_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::PredictedObjects>(
      "/external/v2x/objects", 10,
      [&capture](
          const autoware_perception_msgs::msg::PredictedObjects::SharedPtr
              msg) {
        capture.objects_msg = *msg;
        ++capture.objects_count;
      });
  auto traffic_sub = io_node->create_subscription<
      autoware_perception_msgs::msg::TrafficLightGroupArray>(
      "/external/traffic_signals", 10,
      [&capture](
          const autoware_perception_msgs::msg::TrafficLightGroupArray::SharedPtr
              msg) {
        capture.traffic_msg = *msg;
        ++capture.traffic_count;
      });
  (void)objects_sub;
  (void)traffic_sub;

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(bridge);
  executor.add_node(io_node);

  odom_pub->publish(makeOdometry(0.0, 0.0));
  clock_pub->publish(makeClock(10.0));
  spinExecutor(executor, std::chrono::milliseconds(100));

  bridge->runOnce();
  ASSERT_TRUE(server.waitForRequestCount(2, std::chrono::milliseconds(3000)));
  spinExecutor(executor, std::chrono::milliseconds(100));
  ASSERT_TRUE(capture.objects_msg.has_value());
  ASSERT_TRUE(capture.traffic_msg.has_value());
  EXPECT_EQ(capture.objects_msg->objects.size(), 1U);
  EXPECT_EQ(capture.traffic_msg->traffic_light_groups.size(), 1U);

  bridge->runOnce();
  ASSERT_TRUE(server.waitForRequestCount(4, std::chrono::milliseconds(3000)));
  spinExecutor(executor, std::chrono::milliseconds(100));

  ASSERT_TRUE(capture.objects_msg.has_value());
  ASSERT_TRUE(capture.traffic_msg.has_value());
  EXPECT_TRUE(capture.objects_msg->objects.empty());
  EXPECT_TRUE(capture.traffic_msg->traffic_light_groups.empty());
}

} // namespace
