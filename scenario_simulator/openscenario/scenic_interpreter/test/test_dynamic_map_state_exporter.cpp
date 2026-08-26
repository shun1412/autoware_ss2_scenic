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
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <future>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <scenic_interpreter/dynamic_map_state_exporter.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

struct ObservedRequest {
  std::string request_line;
  std::string body;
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
      return static_cast<size_t>(std::stoul(line.substr(sizeof(kHeaderName) - 1)));
    }
  }
  throw std::runtime_error("Content-Length header missing");
}

class FakeBrokerServer {
public:
  FakeBrokerServer() {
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
    if (::bind(server_fd_, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
      ::close(server_fd_);
      throw std::runtime_error("bind failed");
    }
    if (::listen(server_fd_, 1) != 0) {
      ::close(server_fd_);
      throw std::runtime_error("listen failed");
    }

    socklen_t addr_len = sizeof(addr);
    if (::getsockname(server_fd_, reinterpret_cast<sockaddr *>(&addr), &addr_len) != 0) {
      ::close(server_fd_);
      throw std::runtime_error("getsockname failed");
    }
    port_ = ntohs(addr.sin_port);

    server_thread_ = std::thread([this]() { serveOnce(); });
  }

  ~FakeBrokerServer() {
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

  auto waitForRequest(std::chrono::milliseconds timeout) -> std::optional<ObservedRequest> {
    if (request_future_.wait_for(timeout) != std::future_status::ready) {
      return std::nullopt;
    }
    return request_future_.get();
  }

private:
  void serveOnce() {
    ObservedRequest observed;

    sockaddr_in client_addr{};
    socklen_t client_len = sizeof(client_addr);
    const int client_fd = ::accept(
        server_fd_,
        reinterpret_cast<sockaddr *>(&client_addr),
        &client_len);
    if (client_fd < 0) {
      request_promise_.set_value(observed);
      return;
    }

    timeval timeout{};
    timeout.tv_sec = 5;
    timeout.tv_usec = 0;
    ::setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    std::string request;
    char buffer[4096];
    size_t content_length = 0;
    size_t header_end = std::string::npos;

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

    if (header_end != std::string::npos) {
      const auto request_line_end = request.find("\r\n");
      if (request_line_end != std::string::npos) {
        observed.request_line = request.substr(0, request_line_end);
      }
      observed.body = request.substr(header_end + 4, content_length);
    }

    constexpr char kResponse[] =
        "HTTP/1.1 202 Accepted\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
    ::send(client_fd, kResponse, sizeof(kResponse) - 1, 0);
    ::close(client_fd);
    request_promise_.set_value(std::move(observed));
  }

  int server_fd_{-1};
  int port_{0};
  std::promise<ObservedRequest> request_promise_;
  std::future<ObservedRequest> request_future_{request_promise_.get_future()};
  std::thread server_thread_;
};

class DynamicMapStateExporterTest : public ::testing::Test {
protected:
  static void SetUpTestSuite() {
    if (!rclcpp::ok()) {
      int argc = 0;
      rclcpp::init(argc, nullptr);
    }
  }

  static void TearDownTestSuite() {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }
};

} // namespace

TEST_F(DynamicMapStateExporterTest, DisabledWhenRunIdParameterIsEmpty) {
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "dynamic_map_exporter_disabled_test");
  scenic_interpreter::DynamicMapStateExporter exporter(
      node.get(), "http://127.0.0.1:5563");

  EXPECT_FALSE(exporter.is_enabled());
}

TEST_F(DynamicMapStateExporterTest, PostsSnapshotToBrokerWithRequiredFields) {
  FakeBrokerServer server;

  rclcpp::NodeOptions options;
  options.append_parameter_override("scenic_dynamic_map_run_id",
                                    std::string("run-exporter-test"));
  auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
      "dynamic_map_exporter_enabled_test", options);

  scenic_interpreter::DynamicMapStateExporter exporter(
      node.get(),
      "http://127.0.0.1:" + std::to_string(server.port()));
  ASSERT_TRUE(exporter.is_enabled());

  scenic_interpreter::EntityStateSnapshot entity_state;
  entity_state.entity_id = "npc_1";
  entity_state.has_lanelet_id = true;
  entity_state.lanelet_id = 3456;
  entity_state.on_lane = true;
  entity_state.route_progress = 42.5;
  entity_state.pose.position.x = 1.0;
  entity_state.pose.position.y = 2.0;
  entity_state.pose.orientation.w = 1.0;
  entity_state.twist.linear.x = 3.0;
  entity_state.acceleration.linear.x = 0.75;
  entity_state.bounding_box.dimensions.x = 4.8;
  entity_state.bounding_box.dimensions.y = 2.1;
  entity_state.bounding_box.dimensions.z = 1.7;

  scenic_interpreter::TrafficLightStateSnapshot traffic_light_state;
  traffic_light_state.signal_id = "7001";
  traffic_light_state.way_id = 7001;
  traffic_light_state.relation_ids = {9001, 9002};
  traffic_light_state.color = "green";
  traffic_light_state.state_string = "GREEN";
  traffic_light_state.last_seen_sim_time = 12.5;

  exporter.onNpcStatesUpdated({entity_state}, {traffic_light_state}, 12.5);

  const auto observed =
      server.waitForRequest(std::chrono::milliseconds(5000));
  ASSERT_TRUE(observed.has_value());
  EXPECT_EQ(observed->request_line, "POST /v1/admin/ss2-state HTTP/1.1");

  const auto payload = nlohmann::json::parse(observed->body);
  EXPECT_EQ(payload.at("run_id").get<std::string>(), "run-exporter-test");
  EXPECT_DOUBLE_EQ(payload.at("simulation_time").get<double>(), 12.5);
  ASSERT_EQ(payload.at("entity_states").size(), 1U);
  const auto &entity = payload.at("entity_states").at(0);
  EXPECT_EQ(entity.at("entity_id").get<std::string>(), "npc_1");
  EXPECT_EQ(entity.at("lanelet_id").get<int64_t>(), 3456);
  EXPECT_DOUBLE_EQ(entity.at("route_progress").get<double>(), 42.5);
  EXPECT_DOUBLE_EQ(
      entity.at("acceleration").at("linear").at("x").get<double>(), 0.75);
  EXPECT_TRUE(entity.contains("published_at_unix_ms"));
  EXPECT_GT(entity.at("published_at_unix_ms").get<int64_t>(), 0);

  ASSERT_EQ(payload.at("traffic_light_states").size(), 1U);
  const auto &traffic_light = payload.at("traffic_light_states").at(0);
  EXPECT_EQ(traffic_light.at("way_id").get<int64_t>(), 7001);
  EXPECT_EQ(
      traffic_light.at("relation_ids").get<std::vector<int64_t>>(),
      (std::vector<int64_t>{9001, 9002}));
}
