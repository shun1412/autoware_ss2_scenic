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

#include <scenic_interpreter/scenic_bridge.hpp>

#include <chrono>

namespace scenic_interpreter {

ScenicBridge::ScenicBridge(const std::string &address, int port)
    : address_(address), port_(port), context_(1) {}

ScenicBridge::~ScenicBridge() { stop(); }

void ScenicBridge::start() {
  if (running_.load()) {
    return;
  }

  socket_ = std::make_unique<zmq::socket_t>(context_, zmq::socket_type::rep);

  // Set socket options
  socket_->set(zmq::sockopt::rcvtimeo,
               100); // 100ms receive timeout for graceful shutdown

  std::string endpoint = "tcp://" + address_ + ":" + std::to_string(port_);
  socket_->bind(endpoint);

  running_.store(true);
  server_thread_ = std::thread(&ScenicBridge::serverLoop, this);
}

void ScenicBridge::stop() {
  running_.store(false);

  if (server_thread_.joinable()) {
    server_thread_.join();
  }

  if (socket_) {
    socket_->close();
    socket_.reset();
  }
}

void ScenicBridge::setRequestHandler(RequestHandler handler) {
  request_handler_ = std::move(handler);
}

bool ScenicBridge::isRunning() const { return running_.load(); }

void ScenicBridge::serverLoop() {
  while (running_.load()) {
    zmq::message_t message;

    // Non-blocking receive with timeout
    auto result = socket_->recv(message, zmq::recv_flags::none);
    if (!result.has_value()) {
      // Timeout or no message, continue loop
      continue;
    }

    // Deserialize request
    scenic_api_schema::ScenicRequest request;
    if (!request.ParseFromArray(message.data(),
                                static_cast<int>(message.size()))) {
      // Parse error - send empty response
      zmq::message_t empty_response;
      socket_->send(empty_response, zmq::send_flags::none);
      continue;
    }

    // Call handler
    scenic_api_schema::ScenicResponse response;
    if (request_handler_) {
      response = request_handler_(request);
    }

    // Serialize and send response
    std::string response_data;
    response.SerializeToString(&response_data);

    zmq::message_t response_message(response_data.size());
    memcpy(response_message.data(), response_data.data(), response_data.size());
    socket_->send(response_message, zmq::send_flags::none);
  }
}

} // namespace scenic_interpreter
