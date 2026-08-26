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

#ifndef SCENIC_INTERPRETER__SCENIC_BRIDGE_HPP_
#define SCENIC_INTERPRETER__SCENIC_BRIDGE_HPP_

#include <scenic_api_schema.pb.h>

#include <zmq.hpp>

#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <thread>

namespace scenic_interpreter
{

/**
 * @brief ZeroMQ server for Scenic communication.
 *
 * Implements a REP socket server that receives Scenic requests
 * and sends back responses. Runs in a separate thread.
 */
class ScenicBridge
{
public:
  using RequestHandler = std::function<
    scenic_api_schema::ScenicResponse(const scenic_api_schema::ScenicRequest &)>;

  /**
   * @brief Construct a new Scenic Bridge.
   *
   * @param address Address to bind to (e.g., "0.0.0.0").
   * @param port Port to bind to.
   */
  explicit ScenicBridge(const std::string & address, int port);

  /**
   * @brief Destructor. Stops the server if running.
   */
  ~ScenicBridge();

  // Non-copyable
  ScenicBridge(const ScenicBridge &) = delete;
  ScenicBridge & operator=(const ScenicBridge &) = delete;

  /**
   * @brief Start the ZMQ server.
   *
   * Binds the socket and starts the server thread.
   */
  void start();

  /**
   * @brief Stop the ZMQ server.
   *
   * Stops the server thread and closes the socket.
   */
  void stop();

  /**
   * @brief Set the request handler callback.
   *
   * @param handler Function to call when a request is received.
   */
  void setRequestHandler(RequestHandler handler);

  /**
   * @brief Check if the server is running.
   *
   * @return true if running.
   */
  bool isRunning() const;

private:
  /**
   * @brief Main server loop. Runs in a separate thread.
   */
  void serverLoop();

  std::string address_;
  int port_;
  zmq::context_t context_;
  std::unique_ptr<zmq::socket_t> socket_;
  std::thread server_thread_;
  std::atomic<bool> running_{false};
  RequestHandler request_handler_;
};

}  // namespace scenic_interpreter

#endif  // SCENIC_INTERPRETER__SCENIC_BRIDGE_HPP_
