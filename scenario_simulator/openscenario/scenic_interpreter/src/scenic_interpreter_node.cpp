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

#include <rclcpp/rclcpp.hpp>
#include <scenic_interpreter/scenic_interpreter.hpp>

#include <lifecycle_msgs/msg/state.hpp>

#include <atomic>
#include <csignal>
#include <memory>

namespace
{
// Global flag for signal handling
std::atomic<bool> g_shutdown_requested{false};

// Global node pointer for cleanup in signal handler
std::weak_ptr<scenic_interpreter::ScenicInterpreter> g_node_weak;

void signal_handler(int signum)
{
  RCLCPP_INFO(
    rclcpp::get_logger("scenic_interpreter_node"),
    "Received signal %d, initiating graceful shutdown...", signum);

  g_shutdown_requested.store(true);

  // Try to trigger lifecycle transition if node is still alive
  if (auto node = g_node_weak.lock()) {
    try {
      // Request deactivation if active
      if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
        node->deactivate();
      }
      // Request cleanup
      if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        node->cleanup();
      }
    } catch (const std::exception & e) {
      RCLCPP_WARN(
        rclcpp::get_logger("scenic_interpreter_node"), "Exception during signal cleanup: %s",
        e.what());
    }
  }

  // Request ROS shutdown
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
}
}  // namespace

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  // Install signal handlers
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  rclcpp::NodeOptions node_options;
  auto node = std::make_shared<scenic_interpreter::ScenicInterpreter>(node_options);
  g_node_weak = node;

  RCLCPP_INFO(
    node->get_logger(), "Signal handlers installed for graceful shutdown (SIGINT, SIGTERM)");

  // Use executor to spin the lifecycle node
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node->get_node_base_interface());

  // Spin with shutdown check
  while (rclcpp::ok() && !g_shutdown_requested.load()) {
    executor.spin_some();
  }

  RCLCPP_INFO(node->get_logger(), "Shutting down scenic_interpreter...");

  // Ensure proper cleanup
  try {
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      node->deactivate();
    }
    if (node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
      node->cleanup();
    }
  } catch (const std::exception & e) {
    RCLCPP_WARN(node->get_logger(), "Exception during cleanup: %s", e.what());
  }

  // Clear the weak pointer before node destruction
  g_node_weak.reset();
  node.reset();

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }

  RCLCPP_INFO(
    rclcpp::get_logger("scenic_interpreter_node"), "scenic_interpreter shutdown complete");

  return 0;
}
