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

#ifndef SCENIC_INTERPRETER__SCENIC_INTERPRETER_HPP_
#define SCENIC_INTERPRETER__SCENIC_INTERPRETER_HPP_

#include <autoware_adapi_v1_msgs/msg/operation_mode_state.hpp>
#include <autoware_adapi_v1_msgs/msg/route_state.hpp>
#include <autoware_adapi_v1_msgs/srv/change_operation_mode.hpp>
#include <autoware_internal_msgs/msg/mission_remaining_distance_time.hpp>
#include <autoware_internal_planning_msgs/msg/scenario.hpp>
#include <autoware_perception_msgs/msg/predicted_objects.hpp>
#include <autoware_planning_msgs/msg/trajectory.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <scenic_interpreter/dynamic_map_state_exporter.hpp>
#include <scenic_interpreter/ego_route_progress_tracker.hpp>
#include <scenic_interpreter/engage_transition_logic.hpp>
#include <scenic_interpreter/scenic_bridge.hpp>
#include <scenic_interpreter/scenic_message_converter.hpp>
#include <traffic_simulator/api/api.hpp>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <scenic_api_schema.pb.h>
#include <tf2_ros/transform_broadcaster.h>

#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace scenic_interpreter {

/**
 * @brief Main Scenic interpreter node.
 *
 * Lifecycle node that receives Scenic requests via ZMQ and
 * controls simulation through traffic_simulator::API.
 */
class ScenicInterpreter : public rclcpp_lifecycle::LifecycleNode {
public:
  /**
   * @brief Construct a new Scenic Interpreter.
   *
   * @param options Node options.
   */
  explicit ScenicInterpreter(
      const rclcpp::NodeOptions &options = rclcpp::NodeOptions());

  /**
   * @brief Destructor.
   */
  ~ScenicInterpreter() override;

  // ===== Lifecycle callbacks =====

  /**
   * @brief Configure callback.
   *
   * Creates ZMQ bridge and registers request handler.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_configure(const rclcpp_lifecycle::State &) override;

  /**
   * @brief Activate callback.
   *
   * Starts ZMQ server.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_activate(const rclcpp_lifecycle::State &) override;

  /**
   * @brief Deactivate callback.
   *
   * Stops ZMQ server and cleans up API.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State &) override;

  /**
   * @brief Cleanup callback.
   *
   * Releases resources.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_cleanup(const rclcpp_lifecycle::State &) override;

  /**
   * @brief Shutdown callback.
   *
   * Emergency cleanup.
   */
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
  on_shutdown(const rclcpp_lifecycle::State &) override;

private:
  // ===== Request handlers =====

  /**
   * @brief Main request dispatcher.
   */
  scenic_api_schema::ScenicResponse
  handleRequest(const scenic_api_schema::ScenicRequest &request);

  /**
   * @brief Admin request dispatcher.
   */
  scenic_api_schema::ScenicResponse
  handleAdminRequest(const scenic_api_schema::ScenicRequest &request);

  /**
   * @brief Handle Initialize request.
   */
  scenic_api_schema::InitializeResponse
  handleInitialize(const scenic_api_schema::InitializeRequest &request);

  /**
   * @brief Handle SpawnEgo request.
   */
  scenic_api_schema::SpawnEgoResponse
  handleSpawnEgo(const scenic_api_schema::SpawnEgoRequest &request);

  /**
   * @brief Handle SpawnNPCVehicle request.
   */
  scenic_api_schema::SpawnNPCVehicleResponse handleSpawnNPCVehicle(
      const scenic_api_schema::SpawnNPCVehicleRequest &request);

  /**
   * @brief Handle SpawnPedestrian request.
   */
  scenic_api_schema::SpawnPedestrianResponse handleSpawnPedestrian(
      const scenic_api_schema::SpawnPedestrianRequest &request);

  /**
   * @brief Handle StartSimulation request.
   */
  scenic_api_schema::StartSimulationResponse handleStartSimulation(
      const scenic_api_schema::StartSimulationRequest &request);

  /**
   * @brief Handle UpdateNPCStates request.
   */
  scenic_api_schema::UpdateNPCStatesResponse handleUpdateNPCStates(
      const scenic_api_schema::UpdateNPCStatesRequest &request);

  /**
   * @brief Handle UpdateTrafficLights request.
   */
  scenic_api_schema::UpdateTrafficLightsResponse handleUpdateTrafficLights(
      const scenic_api_schema::UpdateTrafficLightsRequest &request);

  /**
   * @brief Handle GetTrafficLights request.
   */
  scenic_api_schema::GetTrafficLightsResponse handleGetTrafficLights(
      const scenic_api_schema::GetTrafficLightsRequest &request);

  /**
   * @brief Handle DespawnEntity request.
   */
  scenic_api_schema::DespawnEntityResponse
  handleDespawnEntity(const scenic_api_schema::DespawnEntityRequest &request);

  /**
   * @brief Handle Terminate request.
   */
  scenic_api_schema::TerminateResponse
  handleTerminate(const scenic_api_schema::TerminateRequest &request);

  /**
   * @brief Handle ServerStatus request.
   */
  scenic_api_schema::ServerStatusResponse handleServerStatus(
      const scenic_api_schema::ServerStatusRequest &request) const;

  // ===== Helpers =====

  /**
   * @brief Reset the current simulation session so the next Initialize can
   * start cleanly.
   */
  void resetSimulationSession();

  /**
   * @brief Execute a single NPC action.
   */
  void executeNPCAction(const scenic_api_schema::NPCAction &action);

  /**
   * @brief Check if Autoware is ready for Engage and send if so.
   */
  void checkAndSendEngage();

  /**
   * @brief Request an autonomous operation mode transition through AD API.
   */
  void requestChangeToAutonomous();

  /**
   * @brief Request Autoware control enablement after mode transition.
   */
  void requestEnableAutowareControl();

  /**
   * @brief Republish lane-driving trajectories with a fresh stamp for the
   * scenario selector integration path.
   */
  void maybePublishRefreshedScenarioSelectorTrajectory();

  /**
   * @brief Rate limit AD API retries for engage fallback.
   */
  bool shouldRetryOperationModeRequest(
      const std::optional<rclcpp::Time> &last_request_time) const;

  /**
   * @brief Wait for sensor data to be available before initialization.
   *
   * This ensures that Autoware's NDT scan matcher has sensor data
   * in its buffer before localization initialization is attempted.
   *
   * @param timeout_seconds Timeout duration in seconds.
   * @return true if sensor data is received, false if timeout.
   */
  bool waitForSensorData(int timeout_seconds = 30);

  // ===== Member variables =====

  // ZMQ communication
  std::unique_ptr<ScenicBridge> bridge_;
  std::unique_ptr<ScenicBridge> admin_bridge_;

  // traffic_simulator API
  std::unique_ptr<traffic_simulator::API> api_;

  // Message converter
  ScenicMessageConverter converter_;

  // Ego management
  std::string ego_entity_name_;
  bool ego_spawned_{false};
  geometry_msgs::msg::Pose ego_goal_pose_;
  bool engage_sent_{false}; // Track if Engage has been sent

  // Pedestrian entity tracking
  std::unordered_set<std::string> pedestrian_names_;

  // Time management
  double scenario_start_time_{-1.0};

  // Map path (stored from Initialize for API creation)
  std::string map_path_;
  double step_time_{0.02};

  // ROS2 parameters
  std::string scenic_bridge_address_;
  int scenic_bridge_port_;
  int scenic_bridge_admin_port_;
  bool run_active_{false};

  // TF and Localization (for AWSIM mode)
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr localization_timer_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Odometry>::SharedPtr
      odometry_pub_;
  rclcpp_lifecycle::LifecyclePublisher<
      geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<
      geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr
      twist_pub_; // For stop_check in pose_initializer
  rclcpp_lifecycle::LifecyclePublisher<
      autoware_perception_msgs::msg::PredictedObjects>::SharedPtr
      canonical_v2x_objects_pub_;
  geometry_msgs::msg::Pose current_ego_pose_;
  geometry_msgs::msg::Twist current_ego_twist_;
  // T6: Mutex to protect ego state shared between ZMQ and timer threads (§17.2)
  mutable std::mutex ego_state_mutex_;

  // T8: Intermediate waypoint tracking for FollowTrajectoryAction (§17.2)
  std::unordered_map<std::string, size_t> trajectory_waypoint_index_;

  /**
   * @brief Publish TF and localization data.
   */
  void publishLocalization();

  /**
   * @brief Publish canonical map-frame V2X objects for the bridge node.
   */
  void publishCanonicalV2xObjects(
      const std::vector<EntityStateSnapshot> &entity_states,
      double simulation_time);

  // LiDAR data monitoring (for NDT initialization timing)
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::RouteState>::SharedPtr
      route_state_sub_;
  rclcpp::Subscription<autoware_adapi_v1_msgs::msg::OperationModeState>::
      SharedPtr operation_mode_state_sub_;
  rclcpp::Subscription<autoware_internal_planning_msgs::msg::Scenario>::
      SharedPtr planning_scenario_sub_;
  rclcpp::Subscription<autoware_planning_msgs::msg::Trajectory>::SharedPtr
      lane_driving_trajectory_sub_;
  rclcpp::Subscription<
      autoware_internal_msgs::msg::MissionRemainingDistanceTime>::SharedPtr
      mission_remaining_distance_sub_;
  rclcpp::Publisher<autoware_planning_msgs::msg::Trajectory>::SharedPtr
      refreshed_scenario_selector_trajectory_pub_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr
      change_to_autonomous_client_;
  rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::SharedPtr
      enable_autoware_control_client_;
  EgoRouteProgressTracker ego_route_progress_tracker_;
  std::unique_ptr<DynamicMapStateExporter> dm_exporter_;
  std::optional<uint16_t> latest_route_state_;
  std::optional<autoware_adapi_v1_msgs::msg::OperationModeState>
      latest_operation_mode_state_;
  std::optional<autoware_internal_planning_msgs::msg::Scenario>
      latest_planning_scenario_;
  std::optional<autoware_planning_msgs::msg::Trajectory>
      latest_lane_driving_trajectory_;
  std::optional<rclcpp::Time> last_refreshed_lane_driving_trajectory_stamp_;
  std::optional<rclcpp::Time> last_change_to_autonomous_request_time_;
  std::optional<rclcpp::Time> last_enable_autoware_control_request_time_;
  std::atomic<bool> lidar_data_received_{false};
  std::atomic<int> lidar_data_count_{0};
  static constexpr int REQUIRED_LIDAR_FRAMES =
      10; // T4: Wait for N frames (§17.1)

  // ===== Termination Condition Monitoring =====

  /**
   * @brief Check and log termination conditions (goal reached, collision, near
   * miss).
   *
   * This function checks if any termination condition is met and logs it
   * to the ROS2 logger. This allows scenario_test_runner.py to detect
   * termination conditions from the Autoware-side logs (error.log).
   */
  void checkAndLogTerminationConditions();

  /**
   * @brief Queue a structured simulation event for the next response.
   */
  void enqueueSimulationEvent(scenic_api_schema::SimulationEventType type,
                              double simulation_time,
                              const std::string &primary_entity,
                              const std::string &secondary_entity,
                              double distance, const std::string &description,
                              int64_t lanelet_id = 0);

  /**
   * @brief Move pending simulation events into a response.
   */
  void
  flushSimulationEvents(scenic_api_schema::UpdateNPCStatesResponse &response);

  /**
   * @brief Calculate distance between two poses.
   */
  double calculateDistance(const geometry_msgs::msg::Pose &pose1,
                           const geometry_msgs::msg::Pose &pose2) const;

  /**
   * @brief Calculate surface-to-surface distance between two entities.
   *
   * This function calculates the distance between bounding box surfaces,
   * not center-to-center distance. This provides more accurate collision
   * detection for entities of different sizes.
   *
   * @param center_distance Center-to-center distance between entities
   * @param entity1_half_size Half of entity1's bounding box size (approximate
   * radius)
   * @param entity2_half_size Half of entity2's bounding box size (approximate
   * radius)
   * @return Distance between bounding box surfaces (negative if overlapping)
   */
  double calculateSurfaceDistance(double center_distance,
                                  double entity1_half_size,
                                  double entity2_half_size) const;

  // T14: Track traffic light lanelet IDs that have been set via
  // UpdateTrafficLights so their states can be returned in
  // UpdateNPCStatesResponse (§17.2)
  std::unordered_set<int64_t> tracked_traffic_light_ids_;

  // Structured simulation events emitted once per semantic event.
  std::vector<scenic_api_schema::SimulationEvent> pending_simulation_events_;
  std::unordered_set<std::string> emitted_simulation_event_keys_;

  // Termination condition state tracking
  bool goal_reached_logged_{false}; // Prevent duplicate logging
  bool near_miss_logged_{false};    // Prevent duplicate logging
  bool collision_logged_{false};    // Prevent duplicate logging
  bool driving_started_{false};     // Track DRIVING state entry
  double driving_start_time_{-1.0}; // Time when DRIVING state started
  double min_distance_to_npc_{
      std::numeric_limits<double>::max()}; // Track minimum distance
                                           // (surface-to-surface)

  // Termination thresholds (surface-to-surface distance)
  // These values must be synchronized with Scenic scenario files
  static constexpr double GOAL_THRESHOLD =
      5.0; // meters (center-to-center for goal)
  static constexpr double COLLISION_THRESHOLD =
      0.0; // meters (bounding boxes touching/overlapping)
  static constexpr double NEAR_MISS_THRESHOLD =
      1.0;                                        // meters (surface-to-surface)
  static constexpr double DRIVING_TIMEOUT = 30.0; // seconds
  static constexpr double OPERATION_MODE_REQUEST_RETRY_INTERVAL =
      1.0; // seconds

  // Entity bounding box sizes (approximate half-sizes for collision detection)
  // Ego vehicle: typical 4.5m x 1.8m → half-diagonal ≈ 2.4m, use
  // conservative 2.5m Pedestrian: typical 0.5m x 0.5m → half-diagonal ≈ 0.35m,
  // use 0.4m NPC vehicle: similar to ego
  static constexpr double EGO_HALF_SIZE = 2.5;         // meters
  static constexpr double PEDESTRIAN_HALF_SIZE = 0.4;  // meters
  static constexpr double NPC_VEHICLE_HALF_SIZE = 2.5; // meters
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__SCENIC_INTERPRETER_HPP_
