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

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <boost/uuid/name_generator_sha1.hpp>
#include <boost/uuid/uuid_generators.hpp>
#include <geometry_msgs/msg/accel.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>
#include <scenic_interpreter/collision_footprint.hpp>
#include <scenic_interpreter/despawn_entity_logic.hpp>
#include <scenic_interpreter/engage_transition_logic.hpp>
#include <scenic_interpreter/reset_simulation_session_logic.hpp>
#include <scenic_interpreter/scenic_api_schema_version.hpp>
#include <scenic_interpreter/scenic_interpreter.hpp>
#include <sstream>
#include <stdexcept>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <traffic_simulator/api/configuration.hpp>
#include <traffic_simulator/data_type/lanelet_pose.hpp>
#include <traffic_simulator/data_type/route_option.hpp>
#include <traffic_simulator/lanelet_wrapper/distance.hpp>
#include <traffic_simulator/lanelet_wrapper/pose.hpp>
#include <traffic_simulator/utils/pose.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

namespace {

constexpr double kUnknownRouteProgress = -1.0;
constexpr double kRouteProgressHorizon = 1.0e9;
constexpr char kMapFrameId[] = "map";
constexpr char kCanonicalV2xObjectsTopic[] = "/scenic/v2x/canonical_objects";

auto includeCrosswalkForType(const scenic_api_schema::EntityType type) -> bool {
  return type == scenic_api_schema::ENTITY_TYPE_PEDESTRIAN;
}

auto routingGraphTypeForType(const scenic_api_schema::EntityType type)
    -> traffic_simulator::RoutingGraphType {
  return type == scenic_api_schema::ENTITY_TYPE_PEDESTRIAN
             ? traffic_simulator::RoutingGraphType::PEDESTRIAN
             : traffic_simulator::RoutingGraphType::VEHICLE_WITH_ROAD_SHOULDER;
}

auto toTrackerRouteState(const uint8_t route_state)
    -> scenic_interpreter::EgoRouteProgressTracker::RouteState {
  using RouteState = autoware_adapi_v1_msgs::msg::RouteState;
  using TrackerState = scenic_interpreter::EgoRouteProgressTracker::RouteState;

  switch (route_state) {
  case RouteState::UNSET:
    return TrackerState::UNSET;
  case RouteState::SET:
    return TrackerState::SET;
  case RouteState::CHANGING:
    return TrackerState::CHANGING;
  case RouteState::ARRIVED:
    return TrackerState::ARRIVED;
  default:
    return TrackerState::UNKNOWN;
  }
}

auto routeStateName(
    const scenic_interpreter::EgoRouteProgressTracker::RouteState state)
    -> const char * {
  using TrackerState = scenic_interpreter::EgoRouteProgressTracker::RouteState;

  switch (state) {
  case TrackerState::UNKNOWN:
    return "UNKNOWN";
  case TrackerState::UNSET:
    return "UNSET";
  case TrackerState::SET:
    return "SET";
  case TrackerState::CHANGING:
    return "CHANGING";
  case TrackerState::ARRIVED:
    return "ARRIVED";
  }
  return "UNKNOWN";
}

auto adapiRouteStateName(const uint16_t route_state) -> const char * {
  using RouteState = autoware_adapi_v1_msgs::msg::RouteState;

  switch (route_state) {
  case RouteState::UNSET:
    return "UNSET";
  case RouteState::SET:
    return "SET";
  case RouteState::ARRIVED:
    return "ARRIVED";
  case RouteState::CHANGING:
    return "CHANGING";
  default:
    return "UNKNOWN";
  }
}

auto operationModeName(const uint8_t operation_mode) -> const char * {
  using OperationModeState = autoware_adapi_v1_msgs::msg::OperationModeState;

  switch (operation_mode) {
  case OperationModeState::STOP:
    return "STOP";
  case OperationModeState::AUTONOMOUS:
    return "AUTONOMOUS";
  case OperationModeState::LOCAL:
    return "LOCAL";
  case OperationModeState::REMOTE:
    return "REMOTE";
  default:
    return "UNKNOWN";
  }
}

auto isLaneDrivingScenario(
    const autoware_internal_planning_msgs::msg::Scenario &scenario) -> bool {
  return scenario.current_scenario ==
         autoware_internal_planning_msgs::msg::Scenario::LANEDRIVING;
}

struct DynamicMapTrafficLightMetadata {
  int64_t way_id{0};
  std::vector<int64_t> relation_ids;
};

auto resolveDynamicMapTrafficLightMetadata(
    const hdmap_utils::HdMapUtils &hdmap_utils, const int64_t traffic_light_id)
    -> DynamicMapTrafficLightMetadata {
  lanelet::Id way_id = traffic_light_id;

  if (hdmap_utils.isTrafficLightRegulatoryElement(traffic_light_id)) {
    const auto traffic_light_members =
        hdmap_utils.getTrafficLightRegulatoryElement(traffic_light_id)
            ->getParameters<lanelet::ConstLineString3d>("refers");
    if (traffic_light_members.empty()) {
      throw std::runtime_error(
          "traffic light regulatory element has no refers members");
    }
    way_id = traffic_light_members.front().id();
  } else if (!hdmap_utils.isTrafficLight(traffic_light_id)) {
    throw std::runtime_error(
        "tracked traffic light id is neither way id nor relation id");
  }

  DynamicMapTrafficLightMetadata metadata;
  metadata.way_id = static_cast<int64_t>(way_id);

  const auto relation_ids =
      hdmap_utils.getTrafficLightRegulatoryElementIDsFromTrafficLight(way_id);
  metadata.relation_ids.reserve(relation_ids.size());
  for (const auto relation_id : relation_ids) {
    metadata.relation_ids.push_back(static_cast<int64_t>(relation_id));
  }
  return metadata;
}

auto computeRouteProgress(traffic_simulator::entity::EntityBase &entity,
                          const scenic_api_schema::EntityType type) -> double {
  try {
    const auto current_lanelet_pose = entity.getCanonicalizedLaneletPose();
    if (!current_lanelet_pose) {
      return kUnknownRouteProgress;
    }

    const auto goal_poses = entity.getGoalPoses();
    if (goal_poses.empty()) {
      return kUnknownRouteProgress;
    }

    const auto route_lanelets = entity.getRouteLanelets(kRouteProgressHorizon);
    const auto goal_lanelet_pose =
        traffic_simulator::pose::toCanonicalizedLaneletPose(
            goal_poses.back(), entity.getBoundingBox(), route_lanelets,
            includeCrosswalkForType(type),
            entity.getDefaultMatchingDistanceForLaneletPoseCalculation());
    if (!goal_lanelet_pose) {
      return kUnknownRouteProgress;
    }

    traffic_simulator::RoutingConfiguration routing_configuration;
    routing_configuration.routing_graph_type = routingGraphTypeForType(type);
    routing_configuration.allow_lane_change =
        type != scenic_api_schema::ENTITY_TYPE_PEDESTRIAN;

    const auto remaining_distance =
        traffic_simulator::lanelet_wrapper::distance::longitudinalDistance(
            static_cast<traffic_simulator::LaneletPose>(
                current_lanelet_pose.value()),
            static_cast<traffic_simulator::LaneletPose>(
                goal_lanelet_pose.value()),
            routing_configuration);
    if (!remaining_distance) {
      return kUnknownRouteProgress;
    }

    const double traveled_distance =
        std::max(0.0, entity.getTraveledDistance());
    const double total_distance =
        traveled_distance + std::max(0.0, remaining_distance.value());
    if (total_distance <= std::numeric_limits<double>::epsilon()) {
      return 1.0;
    }

    return std::clamp(traveled_distance / total_distance, 0.0, 1.0);
  } catch (const std::exception &) {
    return kUnknownRouteProgress;
  }
}

auto mergeRouteProgress(const double primary_progress,
                        const double fallback_progress) -> double {
  const bool primary_known = primary_progress >= 0.0;
  const bool fallback_known = fallback_progress >= 0.0;

  if (primary_known && fallback_known) {
    return std::max(primary_progress, fallback_progress);
  }
  if (primary_known) {
    return primary_progress;
  }
  if (fallback_known) {
    return fallback_progress;
  }
  return kUnknownRouteProgress;
}

auto toDynamicMapVector3(const geometry_msgs::msg::Vector3 &vector)
    -> scenic_interpreter::Vector3 {
  scenic_interpreter::Vector3 result;
  result.x = vector.x;
  result.y = vector.y;
  result.z = vector.z;
  return result;
}

auto toDynamicMapQuaternion(const geometry_msgs::msg::Quaternion &quaternion)
    -> scenic_interpreter::Quaternion {
  scenic_interpreter::Quaternion result;
  result.x = quaternion.x;
  result.y = quaternion.y;
  result.z = quaternion.z;
  result.w = quaternion.w;
  return result;
}

auto toDynamicMapPose(const geometry_msgs::msg::Pose &pose)
    -> scenic_interpreter::Pose {
  scenic_interpreter::Pose result;
  result.position.x = pose.position.x;
  result.position.y = pose.position.y;
  result.position.z = pose.position.z;
  result.orientation = toDynamicMapQuaternion(pose.orientation);
  return result;
}

auto toDynamicMapTwist(const geometry_msgs::msg::Twist &twist)
    -> scenic_interpreter::Twist {
  scenic_interpreter::Twist result;
  result.linear = toDynamicMapVector3(twist.linear);
  result.angular = toDynamicMapVector3(twist.angular);
  return result;
}

auto toDynamicMapAcceleration(const geometry_msgs::msg::Vector3 &linear)
    -> scenic_interpreter::Acceleration {
  scenic_interpreter::Acceleration result;
  result.linear = toDynamicMapVector3(linear);
  return result;
}

auto toDynamicMapBoundingBox(const double length, const double width,
                             const double height)
    -> scenic_interpreter::BoundingBox {
  scenic_interpreter::BoundingBox result;
  result.dimensions.x = length;
  result.dimensions.y = width;
  result.dimensions.z = height;
  return result;
}

auto trafficLightColorString(const scenic_api_schema::TrafficLightState &state)
    -> std::string {
  switch (state.color()) {
  case scenic_api_schema::TRAFFIC_LIGHT_COLOR_GREEN:
    return "green";
  case scenic_api_schema::TRAFFIC_LIGHT_COLOR_YELLOW:
    return "yellow";
  case scenic_api_schema::TRAFFIC_LIGHT_COLOR_RED:
    return "red";
  default:
    return "unknown";
  }
}

auto toBuiltinTime(const double seconds) -> builtin_interfaces::msg::Time {
  const double non_negative_seconds = std::max(0.0, seconds);
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(non_negative_seconds);
  stamp.nanosec = static_cast<uint32_t>(
      (non_negative_seconds - static_cast<double>(stamp.sec)) * 1e9);
  return stamp;
}

auto toGeometryVector3(const scenic_interpreter::Vector3 &vector)
    -> geometry_msgs::msg::Vector3 {
  geometry_msgs::msg::Vector3 result;
  result.x = vector.x;
  result.y = vector.y;
  result.z = vector.z;
  return result;
}

auto toGeometryQuaternion(const scenic_interpreter::Quaternion &quaternion)
    -> geometry_msgs::msg::Quaternion {
  geometry_msgs::msg::Quaternion result;
  result.x = quaternion.x;
  result.y = quaternion.y;
  result.z = quaternion.z;
  result.w = quaternion.w;
  return result;
}

auto toGeometryPose(const scenic_interpreter::Pose &pose)
    -> geometry_msgs::msg::Pose {
  geometry_msgs::msg::Pose result;
  result.position.x = pose.position.x;
  result.position.y = pose.position.y;
  result.position.z = pose.position.z;
  result.orientation = toGeometryQuaternion(pose.orientation);
  return result;
}

auto toGeometryTwist(const scenic_interpreter::Twist &twist)
    -> geometry_msgs::msg::Twist {
  geometry_msgs::msg::Twist result;
  result.linear = toGeometryVector3(twist.linear);
  result.angular = toGeometryVector3(twist.angular);
  return result;
}

auto toGeometryAccel(const scenic_interpreter::Acceleration &acceleration)
    -> geometry_msgs::msg::Accel {
  geometry_msgs::msg::Accel result;
  result.linear = toGeometryVector3(acceleration.linear);
  result.angular = toGeometryVector3(acceleration.angular);
  return result;
}

auto classificationLabelForRole(const std::string &entity_role)
    -> std::optional<uint8_t> {
  using Classification = autoware_perception_msgs::msg::ObjectClassification;
  if (entity_role == "npc") {
    return Classification::CAR;
  }
  if (entity_role == "pedestrian") {
    return Classification::PEDESTRIAN;
  }
  return std::nullopt;
}

auto makeUuid5FromEntityId(const std::string &entity_id)
    -> unique_identifier_msgs::msg::UUID {
  boost::uuids::name_generator_sha1 generator(boost::uuids::ns::dns());
  const auto boost_uuid = generator(entity_id);

  unique_identifier_msgs::msg::UUID uuid;
  std::copy(boost_uuid.begin(), boost_uuid.end(), uuid.uuid.begin());
  return uuid;
}

void setDefaultV2xCovariances(
    autoware_perception_msgs::msg::PredictedObject &object) {
  {
    auto &cov = object.kinematics.initial_pose_with_covariance.covariance;
    cov[0] = 1.0;
    cov[7] = 1.0;
    cov[14] = 0.5;
    cov[21] = 0.1;
    cov[28] = 0.1;
    cov[35] = 0.1;
  }
  {
    auto &cov = object.kinematics.initial_twist_with_covariance.covariance;
    cov[0] = 0.5;
    cov[7] = 0.5;
    cov[14] = 0.1;
    cov[21] = 0.1;
    cov[28] = 0.1;
    cov[35] = 0.1;
  }
}

auto makeConstantVelocityPredictedPath(const geometry_msgs::msg::Pose &pose,
                                       const geometry_msgs::msg::Twist &twist)
    -> autoware_perception_msgs::msg::PredictedPath {
  autoware_perception_msgs::msg::PredictedPath path;
  path.confidence = 1.0F;

  constexpr double kPredictionHorizon = 5.0;
  constexpr double kPredictionStep = 0.5;
  const double yaw =
      std::atan2(2.0 * (pose.orientation.w * pose.orientation.z +
                        pose.orientation.x * pose.orientation.y),
                 1.0 - 2.0 * (pose.orientation.y * pose.orientation.y +
                              pose.orientation.z * pose.orientation.z));
  const double cos_yaw = std::cos(yaw);
  const double sin_yaw = std::sin(yaw);

  for (double t = 0.0; t <= kPredictionHorizon; t += kPredictionStep) {
    geometry_msgs::msg::Pose waypoint;
    waypoint.position.x = pose.position.x + twist.linear.x * t * cos_yaw -
                          twist.linear.y * t * sin_yaw;
    waypoint.position.y = pose.position.y + twist.linear.x * t * sin_yaw +
                          twist.linear.y * t * cos_yaw;
    waypoint.position.z = pose.position.z;
    waypoint.orientation = pose.orientation;
    path.path.push_back(waypoint);
  }

  path.time_step = rclcpp::Duration::from_seconds(kPredictionStep);
  return path;
}

auto toPredictedObject(const scenic_interpreter::EntityStateSnapshot &snapshot)
    -> std::optional<autoware_perception_msgs::msg::PredictedObject> {
  const auto classification_label =
      classificationLabelForRole(snapshot.entity_role);
  if (!classification_label.has_value()) {
    return std::nullopt;
  }

  autoware_perception_msgs::msg::PredictedObject object;
  object.object_id = makeUuid5FromEntityId(snapshot.entity_id);
  object.existence_probability = 1.0F;

  autoware_perception_msgs::msg::ObjectClassification classification;
  classification.label = *classification_label;
  classification.probability = 1.0F;
  object.classification.push_back(classification);

  object.kinematics.initial_pose_with_covariance.pose =
      toGeometryPose(snapshot.pose);
  object.kinematics.initial_twist_with_covariance.twist =
      toGeometryTwist(snapshot.twist);
  object.kinematics.initial_acceleration_with_covariance.accel =
      toGeometryAccel(snapshot.acceleration);
  setDefaultV2xCovariances(object);
  object.kinematics.predicted_paths.push_back(makeConstantVelocityPredictedPath(
      object.kinematics.initial_pose_with_covariance.pose,
      object.kinematics.initial_twist_with_covariance.twist));

  object.shape.type = autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
  object.shape.dimensions = toGeometryVector3(snapshot.bounding_box.dimensions);
  return object;
}

} // namespace

namespace scenic_interpreter {

ScenicInterpreter::ScenicInterpreter(const rclcpp::NodeOptions &options)
    : rclcpp_lifecycle::LifecycleNode("scenic_interpreter", options) {
  RCLCPP_INFO(get_logger(), "ScenicInterpreter node created");
}

ScenicInterpreter::~ScenicInterpreter() {
  if (bridge_) {
    bridge_->stop();
  }
  if (admin_bridge_) {
    admin_bridge_->stop();
  }
}

void ScenicInterpreter::resetSimulationSession() {
  const auto reset_error =
      resetSimulationSessionState(ResetSimulationSessionContext{
          .api_initialized = static_cast<bool>(api_),
          .despawn_entities =
              [this]() {
                if (api_) {
                  api_->despawnEntities();
                }
              },
          .close_zmq_connection =
              [this]() {
                if (api_) {
                  api_->closeZMQConnection();
                }
              },
          .reset_api = [this]() { api_.reset(); },
          .ego_spawned = &ego_spawned_,
          .ego_entity_name = &ego_entity_name_,
          .scenario_start_time = &scenario_start_time_,
          .engage_sent = &engage_sent_,
          .run_active = &run_active_,
          .pending_simulation_events = &pending_simulation_events_,
          .emitted_simulation_event_keys = &emitted_simulation_event_keys_,
          .pedestrian_names = &pedestrian_names_,
          .tracked_traffic_light_ids = &tracked_traffic_light_ids_,
          .trajectory_waypoint_index = &trajectory_waypoint_index_,
          .goal_reached_logged = &goal_reached_logged_,
          .near_miss_logged = &near_miss_logged_,
          .collision_logged = &collision_logged_,
          .driving_started = &driving_started_,
          .driving_start_time = &driving_start_time_,
          .min_distance_to_npc = &min_distance_to_npc_,
          .reset_route_progress_tracker =
              [this]() { ego_route_progress_tracker_.reset(); },
      });

  ego_goal_pose_ = geometry_msgs::msg::Pose();
  latest_route_state_.reset();
  latest_operation_mode_state_.reset();
  latest_planning_scenario_.reset();
  latest_lane_driving_trajectory_.reset();
  last_refreshed_lane_driving_trajectory_stamp_.reset();
  last_change_to_autonomous_request_time_.reset();
  last_enable_autoware_control_request_time_.reset();
  {
    std::lock_guard<std::mutex> lock(ego_state_mutex_);
    current_ego_pose_ = geometry_msgs::msg::Pose();
    current_ego_twist_ = geometry_msgs::msg::Twist();
  }

  if (!reset_error.empty()) {
    throw std::runtime_error(reset_error);
  }
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ScenicInterpreter::on_configure(const rclcpp_lifecycle::State &) {
  // 1. Read parameters
  scenic_bridge_port_ = declare_parameter("scenic_bridge_port", 5556);
  scenic_bridge_admin_port_ =
      declare_parameter("scenic_bridge_admin_port", 5557);
  scenic_bridge_address_ =
      declare_parameter("scenic_bridge_address", std::string("0.0.0.0"));
  const auto scenic_dynamic_map_broker_url = declare_parameter(
      "scenic_dynamic_map_broker_url", std::string("http://127.0.0.1:5563"));

  // 2. Create ZMQ bridge
  bridge_ = std::make_unique<ScenicBridge>(scenic_bridge_address_,
                                           scenic_bridge_port_);
  admin_bridge_ = std::make_unique<ScenicBridge>(scenic_bridge_address_,
                                                 scenic_bridge_admin_port_);

  // 3. Register request handler
  bridge_->setRequestHandler(
      [this](const scenic_api_schema::ScenicRequest &req) {
        return handleRequest(req);
      });
  admin_bridge_->setRequestHandler(
      [this](const scenic_api_schema::ScenicRequest &req) {
        return handleAdminRequest(req);
      });

  // 4. Create TF broadcaster for AWSIM mode (when simple_sensor_simulator is
  // disabled)
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // 5. Create localization publishers
  odometry_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::QoS(1));
  pose_pub_ =
      this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "/localization/pose_estimator/pose_with_covariance", rclcpp::QoS(1));

  // 6. Create twist publisher for stop_check in pose_initializer
  twist_pub_ =
      this->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
          "/sensing/vehicle_velocity_converter/twist_with_covariance",
          rclcpp::QoS(1));
  canonical_v2x_objects_pub_ =
      this->create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
          kCanonicalV2xObjectsTopic, rclcpp::QoS(1));

  // 7. Create LiDAR subscription for monitoring sensor data availability
  // This is needed to ensure NDT scan matcher has data before initialization
  lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/sensing/lidar/concatenated/pointcloud", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
        if (msg && msg->width > 0) {
          lidar_data_count_++;
          if (lidar_data_count_ >= REQUIRED_LIDAR_FRAMES) {
            lidar_data_received_ = true;
          }
        }
      });
  RCLCPP_INFO(get_logger(),
              "LiDAR subscription created for NDT initialization timing");

  route_state_sub_ =
      this->create_subscription<autoware_adapi_v1_msgs::msg::RouteState>(
          "/api/routing/state", rclcpp::QoS(1).transient_local(),
          [this](const autoware_adapi_v1_msgs::msg::RouteState::SharedPtr msg) {
            if (!msg) {
              return;
            }
            latest_route_state_ = msg->state;
            const auto route_state = toTrackerRouteState(msg->state);
            ego_route_progress_tracker_.observeRouteState(route_state);
            RCLCPP_DEBUG(get_logger(), "Observed Autoware route state: %s",
                         routeStateName(route_state));
          });
  operation_mode_state_sub_ = this->create_subscription<
      autoware_adapi_v1_msgs::msg::OperationModeState>(
      "/api/operation_mode/state", rclcpp::QoS(1).transient_local(),
      [this](const autoware_adapi_v1_msgs::msg::OperationModeState::SharedPtr
                 msg) {
        if (!msg) {
          return;
        }
        latest_operation_mode_state_ = *msg;
      });
  refreshed_scenario_selector_trajectory_pub_ =
      this->create_publisher<autoware_planning_msgs::msg::Trajectory>(
          "/planning/scenario_planning/scenario_selector/trajectory",
          rclcpp::QoS(1));
  planning_scenario_sub_ =
      this->create_subscription<autoware_internal_planning_msgs::msg::Scenario>(
          "/planning/scenario_planning/scenario", rclcpp::QoS(1),
          [this](const autoware_internal_planning_msgs::msg::Scenario::SharedPtr
                     msg) {
            if (!msg) {
              return;
            }
            latest_planning_scenario_ = *msg;
            maybePublishRefreshedScenarioSelectorTrajectory();
          });
  lane_driving_trajectory_sub_ =
      this->create_subscription<autoware_planning_msgs::msg::Trajectory>(
          "/planning/scenario_planning/lane_driving/trajectory", rclcpp::QoS(1),
          [this](const autoware_planning_msgs::msg::Trajectory::SharedPtr msg) {
            if (!msg) {
              return;
            }
            latest_lane_driving_trajectory_ = *msg;
            maybePublishRefreshedScenarioSelectorTrajectory();
          });
  mission_remaining_distance_sub_ = this->create_subscription<
      autoware_internal_msgs::msg::MissionRemainingDistanceTime>(
      "/planning/mission_remaining_distance_time", rclcpp::QoS(1),
      [this](const autoware_internal_msgs::msg::MissionRemainingDistanceTime::
                 SharedPtr msg) {
        if (!msg) {
          return;
        }
        ego_route_progress_tracker_.observeRemainingDistance(
            msg->remaining_distance);
      });
  change_to_autonomous_client_ =
      this->create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
          "/api/operation_mode/change_to_autonomous");
  enable_autoware_control_client_ =
      this->create_client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>(
          "/api/operation_mode/enable_autoware_control");
  RCLCPP_INFO(get_logger(),
              "Autoware route feedback subscriptions created for Ego route "
              "progress");
  RCLCPP_INFO(get_logger(),
              "Scenario trajectory refresh publisher created for integrated "
              "planning startup");

  dm_exporter_ = std::make_unique<DynamicMapStateExporter>(
      this, scenic_dynamic_map_broker_url);

  RCLCPP_INFO(get_logger(),
              "ScenicInterpreter configured on sim/admin ports %d/%d",
              scenic_bridge_port_, scenic_bridge_admin_port_);
  RCLCPP_INFO(get_logger(),
              "TF broadcaster and localization publishers created");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ScenicInterpreter::on_activate(const rclcpp_lifecycle::State &) {
  // Start ZMQ server
  bridge_->start();
  admin_bridge_->start();

  // Activate localization publishers
  odometry_pub_->on_activate();
  pose_pub_->on_activate();
  twist_pub_->on_activate();
  canonical_v2x_objects_pub_->on_activate();

  // Create localization timer (20ms = 50Hz, same as AutowareUniverse)
  localization_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(20), [this]() { publishLocalization(); });

  // NOTE: No simulation_timer_ here!
  // Scenic is the time master. Time advances ONLY when Scenic sends
  // UpdateNPCStatesRequest, which triggers api_->updateFrame().
  // This follows the architecture_design.md specification.

  RCLCPP_INFO(get_logger(),
              "ScenicInterpreter activated, waiting for Scenic connection");
  RCLCPP_INFO(get_logger(), "Localization timer started (50Hz)");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ScenicInterpreter::on_deactivate(const rclcpp_lifecycle::State &) {
  // 1. Stop localization timer
  if (localization_timer_) {
    localization_timer_->cancel();
    localization_timer_.reset();
  }

  // 2. Deactivate publishers
  if (odometry_pub_) {
    odometry_pub_->on_deactivate();
  }
  if (pose_pub_) {
    pose_pub_->on_deactivate();
  }
  if (twist_pub_) {
    twist_pub_->on_deactivate();
  }
  if (canonical_v2x_objects_pub_) {
    canonical_v2x_objects_pub_->on_deactivate();
  }

  // 3. Stop ZMQ server
  if (bridge_) {
    bridge_->stop();
  }
  if (admin_bridge_) {
    admin_bridge_->stop();
  }

  // 4. Cleanup traffic_simulator::API and per-run state.
  try {
    resetSimulationSession();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "ScenicInterpreter deactivate reset failed: %s",
                 e.what());
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
        CallbackReturn::FAILURE;
  }

  RCLCPP_INFO(get_logger(), "ScenicInterpreter deactivated");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ScenicInterpreter::on_cleanup(const rclcpp_lifecycle::State &) {
  dm_exporter_.reset();
  bridge_.reset();
  admin_bridge_.reset();
  api_.reset();
  canonical_v2x_objects_pub_.reset();
  pending_simulation_events_.clear();
  emitted_simulation_event_keys_.clear();
  ego_route_progress_tracker_.reset();

  RCLCPP_INFO(get_logger(), "ScenicInterpreter cleaned up");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
ScenicInterpreter::on_shutdown(const rclcpp_lifecycle::State &) {
  try {
    resetSimulationSession();
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "ScenicInterpreter shutdown reset failed: %s",
                 e.what());
  }

  dm_exporter_.reset();

  if (bridge_) {
    bridge_->stop();
  }
  if (admin_bridge_) {
    admin_bridge_->stop();
  }

  RCLCPP_INFO(get_logger(), "ScenicInterpreter shutdown");
  return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::
      CallbackReturn::SUCCESS;
}

// ===== Request Handlers =====

scenic_api_schema::ScenicResponse ScenicInterpreter::handleRequest(
    const scenic_api_schema::ScenicRequest &request) {
  scenic_api_schema::ScenicResponse response;

  // NOTE: No mutex needed - Scenic is synchronous (REQ-REP pattern)
  // and there is no simulation_timer_ competing for API access.

  try {
    if (request.has_initialize()) {
      *response.mutable_initialize() = handleInitialize(request.initialize());
    } else if (request.has_spawn_ego()) {
      *response.mutable_spawn_ego() = handleSpawnEgo(request.spawn_ego());
    } else if (request.has_spawn_npc_vehicle()) {
      *response.mutable_spawn_npc_vehicle() =
          handleSpawnNPCVehicle(request.spawn_npc_vehicle());
    } else if (request.has_spawn_pedestrian()) {
      *response.mutable_spawn_pedestrian() =
          handleSpawnPedestrian(request.spawn_pedestrian());
    } else if (request.has_start_simulation()) {
      *response.mutable_start_simulation() =
          handleStartSimulation(request.start_simulation());
    } else if (request.has_update_npc_states()) {
      // Check and send Engage before processing update
      checkAndSendEngage();
      *response.mutable_update_npc_states() =
          handleUpdateNPCStates(request.update_npc_states());
    } else if (request.has_update_traffic_lights()) {
      *response.mutable_update_traffic_lights() =
          handleUpdateTrafficLights(request.update_traffic_lights());
    } else if (request.has_get_traffic_lights()) {
      *response.mutable_get_traffic_lights() =
          handleGetTrafficLights(request.get_traffic_lights());
    } else if (request.has_despawn_entity()) {
      *response.mutable_despawn_entity() =
          handleDespawnEntity(request.despawn_entity());
    } else if (request.has_terminate()) {
      auto *result = response.mutable_terminate()->mutable_result();
      result->set_success(false);
      result->set_description(
          "TerminateRequest must be sent to the admin endpoint");
    } else if (request.has_server_status()) {
      auto *result = response.mutable_server_status()->mutable_result();
      result->set_success(false);
      result->set_description(
          "ServerStatusRequest must be sent to the admin endpoint");
    } else {
      auto *result = response.mutable_server_status()->mutable_result();
      result->set_success(false);
      result->set_description("Unknown simulation request type");
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Exception in handleRequest: %s", e.what());
  }

  return response;
}

scenic_api_schema::ScenicResponse ScenicInterpreter::handleAdminRequest(
    const scenic_api_schema::ScenicRequest &request) {
  scenic_api_schema::ScenicResponse response;

  try {
    if (request.has_server_status()) {
      *response.mutable_server_status() =
          handleServerStatus(request.server_status());
    } else if (request.has_terminate()) {
      *response.mutable_terminate() = handleTerminate(request.terminate());
    } else {
      auto *result = response.mutable_server_status()->mutable_result();
      result->set_success(false);
      result->set_description("Only ServerStatusRequest and TerminateRequest "
                              "are supported on the admin endpoint");
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Exception in handleAdminRequest: %s", e.what());
  }

  return response;
}

scenic_api_schema::InitializeResponse ScenicInterpreter::handleInitialize(
    const scenic_api_schema::InitializeRequest &request) {
  scenic_api_schema::InitializeResponse response;
  response.set_api_schema_version(kScenicApiSchemaVersion);

  try {
    resetSimulationSession();

    // Store configuration for API creation
    step_time_ = request.step_time();
    map_path_ = request.map_path();

    // Create traffic_simulator::Configuration
    // Note: map_path should be the directory containing the .osm and .pcd files
    boost::filesystem::path map_dir(request.map_path());
    if (map_dir.extension() == ".osm") {
      map_dir = map_dir.parent_path();
    }
    traffic_simulator::Configuration config(map_dir.string(), "");

    // Create API (pass realtime_factor=1.0 and frame_rate based on step_time)
    double realtime_factor = 1.0;
    double frame_rate = 1.0 / step_time_; // Convert step_time to frame_rate
    api_ = std::make_unique<traffic_simulator::API>(
        shared_from_this(), config, realtime_factor, frame_rate);

    RCLCPP_INFO(get_logger(),
                "traffic_simulator::API initialized, step_time=%.3f, map=%s",
                request.step_time(), request.map_path().c_str());

    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to initialize: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::SpawnEgoResponse ScenicInterpreter::handleSpawnEgo(
    const scenic_api_schema::SpawnEgoRequest &request) {
  scenic_api_schema::SpawnEgoResponse response;

  // Duplicate check
  if (ego_spawned_) {
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(
        "Ego vehicle already spawned. Only one Ego is allowed.");
    return response;
  }

  try {
    // Convert Protobuf → ROS
    auto initial_pose = converter_.fromProto(request.initial_pose());
    ego_goal_pose_ = converter_.fromProto(request.goal_pose());
    auto params = converter_.fromProtoVehicle(request.parameters());

    // Spawn with Autoware behavior
    api_->spawn(request.parameters().name(), initial_pose, params,
                traffic_simulator::VehicleBehavior::autoware(),
                request.parameters().asset_key());

    ego_entity_name_ = request.parameters().name();
    ego_spawned_ = true;
    ego_route_progress_tracker_.reset();

    // IMPORTANT: Ensure Ego is stopped immediately after spawn.
    // Autoware's automatic_pose_initializer requires vehicle to be stopped.
    // We must set velocity to 0 and call updateFrame() to publish odometry
    // BEFORE Autoware starts its initialization sequence.
    auto &ego = api_->getEgoEntity(ego_entity_name_);
    ego.setLinearVelocity(0.0);

    // Call updateFrame multiple times to ensure TF and odometry are published
    for (int i = 0; i < 5; ++i) {
      if (!api_->updateFrame()) {
        RCLCPP_WARN(
            get_logger(),
            "updateFrame failed during Ego spawn initialization (attempt %d)",
            i + 1);
      }
    }
    RCLCPP_INFO(
        get_logger(),
        "Ego velocity set to 0 and initial frames published for localization");

    // Set initial speed if specified (after publishing stopped state)
    if (request.initial_speed() > 0.0) {
      ego.setLinearVelocity(request.initial_speed());
      RCLCPP_INFO(get_logger(), "Ego initial speed set: %.2f m/s",
                  request.initial_speed());
    }

    RCLCPP_INFO(get_logger(), "Ego spawned: name=%s, pose=(%.2f, %.2f)",
                ego_entity_name_.c_str(), initial_pose.position.x,
                initial_pose.position.y);

    response.set_entity_name(ego_entity_name_);
    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to spawn Ego: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::SpawnNPCVehicleResponse
ScenicInterpreter::handleSpawnNPCVehicle(
    const scenic_api_schema::SpawnNPCVehicleRequest &request) {
  scenic_api_schema::SpawnNPCVehicleResponse response;

  try {
    auto pose = converter_.fromProto(request.initial_pose());
    auto params = converter_.fromProtoVehicle(request.parameters());

    // Spawn with empty behavior (default NPC behavior)
    api_->spawn(request.parameters().name(), pose, params,
                "", // empty behavior = default NPC
                request.parameters().asset_key());

    // Set initial speed if specified
    if (request.initial_speed() > 0.0) {
      auto &entity = api_->getEntity(request.parameters().name());
      entity.requestSpeedChange(request.initial_speed(),
                                true); // continuous = true
      RCLCPP_DEBUG(get_logger(), "NPC vehicle initial speed set: %.2f m/s",
                   request.initial_speed());
    }

    RCLCPP_INFO(get_logger(), "NPC vehicle spawned: name=%s",
                request.parameters().name().c_str());

    response.set_entity_name(request.parameters().name());
    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to spawn NPC vehicle: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::SpawnPedestrianResponse
ScenicInterpreter::handleSpawnPedestrian(
    const scenic_api_schema::SpawnPedestrianRequest &request) {
  scenic_api_schema::SpawnPedestrianResponse response;

  try {
    auto pose = converter_.fromProto(request.initial_pose());
    auto params = converter_.fromProtoPedestrian(request.parameters());

    api_->spawn(request.parameters().name(), pose, params, "",
                request.parameters().asset_key());

    // Track this entity as a pedestrian
    pedestrian_names_.insert(request.parameters().name());

    // Set initial speed if specified
    if (request.initial_speed() > 0.0) {
      auto &entity = api_->getEntity(request.parameters().name());
      entity.requestSpeedChange(request.initial_speed(), true);
      entity.requestWalkStraight();
      RCLCPP_DEBUG(get_logger(), "Pedestrian initial speed set: %.2f m/s",
                   request.initial_speed());
    }

    RCLCPP_INFO(get_logger(), "Pedestrian spawned: name=%s",
                request.parameters().name().c_str());

    response.set_entity_name(request.parameters().name());
    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to spawn pedestrian: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::StartSimulationResponse
ScenicInterpreter::handleStartSimulation(
    const scenic_api_schema::StartSimulationRequest & /* request */) {
  scenic_api_schema::StartSimulationResponse response;

  if (!ego_spawned_) {
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(
        "Ego must be spawned before starting simulation");
    return response;
  }

  try {
    // IMPORTANT: Ensure Ego is stopped before localization initialization.
    // Autoware's /api/localization/initialize requires the vehicle to be
    // completely stopped. Without this, the service will fail with "The vehicle
    // is not stopped" error.
    auto &ego = api_->getEgoEntity(ego_entity_name_);
    ego.setLinearVelocity(0.0);
    RCLCPP_INFO(get_logger(),
                "Ego velocity set to 0 for localization initialization");

    // DIRTY HACK: Same as openscenario_interpreter::on_activate()
    // traffic_simulator needs at least one updateFrame() call to publish TF
    // required for Autoware's INITIALIZING → WAITING_FOR_ROUTE transition.
    if (!api_->updateFrame()) {
      RCLCPP_ERROR(get_logger(), "Pre-initialization updateFrame failed");
      response.mutable_result()->set_success(false);
      response.mutable_result()->set_description(
          "Pre-initialization updateFrame failed");
      return response;
    }
    RCLCPP_INFO(get_logger(),
                "Pre-initialization updateFrame completed (TF published)");

    // 1. Check sensor data availability before Autoware initialization
    // NOTE: We cannot block here because this runs inside ZMQ handler
    // and blocking would prevent ROS2 callbacks from being processed.
    // Just log a warning if LiDAR data hasn't been received yet.
    if (!lidar_data_received_) {
      int received = lidar_data_count_.load();
      RCLCPP_WARN(get_logger(),
                  "LiDAR data not fully received yet (%d/%d frames). "
                  "Initial pose alignment may fail on first attempt. "
                  "Autoware will retry automatically.",
                  received, REQUIRED_LIDAR_FRAMES);
    } else {
      RCLCPP_INFO(get_logger(), "LiDAR data confirmed (%d frames received)",
                  lidar_data_count_.load());
    }

    // 2. Set goal for Ego (send to Autoware)
    ego.requestAcquirePosition(ego_goal_pose_);

    RCLCPP_INFO(get_logger(), "Goal set for Ego: (%.2f, %.2f)",
                ego_goal_pose_.position.x, ego_goal_pose_.position.y);

    // 3. Start NPC logic
    api_->startNpcLogic();

    // 4. Record scenario start time (SSOT: get from API)
    scenario_start_time_ = api_->getCurrentTime();
    goal_reached_logged_ = false;
    near_miss_logged_ = false;
    collision_logged_ = false;
    driving_started_ = false;
    driving_start_time_ = -1.0;
    min_distance_to_npc_ = std::numeric_limits<double>::max();
    pending_simulation_events_.clear();
    emitted_simulation_event_keys_.clear();

    RCLCPP_INFO(get_logger(), "Simulation started. scenario_start_time=%.3f",
                scenario_start_time_);

    // 5. Engage will be sent when Autoware is ready
    //
    // NOTE: We do NOT call ego.engage() here anymore.
    // The engage command will be sent via checkAndSendEngage() when
    // Autoware transitions to the WaitingForEngage state.
    // This is polled during each UpdateNPCStates request.
    RCLCPP_INFO(get_logger(),
                "Waiting for Autoware to become ready for Engage...");

    // NOTE: Time advances ONLY when Scenic sends UpdateNPCStatesRequest.
    // Scenic is the time master as per architecture_design.md.
    run_active_ = true;
    maybePublishRefreshedScenarioSelectorTrajectory();

    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to start simulation: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::UpdateNPCStatesResponse
ScenicInterpreter::handleUpdateNPCStates(
    const scenic_api_schema::UpdateNPCStatesRequest &request) {
  scenic_api_schema::UpdateNPCStatesResponse response;
  const bool dynamic_map_export_enabled =
      dm_exporter_ && dm_exporter_->is_enabled();
  std::vector<EntityStateSnapshot> canonical_entity_states;
  std::vector<TrafficLightStateSnapshot> canonical_traffic_light_states;

  // 1. Execute each action
  for (const auto &action : request.actions()) {
    // Deny dynamic control of Ego
    if (action.entity_name() == ego_entity_name_) {
      response.mutable_result()->set_success(false);
      response.mutable_result()->set_description(
          "Cannot control Ego dynamically. Ego is controlled by Autoware.");
      return response;
    }

    try {
      executeNPCAction(action);
    } catch (const std::exception &e) {
      enqueueSimulationEvent(scenic_api_schema::SIM_EVENT_INTERNAL_ERROR, 0.0,
                             "", action.entity_name(), 0.0, e.what());
      flushSimulationEvents(response);
      response.mutable_result()->set_success(false);
      response.mutable_result()->set_description(e.what());
      return response;
    }
  }

  // 2. Frame update (time advance, /clock publish, AWSIM sync)
  // IMPORTANT: This is where time progresses! Scenic is the time master.
  // Time advances ONLY when Scenic sends UpdateNPCStatesRequest.
  if (!api_->updateFrame()) {
    enqueueSimulationEvent(scenic_api_schema::SIM_EVENT_INTERNAL_ERROR, 0.0, "",
                           "", 0.0, "updateFrame failed");
    flushSimulationEvents(response);
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description("updateFrame failed");
    // T3: Signal simulation is no longer running (§17.2)
    response.set_is_running(false);
    return response;
  }

  // 2.5. Check and log termination conditions (for scenario_test_runner.py)
  checkAndLogTerminationConditions();
  flushSimulationEvents(response);

  // 3. Get time (SSOT: traffic_simulator::API is the sole time manager)
  double current_time = api_->getCurrentTime();
  double scenario_time = current_time - scenario_start_time_;
  const auto entity_names = api_->getEntityNames();

  canonical_entity_states.reserve(entity_names.size());
  if (dynamic_map_export_enabled) {
    canonical_traffic_light_states.reserve(tracked_traffic_light_ids_.size());
  }

  // 4. Collect entity states
  for (const auto &name : entity_names) {
    auto &entity = api_->getEntity(name);

    scenic_api_schema::EntityType type;
    if (name == ego_entity_name_) {
      type = scenic_api_schema::ENTITY_TYPE_EGO;
    } else if (pedestrian_names_.count(name) > 0) {
      // T2: Correctly identify pedestrian entities (§5.1)
      type = scenic_api_schema::ENTITY_TYPE_PEDESTRIAN;
    } else {
      type = scenic_api_schema::ENTITY_TYPE_VEHICLE;
    }

    geometry_msgs::msg::Twist twist;
    twist.linear.x = entity.getCurrentTwist().linear.x;
    twist.linear.y = entity.getCurrentTwist().linear.y;
    twist.linear.z = entity.getCurrentTwist().linear.z;
    // Angular velocity: for ground vehicles, only yaw rate (z) should be
    // non-zero x and y should be 0.0 (no roll/pitch rate for normal driving)
    twist.angular.x =
        0.0; // Fixed: was entity.getCurrentTwist().angular.x (abnormal value)
    twist.angular.y =
        0.0; // Fixed: was entity.getCurrentTwist().angular.y (abnormal value)

    // FIX: vehicle_model_ptr_->getWz() can return abnormal values (e.g.,
    // -573.92 rad/s) When vehicle is stopped, angular.z should also be 0.0
    const double linear_velocity = twist.linear.x;
    constexpr double min_velocity_threshold = 0.01; // 0.01 m/s (~0.036 km/h)

    if (std::abs(linear_velocity) < min_velocity_threshold) {
      twist.angular.z = 0.0; // Stopped: no yaw rate
    } else {
      twist.angular.z =
          entity.getCurrentTwist().angular.z; // Moving: use actual yaw rate
    }

    std::string autoware_state = "";
    if (name == ego_entity_name_) {
      // Cache ego pose and twist for localization publishing
      // T6: Protect shared state with mutex (§17.2)
      {
        std::lock_guard<std::mutex> lock(ego_state_mutex_);
        current_ego_pose_ = entity.getMapPose();
        current_ego_twist_ = twist;
      }
      // Note: Autoware state requires specific method - using getCurrentAction
      // as alternative
      const auto &ego = api_->getEgoEntity(name);
      autoware_state = ego.getCurrentAction();
      // T1: Normalize autoware_state to uppercase (§5.2)
      std::transform(autoware_state.begin(), autoware_state.end(),
                     autoware_state.begin(), ::toupper);
    }

    geometry_msgs::msg::Vector3 acceleration;
    const auto &current_acceleration = entity.getCurrentAccel();
    acceleration.x = current_acceleration.linear.x;
    acceleration.y = current_acceleration.linear.y;
    acceleration.z = current_acceleration.linear.z;

    const auto &bounding_box = entity.getBoundingBox();
    const double bounding_box_length = bounding_box.dimensions.x;
    const double bounding_box_width = bounding_box.dimensions.y;
    const double bounding_box_height = bounding_box.dimensions.z;

    const auto canonicalized_lanelet_pose =
        entity.getCanonicalizedLaneletPose();
    const bool on_lane = canonicalized_lanelet_pose.has_value();
    const int64_t lanelet_id =
        on_lane
            ? static_cast<int64_t>(canonicalized_lanelet_pose->getLaneletId())
            : 0;
    const double api_route_progress =
        on_lane ? computeRouteProgress(entity, type) : kUnknownRouteProgress;
    const double route_progress =
        name == ego_entity_name_
            ? mergeRouteProgress(ego_route_progress_tracker_.currentProgress(),
                                 api_route_progress)
            : api_route_progress;

    auto *state = response.add_entity_states();
    *state = converter_.toProtoEntityState(
        name, type, entity.getMapPose(), twist, autoware_state, acceleration,
        bounding_box_length, bounding_box_width, bounding_box_height,
        lanelet_id, on_lane, route_progress);

    EntityStateSnapshot snapshot;
    snapshot.entity_id = name;
    if (name == ego_entity_name_) {
      snapshot.entity_role = "ego";
    } else if (pedestrian_names_.count(name) > 0) {
      snapshot.entity_role = "pedestrian";
    } else {
      snapshot.entity_role = "npc";
    }
    snapshot.lanelet_id = on_lane ? lanelet_id : -1;
    snapshot.has_lanelet_id = on_lane;
    snapshot.on_lane = on_lane;
    snapshot.route_progress = route_progress;
    snapshot.pose = toDynamicMapPose(entity.getMapPose());
    snapshot.twist = toDynamicMapTwist(twist);
    snapshot.acceleration = toDynamicMapAcceleration(acceleration);
    snapshot.bounding_box = toDynamicMapBoundingBox(
        bounding_box_length, bounding_box_width, bounding_box_height);
    canonical_entity_states.push_back(std::move(snapshot));
  }

  // 5. Set response
  response.set_simulation_time(current_time);
  response.set_scenario_time(scenario_time);
  response.set_is_running(true);
  response.mutable_result()->set_success(true);

  // T14: Populate traffic light states for tracked lanelet IDs (§17.2)
  if (!tracked_traffic_light_ids_.empty()) {
    try {
      auto traffic_lights = api_->getConventionalTrafficLights();
      const auto hdmap_utils = api_->getHdmapUtils();
      if (traffic_lights) {
        for (const auto lanelet_id : tracked_traffic_light_ids_) {
          auto state_str =
              traffic_lights->getTrafficLightsComposedState(lanelet_id);
          const auto proto_state =
              converter_.toProtoTrafficLight(lanelet_id, state_str);
          auto *tl_state = response.add_traffic_light_states();
          *tl_state = proto_state;

          if (dynamic_map_export_enabled) {
            const auto metadata =
                hdmap_utils ? resolveDynamicMapTrafficLightMetadata(
                                  *hdmap_utils, lanelet_id)
                            : DynamicMapTrafficLightMetadata{lanelet_id, {}};
            TrafficLightStateSnapshot snapshot;
            snapshot.signal_id = std::to_string(metadata.way_id);
            snapshot.way_id = metadata.way_id;
            snapshot.relation_ids = metadata.relation_ids;
            snapshot.color = trafficLightColorString(proto_state);
            snapshot.state_string = proto_state.state_string();
            snapshot.last_seen_sim_time = current_time;
            canonical_traffic_light_states.push_back(std::move(snapshot));
          }
        }
      }
    } catch (const std::exception &e) {
      RCLCPP_DEBUG(get_logger(), "Failed to get traffic light states: %s",
                   e.what());
    }
  }

  RCLCPP_DEBUG(get_logger(),
               "UpdateNPCStates: sim_time=%.3f, scenario_time=%.3f",
               current_time, scenario_time);

  publishCanonicalV2xObjects(canonical_entity_states, current_time);

  if (dynamic_map_export_enabled) {
    dm_exporter_->onNpcStatesUpdated(
        canonical_entity_states, canonical_traffic_light_states, current_time);
  }

  return response;
}

void ScenicInterpreter::publishCanonicalV2xObjects(
    const std::vector<EntityStateSnapshot> &entity_states,
    const double simulation_time) {
  if (!canonical_v2x_objects_pub_ ||
      !canonical_v2x_objects_pub_->is_activated()) {
    return;
  }

  autoware_perception_msgs::msg::PredictedObjects objects_msg;
  objects_msg.header.stamp = toBuiltinTime(simulation_time);
  objects_msg.header.frame_id = kMapFrameId;

  for (const auto &entity_state : entity_states) {
    const auto object = toPredictedObject(entity_state);
    if (!object.has_value()) {
      continue;
    }
    objects_msg.objects.push_back(*object);
  }

  canonical_v2x_objects_pub_->publish(objects_msg);
}

void ScenicInterpreter::executeNPCAction(
    const scenic_api_schema::NPCAction &action) {
  auto &entity = api_->getEntity(action.entity_name());

  if (action.has_set_pose()) {
    auto pose = converter_.fromProto(action.set_pose().pose());
    entity.setMapPose(pose);

  } else if (action.has_set_velocity()) {
    double velocity = action.set_velocity().linear_velocity();
    entity.requestSpeedChange(velocity, true); // continuous = true
    // For pedestrians only: request walk straight to maintain heading direction
    // This ensures pedestrians walk in their facing direction, not along lanes
    if (pedestrian_names_.count(action.entity_name()) > 0) {
      entity.requestWalkStraight();
    }

  } else if (action.has_set_acceleration()) {
    double accel = action.set_acceleration().linear_acceleration();
    entity.requestSpeedChange(
        entity.getCurrentTwist().linear.x + accel * step_time_, true);

  } else if (action.has_follow_lane()) {
    double target_speed = action.follow_lane().target_speed();
    entity.requestSpeedChange(target_speed, true);

    if (action.follow_lane().lanelet_ids_size() > 0) {
      // T7: Convert lanelet IDs to map poses and assign route (§17.2)
      std::vector<geometry_msgs::msg::Pose> route_poses;
      for (int i = 0; i < action.follow_lane().lanelet_ids_size(); ++i) {
        traffic_simulator::LaneletPose lp;
        lp.lanelet_id = action.follow_lane().lanelet_ids(i);
        lp.s = 0.0;
        lp.offset = 0.0;
        auto pose_stamped =
            traffic_simulator::lanelet_wrapper::pose::toMapPose(lp);
        route_poses.push_back(pose_stamped.pose);
      }
      try {
        entity.requestAssignRoute(route_poses,
                                  traffic_simulator::RouteOption{});
        RCLCPP_DEBUG(get_logger(),
                     "FollowLane: assigned route with %zu waypoints for %s",
                     route_poses.size(), action.entity_name().c_str());
      } catch (const std::exception &e) {
        RCLCPP_WARN(get_logger(), "requestAssignRoute failed for %s: %s",
                    action.entity_name().c_str(), e.what());
      }
    }

  } else if (action.has_follow_trajectory()) {
    auto waypoints = converter_.fromProtoTrajectory(action.follow_trajectory());
    // Simplified trajectory following
    if (!waypoints.empty()) {
      // For pedestrians, use setMapPose to allow off-lane movement (e.g.,
      // crossing streets) requestAcquirePosition throws "Goal should be on
      // lane" error for off-lane targets
      if (pedestrian_names_.count(action.entity_name()) > 0) {
        const auto &target = waypoints.back();

        // Get current position
        auto current_pose = entity.getMapPose();
        double current_x = current_pose.position.x;
        double current_y = current_pose.position.y;
        double target_x = target.position.x;
        double target_y = target.position.y;

        // Calculate heading towards target
        double dx = target_x - current_x;
        double dy = target_y - current_y;
        double target_heading = std::atan2(dy, dx);

        // Calculate distance
        double distance = std::sqrt(dx * dx + dy * dy);

        // Get current speed (from entity's twist)
        double speed =
            std::max(1.4, entity.getCurrentTwist()
                              .linear.x); // Default: 1.4 m/s walking speed
        double move_distance = speed * step_time_;

        if (distance > 0.01) { // Not yet at target
          double ratio = std::min(move_distance / distance, 1.0);
          double new_x = current_x + dx * ratio;
          double new_y = current_y + dy * ratio;

          geometry_msgs::msg::Pose new_pose;
          new_pose.position.x = new_x;
          new_pose.position.y = new_y;
          new_pose.position.z = current_pose.position.z;

          tf2::Quaternion q;
          q.setRPY(0.0, 0.0, target_heading);
          new_pose.orientation.x = q.x();
          new_pose.orientation.y = q.y();
          new_pose.orientation.z = q.z();
          new_pose.orientation.w = q.w();

          entity.setMapPose(new_pose);
          RCLCPP_DEBUG(get_logger(),
                       "Pedestrian follow_trajectory: %s moved to (%.2f, "
                       "%.2f), target=(%.2f, %.2f)",
                       action.entity_name().c_str(), new_x, new_y, target_x,
                       target_y);
        }
      } else {
        // T8: Intermediate WP tracking for vehicles (§17.2)
        // Track which waypoint each entity is targeting
        auto &wp_idx = trajectory_waypoint_index_[action.entity_name()];
        if (wp_idx >= waypoints.size()) {
          wp_idx = waypoints.size() - 1; // Clamp to last
        }
        // Advance to next waypoint if close enough to current target
        double dist_to_current =
            calculateDistance(entity.getMapPose(), waypoints[wp_idx]);
        if (dist_to_current < 2.0 && wp_idx < waypoints.size() - 1) {
          wp_idx++;
          RCLCPP_DEBUG(
              get_logger(), "FollowTrajectory: %s advanced to waypoint %zu/%zu",
              action.entity_name().c_str(), wp_idx + 1, waypoints.size());
        }
        // T16: Safely handle off-lane targets (§16.4 #17)
        try {
          entity.requestAcquirePosition(waypoints[wp_idx]);
        } catch (const std::exception &e) {
          RCLCPP_WARN(
              get_logger(),
              "requestAcquirePosition failed (target may be off-lane): %s. "
              "Falling back to setMapPose.",
              e.what());
          entity.setMapPose(waypoints[wp_idx]);
        }
      }
    }

  } else if (action.has_lane_change()) {
    // Check which oneof field is set using target_case()
    if (action.lane_change().target_case() ==
        scenic_api_schema::RequestLaneChangeAction::kLaneletId) {
      entity.requestLaneChange(action.lane_change().lanelet_id());
    } else if (action.lane_change().target_case() ==
               scenic_api_schema::RequestLaneChangeAction::kDirection) {
      auto direction = action.lane_change().direction() == "left"
                           ? traffic_simulator::lane_change::Direction::LEFT
                           : traffic_simulator::lane_change::Direction::RIGHT;
      entity.requestLaneChange(direction);
    }

  } else if (action.has_drive_to_position()) {
    // Vehicle off-lane movement: drive directly to specified coordinates
    // This enables vehicles to cross lanes, drive off-road, etc.
    const auto &drive_action = action.drive_to_position();
    double target_x = drive_action.target_position().x();
    double target_y = drive_action.target_position().y();
    double target_z = drive_action.target_position().z();
    double speed = drive_action.speed();
    double heading = drive_action.heading();

    // Get current position
    auto current_pose = entity.getMapPose();
    double current_x = current_pose.position.x;
    double current_y = current_pose.position.y;

    // Calculate distance to target
    double dx = target_x - current_x;
    double dy = target_y - current_y;
    double distance = std::sqrt(dx * dx + dy * dy);

    // Calculate movement for this time step
    double move_distance = speed * step_time_;

    if (distance > 0.01) { // Not yet at target
      // Calculate new position (move towards target)
      double ratio = std::min(move_distance / distance, 1.0);
      double new_x = current_x + dx * ratio;
      double new_y = current_y + dy * ratio;

      // Create new pose with calculated heading
      geometry_msgs::msg::Pose new_pose;
      new_pose.position.x = new_x;
      new_pose.position.y = new_y;
      new_pose.position.z = target_z;

      // Convert heading to quaternion
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, heading);
      new_pose.orientation.x = q.x();
      new_pose.orientation.y = q.y();
      new_pose.orientation.z = q.z();
      new_pose.orientation.w = q.w();

      entity.setMapPose(new_pose);
      RCLCPP_DEBUG(get_logger(),
                   "DriveToPosition: entity=%s moved to (%.2f, %.2f), "
                   "target=(%.2f, %.2f), dist=%.2f",
                   action.entity_name().c_str(), new_x, new_y, target_x,
                   target_y, distance);
    }

  } else if (action.has_drive_straight()) {
    // Vehicle off-lane movement: drive in current facing direction
    const auto &drive_action = action.drive_straight();
    double speed = drive_action.speed();

    // Get current pose and extract heading
    auto current_pose = entity.getMapPose();
    tf2::Quaternion q(current_pose.orientation.x, current_pose.orientation.y,
                      current_pose.orientation.z, current_pose.orientation.w);
    tf2::Matrix3x3 m(q);
    double roll, pitch, yaw;
    m.getRPY(roll, pitch, yaw);

    // Calculate movement in facing direction
    double move_distance = speed * step_time_;
    double new_x = current_pose.position.x + move_distance * std::cos(yaw);
    double new_y = current_pose.position.y + move_distance * std::sin(yaw);

    // Create new pose
    geometry_msgs::msg::Pose new_pose = current_pose;
    new_pose.position.x = new_x;
    new_pose.position.y = new_y;

    entity.setMapPose(new_pose);
    RCLCPP_DEBUG(get_logger(),
                 "DriveStraight: entity=%s moved to (%.2f, %.2f), speed=%.2f, "
                 "heading=%.2f",
                 action.entity_name().c_str(), new_x, new_y, speed, yaw);
  }
}

scenic_api_schema::UpdateTrafficLightsResponse
ScenicInterpreter::handleUpdateTrafficLights(
    const scenic_api_schema::UpdateTrafficLightsRequest &request) {
  scenic_api_schema::UpdateTrafficLightsResponse response;

  try {
    auto traffic_lights = api_->getConventionalTrafficLights();

    for (const auto &state : request.traffic_light_states()) {
      std::string state_string = converter_.trafficLightStateToString(state);
      traffic_lights->setTrafficLightsState(state.lanelet_id(), state_string);
      // T14: Track this lanelet ID for returning state in
      // UpdateNPCStatesResponse (§17.2)
      tracked_traffic_light_ids_.insert(state.lanelet_id());

      RCLCPP_DEBUG(get_logger(), "Traffic light %ld set to: %s",
                   state.lanelet_id(), state_string.c_str());
    }

    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to update traffic lights: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::GetTrafficLightsResponse
ScenicInterpreter::handleGetTrafficLights(
    const scenic_api_schema::GetTrafficLightsRequest &request) {
  scenic_api_schema::GetTrafficLightsResponse response;

  try {
    auto traffic_lights = api_->getConventionalTrafficLights();

    for (const auto lanelet_id : request.lanelet_ids()) {
      // T14: Return actual traffic light state (§17.2)
      auto state_str =
          traffic_lights->getTrafficLightsComposedState(lanelet_id);
      auto *state = response.add_traffic_light_states();
      *state = converter_.toProtoTrafficLight(lanelet_id, state_str);
    }

    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Failed to get traffic lights: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::DespawnEntityResponse ScenicInterpreter::handleDespawnEntity(
    const scenic_api_schema::DespawnEntityRequest &request) {
  auto response = handleDespawnEntityRequest(
      request,
      DespawnEntityLogicContext{
          .api_initialized = static_cast<bool>(api_),
          .ego_entity_name = &ego_entity_name_,
          .pedestrian_names = &pedestrian_names_,
          .trajectory_waypoint_index = &trajectory_waypoint_index_,
          .get_entity_names = [this]() { return api_->getEntityNames(); },
          .despawn =
              [this](const std::string &entity_name) {
                return api_->despawn(entity_name);
              },
      });

  if (response.result().success() && response.entity_existed()) {
    RCLCPP_INFO(get_logger(), "Entity despawned: name=%s, reason=%s",
                request.entity_name().c_str(), request.reason().c_str());
  } else if (!response.result().success() && static_cast<bool>(api_)) {
    RCLCPP_ERROR(get_logger(), "Failed to despawn entity %s: %s",
                 request.entity_name().c_str(),
                 response.result().description().c_str());
  }

  return response;
}

scenic_api_schema::TerminateResponse ScenicInterpreter::handleTerminate(
    const scenic_api_schema::TerminateRequest &request) {
  scenic_api_schema::TerminateResponse response;

  RCLCPP_INFO(get_logger(), "Terminating simulation. Reason: %s",
              request.reason().c_str());

  try {
    resetSimulationSession();
    response.mutable_result()->set_success(true);

  } catch (const std::exception &e) {
    RCLCPP_ERROR(get_logger(), "Error during termination: %s", e.what());
    response.mutable_result()->set_success(false);
    response.mutable_result()->set_description(e.what());
  }

  return response;
}

scenic_api_schema::ServerStatusResponse ScenicInterpreter::handleServerStatus(
    const scenic_api_schema::ServerStatusRequest & /* request */) const {
  scenic_api_schema::ServerStatusResponse response;
  response.mutable_result()->set_success(true);
  response.set_bridge_ready(bridge_ && bridge_->isRunning() && admin_bridge_ &&
                            admin_bridge_->isRunning());
  response.set_api_initialized(static_cast<bool>(api_));
  response.set_run_active(run_active_);
  response.set_api_schema_version(kScenicApiSchemaVersion);
  return response;
}

void ScenicInterpreter::maybePublishRefreshedScenarioSelectorTrajectory() {
  if (!run_active_ || !refreshed_scenario_selector_trajectory_pub_) {
    return;
  }

  if (!latest_planning_scenario_.has_value() ||
      !isLaneDrivingScenario(*latest_planning_scenario_)) {
    return;
  }

  if (!latest_lane_driving_trajectory_.has_value()) {
    return;
  }

  const auto original_stamp =
      rclcpp::Time(latest_lane_driving_trajectory_->header.stamp);
  if (last_refreshed_lane_driving_trajectory_stamp_.has_value() &&
      original_stamp == *last_refreshed_lane_driving_trajectory_stamp_) {
    return;
  }

  const auto refresh_time = this->now();
  const double age_seconds = (refresh_time - original_stamp).seconds();

  auto refreshed_trajectory = *latest_lane_driving_trajectory_;
  refreshed_trajectory.header.stamp = refresh_time;
  refreshed_scenario_selector_trajectory_pub_->publish(refreshed_trajectory);
  last_refreshed_lane_driving_trajectory_stamp_ = original_stamp;

  RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Republishing lane-driving trajectory for scenario selector with a "
      "fresh stamp (original age=%.2fs)",
      age_seconds);
}

void ScenicInterpreter::checkAndSendEngage() {
  // Only check after simulation has started and Ego is spawned
  if (!ego_spawned_ || scenario_start_time_ < 0.0) {
    return;
  }

  // Skip if already engaged
  if (engage_sent_) {
    return;
  }

  try {
    auto &ego = api_->getEgoEntity(ego_entity_name_);
    EngageTransitionState state;
    state.engage_sent = engage_sent_;
    state.ego_is_engaged = ego.isEngaged();
    state.ego_is_engageable = ego.isEngageable();
    state.route_state = latest_route_state_;
    if (latest_operation_mode_state_) {
      state.operation_mode = latest_operation_mode_state_->mode;
      state.autoware_control_enabled =
          latest_operation_mode_state_->is_autoware_control_enabled;
    }

    switch (decideEngageTransitionAction(state)) {
    case EngageTransitionAction::kMarkEngaged:
      engage_sent_ = true;
      RCLCPP_INFO(get_logger(),
                  "Autoware already entered DRIVING. Marking engage as sent.");
      return;
    case EngageTransitionAction::kSendLegacyEngage:
      RCLCPP_INFO(get_logger(),
                  "Autoware is engageable. Sending Engage command...");
      ego.engage();
      engage_sent_ = true;
      RCLCPP_INFO(get_logger(), "Engage command sent successfully!");
      return;
    case EngageTransitionAction::kRequestChangeToAutonomous:
      requestChangeToAutonomous();
      break;
    case EngageTransitionAction::kRequestEnableAutowareControl:
      requestEnableAutowareControl();
      break;
    case EngageTransitionAction::kNone:
      break;
    }

    // Log status periodically to help debug
    static int check_count = 0;
    if (++check_count % 50 == 0) { // Log every ~1 second at 50Hz update rate
      const auto route_state_name =
          latest_route_state_ ? adapiRouteStateName(*latest_route_state_)
                              : "UNKNOWN";
      const auto operation_mode_name =
          latest_operation_mode_state_
              ? operationModeName(latest_operation_mode_state_->mode)
              : "UNKNOWN";
      const auto autoware_control_enabled =
          latest_operation_mode_state_
              ? (latest_operation_mode_state_->is_autoware_control_enabled
                     ? "true"
                     : "false")
              : "unknown";
      RCLCPP_INFO(get_logger(),
                  "Waiting for Autoware drive readiness... "
                  "(engageable=%s, engaged=%s, route=%s, operation_mode=%s, "
                  "autoware_control=%s)",
                  state.ego_is_engageable ? "true" : "false",
                  state.ego_is_engaged ? "true" : "false", route_state_name,
                  operation_mode_name, autoware_control_enabled);
    }
  } catch (const std::exception &e) {
    RCLCPP_DEBUG(get_logger(), "checkAndSendEngage: %s", e.what());
  }
}

bool ScenicInterpreter::shouldRetryOperationModeRequest(
    const std::optional<rclcpp::Time> &last_request_time) const {
  if (!last_request_time.has_value()) {
    return true;
  }

  return (this->now() - last_request_time.value()).seconds() >=
         OPERATION_MODE_REQUEST_RETRY_INTERVAL;
}

void ScenicInterpreter::requestChangeToAutonomous() {
  if (!change_to_autonomous_client_) {
    return;
  }

  if (!shouldRetryOperationModeRequest(
          last_change_to_autonomous_request_time_)) {
    return;
  }

  if (!change_to_autonomous_client_->service_is_ready()) {
    RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "/api/operation_mode/change_to_autonomous is not ready yet");
    return;
  }

  last_change_to_autonomous_request_time_ = this->now();
  auto request = std::make_shared<
      autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>();
  change_to_autonomous_client_->async_send_request(
      request,
      [this](rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::
                 SharedFuture future) {
        try {
          const auto response = future.get();
          if (response->status.success) {
            RCLCPP_INFO(get_logger(),
                        "Requested Autoware operation mode change to "
                        "AUTONOMOUS");
          } else {
            RCLCPP_WARN(get_logger(),
                        "Autonomous mode request was rejected: code=%u, "
                        "message=%s",
                        response->status.code,
                        response->status.message.c_str());
          }
        } catch (const std::exception &e) {
          RCLCPP_WARN(get_logger(),
                      "Autonomous mode request failed asynchronously: %s",
                      e.what());
        }
      });
}

void ScenicInterpreter::requestEnableAutowareControl() {
  if (!enable_autoware_control_client_) {
    return;
  }

  if (!shouldRetryOperationModeRequest(
          last_enable_autoware_control_request_time_)) {
    return;
  }

  if (!enable_autoware_control_client_->service_is_ready()) {
    RCLCPP_DEBUG_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "/api/operation_mode/enable_autoware_control is not ready yet");
    return;
  }

  last_enable_autoware_control_request_time_ = this->now();
  auto request = std::make_shared<
      autoware_adapi_v1_msgs::srv::ChangeOperationMode::Request>();
  enable_autoware_control_client_->async_send_request(
      request,
      [this](rclcpp::Client<autoware_adapi_v1_msgs::srv::ChangeOperationMode>::
                 SharedFuture future) {
        try {
          const auto response = future.get();
          if (response->status.success) {
            RCLCPP_INFO(get_logger(), "Requested Autoware control enablement");
          } else {
            RCLCPP_WARN(get_logger(),
                        "Autoware control enable request was rejected: "
                        "code=%u, message=%s",
                        response->status.code,
                        response->status.message.c_str());
          }
        } catch (const std::exception &e) {
          RCLCPP_WARN(get_logger(),
                      "Autoware control enable request failed "
                      "asynchronously: %s",
                      e.what());
        }
      });
}

bool ScenicInterpreter::waitForSensorData(int timeout_seconds) {
  // Wait for LiDAR data to be accumulated in NDT scan matcher's buffer.
  // This ensures that Autoware's localization initialization will succeed.
  //
  // NOTE: We cannot use spin_some() here because this node is already
  // being managed by an executor. The LiDAR subscription callbacks are
  // processed by the main executor automatically.

  auto start_time = std::chrono::steady_clock::now();
  auto timeout = std::chrono::seconds(timeout_seconds);

  RCLCPP_INFO(get_logger(), "Waiting for %d LiDAR frames (timeout: %ds)...",
              REQUIRED_LIDAR_FRAMES, timeout_seconds);

  int last_logged_sec = -1;

  while (!lidar_data_received_) {
    // Check timeout
    auto elapsed = std::chrono::steady_clock::now() - start_time;
    if (elapsed > timeout) {
      RCLCPP_ERROR(get_logger(),
                   "Timeout waiting for LiDAR data. Received %d/%d frames",
                   lidar_data_count_.load(), REQUIRED_LIDAR_FRAMES);
      return false;
    }

    // Publish localization data while waiting
    // This helps Autoware's TF tree stay up to date
    publishLocalization();

    // Sleep to allow callbacks to be processed by main executor
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    // Log progress every 5 seconds
    auto elapsed_sec =
        std::chrono::duration_cast<std::chrono::seconds>(elapsed).count();
    if (elapsed_sec > 0 && elapsed_sec % 5 == 0 &&
        elapsed_sec != last_logged_sec) {
      RCLCPP_INFO(
          get_logger(),
          "Still waiting... received %d/%d LiDAR frames (elapsed: %lds)",
          lidar_data_count_.load(), REQUIRED_LIDAR_FRAMES, elapsed_sec);
      last_logged_sec = elapsed_sec;
    }
  }

  RCLCPP_INFO(get_logger(),
              "LiDAR data received! Proceeding with initialization.");
  return true;
}

} // namespace scenic_interpreter

// Note: publishLocalization implementation is below the namespace for clarity
namespace scenic_interpreter {

void ScenicInterpreter::publishLocalization() {
  // Only publish if ego is spawned
  if (!ego_spawned_) {
    return;
  }

  // T6: Protect shared state reads with mutex (§17.2)
  geometry_msgs::msg::Pose ego_pose_copy;
  geometry_msgs::msg::Twist ego_twist_copy;
  {
    std::lock_guard<std::mutex> lock(ego_state_mutex_);
    ego_pose_copy = current_ego_pose_;
    ego_twist_copy = current_ego_twist_;
  }

  auto now = this->get_clock()->now();

  // 1. Publish TF: map -> base_link
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = now;
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = ego_pose_copy.position.x;
  transform.transform.translation.y = ego_pose_copy.position.y;
  transform.transform.translation.z = ego_pose_copy.position.z;
  transform.transform.rotation = ego_pose_copy.orientation;
  tf_broadcaster_->sendTransform(transform);

  // 2. Publish Odometry: /localization/kinematic_state
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = now;
  odom.header.frame_id = "map";
  odom.child_frame_id = "base_link";
  odom.pose.pose = ego_pose_copy;
  odom.twist.twist = ego_twist_copy;
  odometry_pub_->publish(odom);

  // 3. Publish PoseWithCovarianceStamped:
  // /localization/pose_estimator/pose_with_covariance
  geometry_msgs::msg::PoseWithCovarianceStamped pose_msg;
  pose_msg.header.stamp = now;
  pose_msg.header.frame_id = "map";
  pose_msg.pose.pose = ego_pose_copy;
  // Set covariance (same as AutowareUniverse)
  pose_msg.pose.covariance[0] = 0.0225;    // X
  pose_msg.pose.covariance[7] = 0.0225;    // Y
  pose_msg.pose.covariance[14] = 0.0225;   // Z
  pose_msg.pose.covariance[21] = 0.000625; // Roll
  pose_msg.pose.covariance[28] = 0.000625; // Pitch
  pose_msg.pose.covariance[35] = 0.000625; // Yaw
  pose_pub_->publish(pose_msg);

  // 4. Publish TwistWithCovarianceStamped:
  // /sensing/vehicle_velocity_converter/twist_with_covariance This is required
  // for pose_initializer's stop check module
  geometry_msgs::msg::TwistWithCovarianceStamped twist_msg;
  twist_msg.header.stamp = now;
  twist_msg.header.frame_id = "base_link";
  twist_msg.twist.twist = ego_twist_copy;
  // Set covariance for twist
  twist_msg.twist.covariance[0] = 0.01;  // Linear X
  twist_msg.twist.covariance[7] = 0.01;  // Linear Y
  twist_msg.twist.covariance[14] = 0.01; // Linear Z
  twist_msg.twist.covariance[21] = 0.01; // Angular X
  twist_msg.twist.covariance[28] = 0.01; // Angular Y
  twist_msg.twist.covariance[35] = 0.01; // Angular Z
  twist_pub_->publish(twist_msg);
}

// ===== Termination Condition Monitoring =====

double ScenicInterpreter::calculateDistance(
    const geometry_msgs::msg::Pose &pose1,
    const geometry_msgs::msg::Pose &pose2) const {
  double dx = pose1.position.x - pose2.position.x;
  double dy = pose1.position.y - pose2.position.y;
  return std::sqrt(dx * dx + dy * dy);
}

double
ScenicInterpreter::calculateSurfaceDistance(double center_distance,
                                            double entity1_half_size,
                                            double entity2_half_size) const {
  // Surface-to-surface distance = center distance - both half sizes
  // Negative value means bounding boxes are overlapping
  return center_distance - entity1_half_size - entity2_half_size;
}

void ScenicInterpreter::enqueueSimulationEvent(
    scenic_api_schema::SimulationEventType type, double simulation_time,
    const std::string &primary_entity, const std::string &secondary_entity,
    double distance, const std::string &description, int64_t lanelet_id) {
  std::ostringstream key;
  key << static_cast<int>(type) << "|" << std::round(simulation_time * 1000.0)
      << "|" << primary_entity << "|" << secondary_entity << "|"
      << std::round(distance * 1000.0) << "|" << lanelet_id << "|"
      << description;
  if (!emitted_simulation_event_keys_.insert(key.str()).second) {
    return;
  }

  scenic_api_schema::SimulationEvent event;
  event.set_type(type);
  event.set_simulation_time(simulation_time);
  event.set_primary_entity(primary_entity);
  event.set_secondary_entity(secondary_entity);
  event.set_distance(distance);
  event.set_lanelet_id(lanelet_id);
  event.set_description(description);
  pending_simulation_events_.push_back(event);
}

void ScenicInterpreter::flushSimulationEvents(
    scenic_api_schema::UpdateNPCStatesResponse &response) {
  for (const auto &event : pending_simulation_events_) {
    *response.add_simulation_events() = event;
  }
  pending_simulation_events_.clear();
}

void ScenicInterpreter::checkAndLogTerminationConditions() {
  // Only check if simulation is running
  if (!ego_spawned_ || scenario_start_time_ < 0.0 || !api_) {
    return;
  }

  try {
    auto &ego = api_->getEgoEntity(ego_entity_name_);
    auto ego_pose = ego.getMapPose();
    std::string autoware_state = ego.getCurrentAction();
    double current_time = api_->getCurrentTime();
    double scenario_time = current_time - scenario_start_time_;

    // === 1. Check DRIVING state and timeout ===
    // T1: checkAndLogTerminationConditions now receives raw getCurrentAction()
    // which is lowercase, so we need to do uppercase comparison here too.
    std::string normalized_state = autoware_state;
    std::transform(normalized_state.begin(), normalized_state.end(),
                   normalized_state.begin(), ::toupper);
    if (!driving_started_ && normalized_state == "DRIVING") {
      driving_started_ = true;
      driving_start_time_ = current_time;
      RCLCPP_INFO(get_logger(),
                  "[DRIVING STARTED] Autoware entered DRIVING state at "
                  "scenario_time=%.2fs",
                  scenario_time);
    }

    if (driving_started_ && driving_start_time_ > 0.0) {
      double driving_elapsed = current_time - driving_start_time_;
      if (driving_elapsed >= DRIVING_TIMEOUT) {
        RCLCPP_WARN(get_logger(),
                    "[TIMEOUT] %.0f seconds elapsed since DRIVING state "
                    "(elapsed=%.2fs)",
                    DRIVING_TIMEOUT, driving_elapsed);
        // Note: We only log once, so this message won't repeat
        driving_start_time_ = -1.0; // Reset to prevent duplicate logging
      }
    }

    // === 2. Check goal reached ===
    if (!goal_reached_logged_) {
      double distance_to_goal = calculateDistance(ego_pose, ego_goal_pose_);
      if (distance_to_goal < GOAL_THRESHOLD) {
        goal_reached_logged_ = true;
        RCLCPP_INFO(get_logger(),
                    "[GOAL REACHED] Ego reached goal! Distance: %.2fm "
                    "(threshold: %.2fm)",
                    distance_to_goal, GOAL_THRESHOLD);
        RCLCPP_INFO(get_logger(), "  Ego position: (%.2f, %.2f)",
                    ego_pose.position.x, ego_pose.position.y);
        RCLCPP_INFO(get_logger(), "  Goal position: (%.2f, %.2f)",
                    ego_goal_pose_.position.x, ego_goal_pose_.position.y);
      }
    }

    // === 3. Check collision/near-miss with other entities ===
    if (!collision_logged_) {
      const auto &ego_bounding_box = ego.getBoundingBox();
      const double ego_half_size =
          collision_detection::approximateCollisionRadius(
          ego_bounding_box.dimensions.x, ego_bounding_box.dimensions.y,
          EGO_HALF_SIZE);
      const auto ego_footprint = collision_detection::makeFootprint2d(
          ego_pose, ego_bounding_box, EGO_HALF_SIZE);

      bool near_miss_candidate_found = false;
      double near_miss_surface_distance = std::numeric_limits<double>::max();
      double near_miss_center_distance = 0.0;
      double near_miss_entity_half_size = 0.0;
      geometry_msgs::msg::Pose near_miss_entity_pose;
      std::string near_miss_entity_name;
      std::string near_miss_entity_type;

      for (const auto &entity_name : api_->getEntityNames()) {
        // Skip ego itself
        if (entity_name == ego_entity_name_) {
          continue;
        }

        const auto &entity = api_->getEntity(entity_name);
        auto entity_pose = entity.getMapPose();
        double center_distance = calculateDistance(ego_pose, entity_pose);

        // Determine entity type and get appropriate bounding box size
        bool is_pedestrian = (pedestrian_names_.count(entity_name) > 0);
        const auto &entity_bounding_box = entity.getBoundingBox();
        double entity_half_size =
            collision_detection::approximateCollisionRadius(
            entity_bounding_box.dimensions.x, entity_bounding_box.dimensions.y,
            is_pedestrian ? PEDESTRIAN_HALF_SIZE : NPC_VEHICLE_HALF_SIZE);
        std::string entity_type = is_pedestrian ? "pedestrian" : "NPC vehicle";
        const auto entity_footprint = collision_detection::makeFootprint2d(
            entity_pose, entity_bounding_box,
            is_pedestrian ? PEDESTRIAN_HALF_SIZE : NPC_VEHICLE_HALF_SIZE);

        // Circle-based surface distance is still used for near-miss reporting.
        double surface_distance = calculateSurfaceDistance(
            center_distance, ego_half_size, entity_half_size);

        // Track minimum surface distance for logging
        if (surface_distance < min_distance_to_npc_) {
          min_distance_to_npc_ = surface_distance;
        }

        // Use 2D oriented bounding boxes so side impacts are detected even
        // after an earlier near-miss event.
        const bool footprint_overlap = collision_detection::footprintsOverlap(
            ego_footprint, entity_footprint);
        if (footprint_overlap || surface_distance <= COLLISION_THRESHOLD) {
          collision_logged_ = true;
          near_miss_logged_ = true;
          const double collision_distance =
              footprint_overlap ? std::min(surface_distance, 0.0)
                                : surface_distance;
          enqueueSimulationEvent(scenic_api_schema::SIM_EVENT_COLLISION,
                                 current_time, ego_entity_name_, entity_name,
                                 collision_distance, "collision_detected");
          RCLCPP_ERROR(get_logger(),
                       "[COLLISION DETECTED] Ego collided with %s '%s'! "
                       "Surface distance: %.2fm, Center distance: %.2fm",
                       entity_type.c_str(), entity_name.c_str(),
                       collision_distance, center_distance);
          RCLCPP_INFO(get_logger(),
                      "  Ego position: (%.2f, %.2f), half_size: %.2fm",
                      ego_pose.position.x, ego_pose.position.y, ego_half_size);
          RCLCPP_INFO(get_logger(),
                      "  %s position: (%.2f, %.2f), half_size: %.2fm",
                      entity_type.c_str(), entity_pose.position.x,
                      entity_pose.position.y, entity_half_size);
          break; // Only log first collision
        }

        if (!near_miss_logged_ && surface_distance <= NEAR_MISS_THRESHOLD &&
            surface_distance < near_miss_surface_distance) {
          near_miss_candidate_found = true;
          near_miss_surface_distance = surface_distance;
          near_miss_center_distance = center_distance;
          near_miss_entity_half_size = entity_half_size;
          near_miss_entity_pose = entity_pose;
          near_miss_entity_name = entity_name;
          near_miss_entity_type = entity_type;
        }
      }

      if (!collision_logged_ && !near_miss_logged_ &&
          near_miss_candidate_found) {
        near_miss_logged_ = true;
        enqueueSimulationEvent(scenic_api_schema::SIM_EVENT_NEAR_MISS,
                               current_time, ego_entity_name_,
                               near_miss_entity_name,
                               near_miss_surface_distance, "near_miss");
        RCLCPP_WARN(get_logger(),
                    "[NEAR MISS] Close approach with %s '%s'! "
                    "Surface distance: %.2fm (threshold: %.2fm), Center "
                    "distance: %.2fm",
                    near_miss_entity_type.c_str(), near_miss_entity_name.c_str(),
                    near_miss_surface_distance, NEAR_MISS_THRESHOLD,
                    near_miss_center_distance);
        RCLCPP_INFO(get_logger(),
                    "  Ego position: (%.2f, %.2f), half_size: %.2fm",
                    ego_pose.position.x, ego_pose.position.y, ego_half_size);
        RCLCPP_INFO(get_logger(),
                    "  %s position: (%.2f, %.2f), half_size: %.2fm",
                    near_miss_entity_type.c_str(),
                    near_miss_entity_pose.position.x,
                    near_miss_entity_pose.position.y,
                    near_miss_entity_half_size);
      }
    }

    // === 4. Periodic status logging (every ~5 seconds of scenario time) ===
    static double last_status_log_time = -5.0;
    if (scenario_time - last_status_log_time >= 5.0) {
      last_status_log_time = scenario_time;
      double distance_to_goal = calculateDistance(ego_pose, ego_goal_pose_);
      RCLCPP_INFO(get_logger(),
                  "[STATUS] scenario_time=%.1fs, autoware_state=%s, "
                  "distance_to_goal=%.1fm, "
                  "min_surface_distance=%.2fm",
                  scenario_time, autoware_state.c_str(), distance_to_goal,
                  min_distance_to_npc_ < std::numeric_limits<double>::max()
                      ? min_distance_to_npc_
                      : -1.0);
    }

  } catch (const std::exception &e) {
    enqueueSimulationEvent(scenic_api_schema::SIM_EVENT_INTERNAL_ERROR, 0.0, "",
                           "", 0.0, e.what());
    RCLCPP_DEBUG(get_logger(), "checkAndLogTerminationConditions: %s",
                 e.what());
  }
}

} // namespace scenic_interpreter
