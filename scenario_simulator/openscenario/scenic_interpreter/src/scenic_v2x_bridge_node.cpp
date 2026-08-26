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

#include <scenic_interpreter/scenic_v2x_bridge_node.hpp>

#include <autoware_perception_msgs/msg/object_classification.hpp>
#include <autoware_perception_msgs/msg/predicted_object.hpp>
#include <autoware_perception_msgs/msg/traffic_light_element.hpp>
#include <autoware_perception_msgs/msg/traffic_light_group.hpp>
#include <boost/uuid/name_generator_sha1.hpp>
#include <boost/uuid/uuid_generators.hpp>
#include <curl/curl.h>
#include <nlohmann/json.hpp>
#include <traffic_simulator/traffic_lights/traffic_light.hpp>
#include <unique_identifier_msgs/msg/uuid.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

constexpr char kFrameId[] = "map";
constexpr char kCanonicalObjectsTopic[] = "/scenic/v2x/canonical_objects";
constexpr char kNearbyObjectsPath[] = "/v1/query/nearby-objects";
constexpr char kTrafficSignalsPath[] = "/v1/query/traffic-signals";
constexpr long kCurlConnectTimeoutMs = 1000L;
constexpr long kCurlTimeoutMs = 2000L;
constexpr int kThrottleMs = 5000;

size_t writeStringCallback(char *ptr, size_t size, size_t nmemb,
                           void *userdata) {
  if (userdata == nullptr) {
    return 0;
  }
  auto *buffer = static_cast<std::string *>(userdata);
  buffer->append(ptr, size * nmemb);
  return size * nmemb;
}

auto trimCopy(const std::string &value) -> std::string {
  const auto first =
      std::find_if_not(value.begin(), value.end(),
                       [](unsigned char ch) { return std::isspace(ch) != 0; });
  const auto last =
      std::find_if_not(value.rbegin(), value.rend(), [](unsigned char ch) {
        return std::isspace(ch) != 0;
      }).base();
  if (first >= last) {
    return {};
  }
  return std::string(first, last);
}

auto trimTrailingSlash(std::string value) -> std::string {
  while (!value.empty() && value.back() == '/') {
    value.pop_back();
  }
  return value;
}

void ensureCurlGlobalInit() {
  static const bool initialized = []() {
    return curl_global_init(CURL_GLOBAL_ALL) == CURLE_OK;
  }();
  if (!initialized) {
    throw std::runtime_error("curl_global_init failed");
  }
}

auto extractErrorDetail(long status_code, const std::string &response_body)
    -> std::string {
  if (response_body.empty()) {
    return "HTTP " + std::to_string(status_code);
  }

  try {
    const auto payload = nlohmann::json::parse(response_body);
    if (payload.is_object()) {
      if (payload.contains("detail") && payload.at("detail").is_string()) {
        return payload.at("detail").get<std::string>();
      }
      if (payload.contains("error") && payload.at("error").is_string()) {
        return payload.at("error").get<std::string>();
      }
    }
  } catch (const nlohmann::json::exception &) {
  }

  return response_body;
}

auto parseVector3(const nlohmann::json &json_value)
    -> geometry_msgs::msg::Vector3 {
  geometry_msgs::msg::Vector3 vector;
  if (!json_value.is_object()) {
    return vector;
  }
  vector.x = json_value.value("x", 0.0);
  vector.y = json_value.value("y", 0.0);
  vector.z = json_value.value("z", 0.0);
  return vector;
}

auto parseQuaternion(const nlohmann::json &json_value)
    -> geometry_msgs::msg::Quaternion {
  geometry_msgs::msg::Quaternion quaternion;
  if (!json_value.is_object()) {
    quaternion.w = 1.0;
    return quaternion;
  }
  quaternion.x = json_value.value("x", 0.0);
  quaternion.y = json_value.value("y", 0.0);
  quaternion.z = json_value.value("z", 0.0);
  quaternion.w = json_value.value("w", 1.0);
  return quaternion;
}

auto parsePose(const nlohmann::json &json_value) -> geometry_msgs::msg::Pose {
  geometry_msgs::msg::Pose pose;
  if (!json_value.is_object()) {
    pose.orientation.w = 1.0;
    return pose;
  }
  if (json_value.contains("position")) {
    const auto position = parseVector3(json_value.at("position"));
    pose.position.x = position.x;
    pose.position.y = position.y;
    pose.position.z = position.z;
  }
  if (json_value.contains("orientation")) {
    pose.orientation = parseQuaternion(json_value.at("orientation"));
  } else {
    pose.orientation.w = 1.0;
  }
  return pose;
}

auto parseTwist(const nlohmann::json &json_value) -> geometry_msgs::msg::Twist {
  geometry_msgs::msg::Twist twist;
  if (!json_value.is_object()) {
    return twist;
  }
  if (json_value.contains("linear")) {
    twist.linear = parseVector3(json_value.at("linear"));
  }
  if (json_value.contains("angular")) {
    twist.angular = parseVector3(json_value.at("angular"));
  }
  return twist;
}

auto parseAccel(const nlohmann::json &json_value) -> geometry_msgs::msg::Accel {
  geometry_msgs::msg::Accel accel;
  if (!json_value.is_object()) {
    return accel;
  }
  if (json_value.contains("linear")) {
    accel.linear = parseVector3(json_value.at("linear"));
  }
  if (json_value.contains("angular")) {
    accel.angular = parseVector3(json_value.at("angular"));
  }
  return accel;
}

auto extractDimensions(const nlohmann::json &json_value)
    -> geometry_msgs::msg::Vector3 {
  if (json_value.contains("dimensions")) {
    return parseVector3(json_value.at("dimensions"));
  }
  if (json_value.contains("bounding_box") &&
      json_value.at("bounding_box").is_object() &&
      json_value.at("bounding_box").contains("dimensions")) {
    return parseVector3(json_value.at("bounding_box").at("dimensions"));
  }
  return geometry_msgs::msg::Vector3{};
}

auto splitStateString(const std::string &state_string)
    -> std::vector<std::string> {
  std::vector<std::string> parts;
  std::string remaining = trimCopy(state_string);
  while (!remaining.empty()) {
    const auto delimiter = remaining.find(',');
    const auto token = trimCopy(remaining.substr(0, delimiter));
    if (!token.empty()) {
      parts.push_back(token);
    }
    if (delimiter == std::string::npos) {
      break;
    }
    remaining = trimCopy(remaining.substr(delimiter + 1));
  }
  return parts;
}

auto makeFallbackTrafficLightElement(const std::string &color_name)
    -> autoware_perception_msgs::msg::TrafficLightElement {
  using TrafficLightElement =
      autoware_perception_msgs::msg::TrafficLightElement;

  TrafficLightElement element;
  element.shape = TrafficLightElement::CIRCLE;
  element.confidence = 1.0F;

  const auto normalized_color = trimCopy(color_name);
  if (normalized_color == "green" || normalized_color == "GREEN") {
    element.color = TrafficLightElement::GREEN;
    element.status = TrafficLightElement::SOLID_ON;
  } else if (normalized_color == "yellow" || normalized_color == "amber" ||
             normalized_color == "YELLOW" || normalized_color == "AMBER") {
    element.color = TrafficLightElement::AMBER;
    element.status = TrafficLightElement::SOLID_ON;
  } else if (normalized_color == "red" || normalized_color == "RED") {
    element.color = TrafficLightElement::RED;
    element.status = TrafficLightElement::SOLID_ON;
  } else {
    element.color = TrafficLightElement::UNKNOWN;
    element.status = TrafficLightElement::UNKNOWN;
  }

  return element;
}

auto toTrafficLightElement(const traffic_simulator::TrafficLight::Bulb &bulb)
    -> autoware_perception_msgs::msg::TrafficLightElement {
  using BulbColor = traffic_simulator::TrafficLight::Color;
  using BulbShape = traffic_simulator::TrafficLight::Shape;
  using BulbStatus = traffic_simulator::TrafficLight::Status;
  using TrafficLightElement =
      autoware_perception_msgs::msg::TrafficLightElement;

  TrafficLightElement element;
  element.confidence = 1.0F;

  switch (std::get<BulbColor>(bulb.value).value) {
  case BulbColor::green:
    element.color = TrafficLightElement::GREEN;
    break;
  case BulbColor::yellow:
    element.color = TrafficLightElement::AMBER;
    break;
  case BulbColor::red:
    element.color = TrafficLightElement::RED;
    break;
  case BulbColor::white:
    element.color = TrafficLightElement::WHITE;
    break;
  default:
    element.color = TrafficLightElement::UNKNOWN;
    break;
  }

  switch (std::get<BulbStatus>(bulb.value).value) {
  case BulbStatus::solid_on:
    element.status = TrafficLightElement::SOLID_ON;
    break;
  case BulbStatus::solid_off:
    element.status = TrafficLightElement::SOLID_OFF;
    break;
  case BulbStatus::flashing:
    element.status = TrafficLightElement::FLASHING;
    break;
  default:
    element.status = TrafficLightElement::UNKNOWN;
    break;
  }

  switch (std::get<BulbShape>(bulb.value).value) {
  case BulbShape::circle:
    element.shape = TrafficLightElement::CIRCLE;
    break;
  case BulbShape::cross:
    element.shape = TrafficLightElement::CROSS;
    break;
  case BulbShape::left:
    element.shape = TrafficLightElement::LEFT_ARROW;
    break;
  case BulbShape::right:
    element.shape = TrafficLightElement::RIGHT_ARROW;
    break;
  case BulbShape::up:
    element.shape = TrafficLightElement::UP_ARROW;
    break;
  case BulbShape::down:
    element.shape = TrafficLightElement::DOWN_ARROW;
    break;
  case BulbShape::upper_left:
    element.shape = TrafficLightElement::UP_LEFT_ARROW;
    break;
  case BulbShape::upper_right:
    element.shape = TrafficLightElement::UP_RIGHT_ARROW;
    break;
  case BulbShape::lower_left:
    element.shape = TrafficLightElement::DOWN_LEFT_ARROW;
    break;
  case BulbShape::lower_right:
    element.shape = TrafficLightElement::DOWN_RIGHT_ARROW;
    break;
  default:
    element.shape = TrafficLightElement::UNKNOWN;
    break;
  }

  return element;
}

auto parseTrafficLightElements(const std::string &state_string,
                               const std::string &fallback_color)
    -> std::vector<autoware_perception_msgs::msg::TrafficLightElement> {
  std::set<traffic_simulator::TrafficLight::Bulb> bulbs;
  try {
    for (const auto &part : splitStateString(state_string)) {
      bulbs.emplace(part);
    }
  } catch (const std::exception &) {
    bulbs.clear();
  }

  if (!bulbs.empty()) {
    std::vector<autoware_perception_msgs::msg::TrafficLightElement> elements;
    elements.reserve(bulbs.size());
    std::transform(bulbs.begin(), bulbs.end(), std::back_inserter(elements),
                   toTrafficLightElement);
    return elements;
  }

  return {makeFallbackTrafficLightElement(fallback_color)};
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

} // namespace

namespace scenic_interpreter {

ScenicV2xBridgeNode::ScenicV2xBridgeNode(const rclcpp::NodeOptions &options)
    : rclcpp::Node("scenic_v2x_bridge_node", options) {
  run_id_ = declare_parameter("scenic_dynamic_map_run_id", std::string(""));
  query_url_ = trimTrailingSlash(declare_parameter(
      "scenic_dynamic_map_query_url", std::string("http://127.0.0.1:5561")));
  v2x_mode_name_ = declare_parameter("scenic_dynamic_map_v2x_mode",
                                     std::string("observe_only"));
  v2x_mode_ = parseMode(v2x_mode_name_);
  query_hz_ = declare_parameter("scenic_dynamic_map_query_hz", 10.0);
  max_age_ms_ = declare_parameter("scenic_dynamic_map_max_age_ms", 2000);
  radius_m_ = declare_parameter("scenic_dynamic_map_radius_m", 500.0);

  if (query_hz_ <= 0.0) {
    RCLCPP_WARN(get_logger(),
                "scenic_dynamic_map_query_hz must be positive. Falling back to "
                "10.0 Hz.");
    query_hz_ = 10.0;
  }
  if (max_age_ms_ < 0) {
    RCLCPP_WARN(get_logger(),
                "scenic_dynamic_map_max_age_ms must be non-negative. Falling "
                "back to 200 ms.");
    max_age_ms_ = 200;
  }
  if (radius_m_ < 0.0) {
    RCLCPP_WARN(
        get_logger(),
        "scenic_dynamic_map_radius_m must be non-negative. Falling back "
        "to 500.0 m.");
    radius_m_ = 500.0;
  }

  sub_kinematic_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/kinematic_state", rclcpp::QoS(1),
      std::bind(&ScenicV2xBridgeNode::onKinematicState, this,
                std::placeholders::_1));
  // traffic_simulator publishes /clock as best-effort, so the bridge must
  // subscribe with matching reliability or it never receives simulation time.
  sub_clock_ = create_subscription<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
      std::bind(&ScenicV2xBridgeNode::onClock, this, std::placeholders::_1));
  sub_canonical_objects_ =
      create_subscription<autoware_perception_msgs::msg::PredictedObjects>(
          kCanonicalObjectsTopic, rclcpp::QoS(1),
          std::bind(&ScenicV2xBridgeNode::onCanonicalObjects, this,
                    std::placeholders::_1));

  pub_traffic_signals_ =
      create_publisher<autoware_perception_msgs::msg::TrafficLightGroupArray>(
          "/external/traffic_signals", rclcpp::QoS(1));
  pub_objects_ =
      create_publisher<autoware_perception_msgs::msg::PredictedObjects>(
          "/external/v2x/objects", rclcpp::QoS(1));

  const auto timer_period =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(1.0 / query_hz_));
  timer_ = create_wall_timer(timer_period,
                             std::bind(&ScenicV2xBridgeNode::onTimer, this));

  RCLCPP_INFO(get_logger(),
              "Configured scenic_v2x_bridge_node: query_url=%s, v2x_mode=%s, "
              "query_hz=%.2f, max_age_ms=%d, radius_m=%.1f, "
              "clock_qos=best_effort, canonical_objects_topic=%s",
              query_url_.c_str(), v2x_mode_name_.c_str(), query_hz_,
              max_age_ms_, radius_m_, kCanonicalObjectsTopic);
}

void ScenicV2xBridgeNode::runOnce() {
  if (v2x_mode_ == V2xMode::kOff) {
    return;
  }

  const auto stamp = currentStamp();
  auto objects_msg = makeEmptyObjectsMessage(stamp);
  auto traffic_signals_msg = makeEmptyTrafficSignalsMessage(stamp);

  if (run_id_.empty()) {
    if (v2x_mode_ == V2xMode::kOn) {
      RCLCPP_ERROR_THROTTLE(
          get_logger(), *get_clock(), kThrottleMs,
          "scenic_dynamic_map_run_id is empty. Publishing empty V2X topics to "
          "avoid stale external data.");
    } else {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), kThrottleMs,
          "scenic_dynamic_map_run_id is empty. Skipping Dynamic Map queries.");
    }
    publishMessages(objects_msg, traffic_signals_msg);
    return;
  }

  const auto simulation_time = currentSimulationTime();
  std::optional<nav_msgs::msg::Odometry> kinematic_state;
  std::optional<autoware_perception_msgs::msg::PredictedObjects>
      canonical_objects;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    kinematic_state = latest_kinematic_state_;
    if (latest_canonical_objects_.has_value() &&
        latest_canonical_objects_received_at_.has_value()) {
      const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() -
          *latest_canonical_objects_received_at_);
      if (age.count() <= max_age_ms_) {
        canonical_objects = latest_canonical_objects_;
      }
    }
  }

  if (canonical_objects.has_value()) {
    objects_msg = *canonical_objects;
    if (objects_msg.header.frame_id.empty()) {
      objects_msg.header.frame_id = kFrameId;
    }
    if (objects_msg.header.stamp.sec == 0 &&
        objects_msg.header.stamp.nanosec == 0) {
      objects_msg.header.stamp = stamp;
    }
  } else if (kinematic_state.has_value()) {
    const nlohmann::json nearby_request = {
        {"run_id", run_id_},
        {"simulation_time", simulation_time},
        {"center_pose",
         {{"position",
           {{"x", kinematic_state->pose.pose.position.x},
            {"y", kinematic_state->pose.pose.position.y},
            {"z", kinematic_state->pose.pose.position.z}}},
          {"orientation",
           {{"x", kinematic_state->pose.pose.orientation.x},
            {"y", kinematic_state->pose.pose.orientation.y},
            {"z", kinematic_state->pose.pose.orientation.z},
            {"w", kinematic_state->pose.pose.orientation.w}}}}},
        {"radius_m", radius_m_},
        {"include_types", nlohmann::json::array({"npc", "pedestrian"})},
        {"max_age_ms", max_age_ms_},
        {"require_enriched_lanelet", false},
    };

    const auto response = postJson(kNearbyObjectsPath, nearby_request.dump());
    if (response.ok()) {
      try {
        const auto payload = nlohmann::json::parse(response.body);
        if (!payload.contains("objects") || !payload.at("objects").is_array()) {
          throw std::runtime_error("missing objects array");
        }
        const auto &objects_json = payload.at("objects");
        const auto raw_object_count = objects_json.size();
        RCLCPP_DEBUG(get_logger(),
                     "nearby-objects response: raw_count=%zu for run_id=%s "
                     "sim_time=%.3f",
                     raw_object_count, run_id_.c_str(), simulation_time);

        for (const auto &item : objects_json) {
          const auto entity_role = item.value("entity_role", std::string());
          if (entity_role == "ego") {
            continue;
          }

          const auto classification_label =
              classificationLabelForRole(entity_role);
          if (!classification_label.has_value()) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), kThrottleMs,
                "Skipping unsupported entity_role '%s' in nearby-objects "
                "response.",
                entity_role.c_str());
            continue;
          }

          autoware_perception_msgs::msg::PredictedObject object;
          object.object_id =
              makeUuid5FromEntityId(item.value("entity_id", std::string()));
          object.existence_probability = 1.0F;

          autoware_perception_msgs::msg::ObjectClassification classification;
          classification.label = *classification_label;
          classification.probability = 1.0F;
          object.classification.push_back(classification);

          object.kinematics.initial_pose_with_covariance.pose =
              parsePose(item.value("pose", nlohmann::json::object()));
          object.kinematics.initial_twist_with_covariance.twist =
              parseTwist(item.value("twist", nlohmann::json::object()));
          object.kinematics.initial_acceleration_with_covariance.accel =
              parseAccel(item.value("acceleration", nlohmann::json::object()));

          // Set realistic non-zero covariance for V2X objects.
          // Zero covariance triggers Autoware diagnostic WARN
          // ("Scale of 0 in x/y/z"), blocking autonomous mode transition.
          // Pose covariance: 6x6, diagonal indices 0,7,14,21,28,35
          {
            auto &cov =
                object.kinematics.initial_pose_with_covariance.covariance;
            cov[0] = 1.0;  // x  (m²)
            cov[7] = 1.0;  // y  (m²)
            cov[14] = 0.5; // z  (m²)
            cov[21] = 0.1; // roll  (rad²)
            cov[28] = 0.1; // pitch (rad²)
            cov[35] = 0.1; // yaw   (rad²)
          }
          // Twist covariance: 6x6
          {
            auto &cov =
                object.kinematics.initial_twist_with_covariance.covariance;
            cov[0] = 0.5;  // vx (m/s)²
            cov[7] = 0.5;  // vy (m/s)²
            cov[14] = 0.1; // vz (m/s)²
            cov[21] = 0.1; // wx (rad/s)²
            cov[28] = 0.1; // wy (rad/s)²
            cov[35] = 0.1; // wz (rad/s)²
          }
          // Supply a single constant-velocity predicted path so that
          // downstream Autoware modules (e.g. DynamicObstacleAvoidance)
          // do not crash on an empty predicted_paths vector.
          {
            autoware_perception_msgs::msg::PredictedPath path;
            path.confidence = 1.0F;
            constexpr double kPredictionHorizon = 5.0; // seconds
            constexpr double kPredictionStep = 0.5;    // seconds
            const auto &pose =
                object.kinematics.initial_pose_with_covariance.pose;
            const auto &twist =
                object.kinematics.initial_twist_with_covariance.twist;
            const double yaw = std::atan2(
                2.0 * (pose.orientation.w * pose.orientation.z +
                       pose.orientation.x * pose.orientation.y),
                1.0 - 2.0 * (pose.orientation.y * pose.orientation.y +
                             pose.orientation.z * pose.orientation.z));
            const double cos_yaw = std::cos(yaw);
            const double sin_yaw = std::sin(yaw);
            for (double t = 0.0; t <= kPredictionHorizon;
                 t += kPredictionStep) {
              geometry_msgs::msg::Pose waypoint;
              waypoint.position.x = pose.position.x +
                                    twist.linear.x * t * cos_yaw -
                                    twist.linear.y * t * sin_yaw;
              waypoint.position.y = pose.position.y +
                                    twist.linear.x * t * sin_yaw +
                                    twist.linear.y * t * cos_yaw;
              waypoint.position.z = pose.position.z;
              waypoint.orientation = pose.orientation;
              path.path.push_back(waypoint);
            }
            path.time_step = rclcpp::Duration::from_seconds(kPredictionStep);
            object.kinematics.predicted_paths.push_back(std::move(path));
          }

          object.shape.type =
              autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
          object.shape.dimensions = extractDimensions(item);

          objects_msg.objects.push_back(std::move(object));
        }
        if (!first_nearby_query_success_logged_) {
          first_nearby_query_success_logged_ = true;
          RCLCPP_INFO(
              get_logger(),
              "First Dynamic Map nearby-objects query succeeded for run_id=%s "
              "with %zu object(s).",
              run_id_.c_str(), objects_msg.objects.size());
        }
      } catch (const std::exception &e) {
        logQueryFailure("nearby-objects",
                        HttpResponse{200, response.body, e.what()});
      }
    } else {
      logQueryFailure("nearby-objects", response);
    }
  } else {
    // No ego odometry yet — query with origin and a very large radius
    // so that V2X objects are available from startup.
    const nlohmann::json nearby_request = {
        {"run_id", run_id_},
        {"simulation_time", simulation_time},
        {"center_pose",
         {{"position", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}}},
          {"orientation", {{"x", 0.0}, {"y", 0.0}, {"z", 0.0}, {"w", 1.0}}}}},
        {"radius_m", 10000.0},
        {"include_types", nlohmann::json::array({"npc", "pedestrian"})},
        {"max_age_ms", max_age_ms_},
        {"require_enriched_lanelet", false},
    };

    const auto response = postJson(kNearbyObjectsPath, nearby_request.dump());
    if (response.ok()) {
      try {
        const auto payload = nlohmann::json::parse(response.body);
        if (payload.contains("objects") && payload.at("objects").is_array()) {
          const auto &objects_json = payload.at("objects");
          RCLCPP_DEBUG(
              get_logger(),
              "nearby-objects fallback response: raw_count=%zu for run_id=%s",
              objects_json.size(), run_id_.c_str());
          for (const auto &item : objects_json) {
            const auto entity_role = item.value("entity_role", std::string());
            if (entity_role == "ego")
              continue;
            const auto classification_label =
                classificationLabelForRole(entity_role);
            if (!classification_label.has_value())
              continue;

            autoware_perception_msgs::msg::PredictedObject object;
            object.object_id =
                makeUuid5FromEntityId(item.value("entity_id", std::string()));
            object.existence_probability = 1.0F;

            autoware_perception_msgs::msg::ObjectClassification classification;
            classification.label = *classification_label;
            classification.probability = 1.0F;
            object.classification.push_back(classification);

            object.kinematics.initial_pose_with_covariance.pose =
                parsePose(item.value("pose", nlohmann::json::object()));
            object.kinematics.initial_twist_with_covariance.twist =
                parseTwist(item.value("twist", nlohmann::json::object()));
            object.kinematics.initial_acceleration_with_covariance.accel =
                parseAccel(
                    item.value("acceleration", nlohmann::json::object()));

            {
              auto &cov =
                  object.kinematics.initial_pose_with_covariance.covariance;
              cov[0] = 1.0;
              cov[7] = 1.0;
              cov[14] = 0.5;
              cov[21] = 0.1;
              cov[28] = 0.1;
              cov[35] = 0.1;
            }
            {
              auto &cov =
                  object.kinematics.initial_twist_with_covariance.covariance;
              cov[0] = 0.5;
              cov[7] = 0.5;
              cov[14] = 0.1;
              cov[21] = 0.1;
              cov[28] = 0.1;
              cov[35] = 0.1;
            }
            {
              autoware_perception_msgs::msg::PredictedPath predicted_path;
              predicted_path.confidence = 1.0F;
              predicted_path.time_step = rclcpp::Duration::from_seconds(0.5);
              geometry_msgs::msg::Pose current_pose =
                  object.kinematics.initial_pose_with_covariance.pose;
              const auto vx = object.kinematics.initial_twist_with_covariance
                                  .twist.linear.x;
              const auto vy = object.kinematics.initial_twist_with_covariance
                                  .twist.linear.y;
              for (int step = 0; step < 10; ++step) {
                predicted_path.path.push_back(current_pose);
                current_pose.position.x += vx * 0.5;
                current_pose.position.y += vy * 0.5;
              }
              object.kinematics.predicted_paths.push_back(
                  std::move(predicted_path));
            }
            object.shape.type =
                autoware_perception_msgs::msg::Shape::BOUNDING_BOX;
            object.shape.dimensions.x = item.value("dimensions_x", 4.0);
            object.shape.dimensions.y = item.value("dimensions_y", 1.8);
            object.shape.dimensions.z = item.value("dimensions_z", 1.5);
            objects_msg.objects.push_back(std::move(object));
          }
        }
        if (!first_nearby_query_success_logged_) {
          first_nearby_query_success_logged_ = true;
          RCLCPP_INFO(
              get_logger(),
              "First Dynamic Map nearby-objects query (pre-odometry fallback) "
              "succeeded for run_id=%s with %zu object(s).",
              run_id_.c_str(), objects_msg.objects.size());
        }
      } catch (const std::exception &e) {
        logQueryFailure("nearby-objects (pre-odometry)",
                        HttpResponse{200, response.body, e.what()});
      }
    } else {
      logQueryFailure("nearby-objects (pre-odometry)", response);
    }

    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), kThrottleMs,
        "V2X bridge: ego odometry not yet available on "
        "/localization/kinematic_state. Using fallback query with "
        "origin center. Got %zu object(s).",
        objects_msg.objects.size());
  }

  const nlohmann::json traffic_signal_request = {
      {"run_id", run_id_},
      {"way_ids", nlohmann::json::array()},
      {"max_age_ms", max_age_ms_},
  };
  const auto traffic_signal_response =
      postJson(kTrafficSignalsPath, traffic_signal_request.dump());
  if (traffic_signal_response.ok()) {
    try {
      const auto payload = nlohmann::json::parse(traffic_signal_response.body);
      if (!payload.contains("traffic_signals") ||
          !payload.at("traffic_signals").is_array()) {
        throw std::runtime_error("missing traffic_signals array");
      }

      for (const auto &item : payload.at("traffic_signals")) {
        autoware_perception_msgs::msg::TrafficLightGroup group;
        group.traffic_light_group_id = item.value("way_id", int64_t{0});
        group.elements = parseTrafficLightElements(
            item.value("state_string", std::string()),
            item.value("color", std::string("unknown")));
        traffic_signals_msg.traffic_light_groups.push_back(std::move(group));
      }
    } catch (const std::exception &e) {
      logQueryFailure(
          "traffic-signals",
          HttpResponse{200, traffic_signal_response.body, e.what()});
    }
  } else {
    logQueryFailure("traffic-signals", traffic_signal_response);
  }

  publishMessages(objects_msg, traffic_signals_msg);
}

void ScenicV2xBridgeNode::onTimer() { runOnce(); }

void ScenicV2xBridgeNode::onKinematicState(
    const nav_msgs::msg::Odometry::SharedPtr msg) {
  bool should_log = false;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_kinematic_state_ = *msg;
    if (!first_odom_logged_) {
      first_odom_logged_ = true;
      should_log = true;
    }
  }

  if (should_log) {
    RCLCPP_INFO(get_logger(),
                "Received first ego odometry on /localization/kinematic_state. "
                "Dynamic Map nearby-object queries are now enabled.");
  }
}

void ScenicV2xBridgeNode::onClock(
    const rosgraph_msgs::msg::Clock::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(state_mutex_);
  latest_clock_ = msg->clock;
}

void ScenicV2xBridgeNode::onCanonicalObjects(
    const autoware_perception_msgs::msg::PredictedObjects::SharedPtr msg) {
  bool should_log = false;
  size_t object_count = 0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    latest_canonical_objects_ = *msg;
    latest_canonical_objects_received_at_ = std::chrono::steady_clock::now();
    object_count = msg->objects.size();
    if (!first_canonical_objects_logged_) {
      first_canonical_objects_logged_ = true;
      should_log = true;
    }
  }

  if (should_log) {
    RCLCPP_INFO(get_logger(),
                "Received first canonical V2X object snapshot on %s with %zu "
                "object(s).",
                kCanonicalObjectsTopic, object_count);
  }
}

auto ScenicV2xBridgeNode::postJson(const std::string &path,
                                   const std::string &body) const
    -> HttpResponse {
  try {
    ensureCurlGlobalInit();
  } catch (const std::exception &e) {
    return HttpResponse{0, "", e.what()};
  }

  CURL *handle = curl_easy_init();
  if (handle == nullptr) {
    return HttpResponse{0, "", "curl_easy_init failed"};
  }

  std::string response_body;
  struct curl_slist *headers = nullptr;
  headers = curl_slist_append(headers, "Content-Type: application/json");

  const auto full_url = query_url_ + path;
  curl_easy_setopt(handle, CURLOPT_URL, full_url.c_str());
  curl_easy_setopt(handle, CURLOPT_HTTPHEADER, headers);
  curl_easy_setopt(handle, CURLOPT_POST, 1L);
  curl_easy_setopt(handle, CURLOPT_POSTFIELDS, body.c_str());
  curl_easy_setopt(handle, CURLOPT_POSTFIELDSIZE,
                   static_cast<long>(body.size()));
  curl_easy_setopt(handle, CURLOPT_NOSIGNAL, 1L);
  curl_easy_setopt(handle, CURLOPT_CONNECTTIMEOUT_MS, kCurlConnectTimeoutMs);
  curl_easy_setopt(handle, CURLOPT_TIMEOUT_MS, kCurlTimeoutMs);
  curl_easy_setopt(handle, CURLOPT_WRITEFUNCTION, writeStringCallback);
  curl_easy_setopt(handle, CURLOPT_WRITEDATA, &response_body);

  const auto perform_result = curl_easy_perform(handle);
  long response_code = 0;
  if (perform_result == CURLE_OK) {
    curl_easy_getinfo(handle, CURLINFO_RESPONSE_CODE, &response_code);
  }

  curl_slist_free_all(headers);
  curl_easy_cleanup(handle);

  if (perform_result != CURLE_OK) {
    return HttpResponse{0, "", curl_easy_strerror(perform_result)};
  }
  if (response_code < 200 || response_code >= 300) {
    return HttpResponse{
        response_code,
        response_body,
        extractErrorDetail(response_code, response_body),
    };
  }

  return HttpResponse{response_code, response_body, ""};
}

auto ScenicV2xBridgeNode::currentStamp() -> builtin_interfaces::msg::Time {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (latest_clock_.has_value()) {
    return *latest_clock_;
  }
  return get_clock()->now();
}

auto ScenicV2xBridgeNode::currentSimulationTime() -> double {
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (latest_clock_.has_value()) {
    return rclcpp::Time(*latest_clock_).seconds();
  }
  return get_clock()->now().seconds();
}

auto ScenicV2xBridgeNode::parseMode(const std::string &mode) const -> V2xMode {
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

auto ScenicV2xBridgeNode::makeEmptyObjectsMessage(
    const builtin_interfaces::msg::Time &stamp) const
    -> autoware_perception_msgs::msg::PredictedObjects {
  autoware_perception_msgs::msg::PredictedObjects msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = kFrameId;
  return msg;
}

auto ScenicV2xBridgeNode::makeEmptyTrafficSignalsMessage(
    const builtin_interfaces::msg::Time &stamp) const
    -> autoware_perception_msgs::msg::TrafficLightGroupArray {
  autoware_perception_msgs::msg::TrafficLightGroupArray msg;
  msg.stamp = stamp;
  return msg;
}

void ScenicV2xBridgeNode::publishMessages(
    const autoware_perception_msgs::msg::PredictedObjects &objects_msg,
    const autoware_perception_msgs::msg::TrafficLightGroupArray
        &traffic_signals_msg) {
  if (v2x_mode_ != V2xMode::kOn) {
    return;
  }
  const auto object_count = objects_msg.objects.size();
  if (!last_published_object_count_.has_value() ||
      *last_published_object_count_ != object_count) {
    RCLCPP_INFO(get_logger(),
                "Published /external/v2x/objects with %zu object(s) "
                "for run_id=%s.",
                object_count, run_id_.c_str());
    last_published_object_count_ = object_count;
  }
  pub_objects_->publish(objects_msg);
  pub_traffic_signals_->publish(traffic_signals_msg);
}

void ScenicV2xBridgeNode::logQueryFailure(const char *query_name,
                                          const HttpResponse &response) {
  const bool run_registration_pending =
      response.status_code == 404 &&
      response.error_detail.find("run_id") != std::string::npos &&
      response.error_detail.find("does not exist") != std::string::npos;
  if (run_registration_pending && !first_nearby_query_success_logged_) {
    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), kThrottleMs,
        "V2X bridge startup: Dynamic Map run registration for run_id=%s is "
        "not ready yet. Waiting for begin_run before %s queries succeed.",
        run_id_.c_str(), query_name);
    return;
  }

  if (v2x_mode_ == V2xMode::kOn) {
    RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), kThrottleMs,
        "Dynamic Map %s query failed: %s. Publishing empty V2X output to avoid "
        "stale data.",
        query_name, response.error_detail.c_str());
  } else {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kThrottleMs,
                         "Dynamic Map %s query failed: %s", query_name,
                         response.error_detail.c_str());
  }
}

} // namespace scenic_interpreter
