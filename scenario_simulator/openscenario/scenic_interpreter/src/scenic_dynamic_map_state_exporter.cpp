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

#include <scenic_interpreter/dynamic_map_state_exporter.hpp>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <thread>
#include <utility>

namespace {

constexpr char kSs2StateEndpoint[] = "/v1/admin/ss2-state";
constexpr std::chrono::milliseconds kInitialRetryDelay(100);
constexpr std::chrono::milliseconds kMaxRetryDelay(5000);
constexpr int kMaxAttempts = 8;
constexpr uint64_t kSuccessSummaryPeriod = 100;

auto dynamicMapLogger() -> rclcpp::Logger {
  return rclcpp::get_logger("scenic_interpreter.dynamic_map_exporter");
}

auto toJsonVector3(const scenic_interpreter::Vector3 &vector)
    -> nlohmann::json {
  return nlohmann::json{
      {"x", vector.x},
      {"y", vector.y},
      {"z", vector.z},
  };
}

auto toJsonQuaternion(const scenic_interpreter::Quaternion &quaternion)
    -> nlohmann::json {
  return nlohmann::json{
      {"x", quaternion.x},
      {"y", quaternion.y},
      {"z", quaternion.z},
      {"w", quaternion.w},
  };
}

size_t discardResponseBody(char *ptr, size_t size, size_t nmemb, void *) {
  static_cast<void>(ptr);
  return size * nmemb;
}

} // namespace

namespace scenic_interpreter {

DynamicMapHttpClient::DynamicMapHttpClient(const std::string &base_url,
                                           size_t max_queue_size)
    : endpoint_url_(makeEndpointUrl(base_url)), queue_(max_queue_size) {
  const auto init_result = curl_global_init(CURL_GLOBAL_ALL);
  if (init_result != CURLE_OK) {
    running_.store(false);
    RCLCPP_ERROR(dynamicMapLogger(), "curl_global_init failed: %s",
                 curl_easy_strerror(init_result));
    return;
  }

  curl_initialized_ = true;
  send_thread_ = std::thread(&DynamicMapHttpClient::sendLoop, this);
}

DynamicMapHttpClient::~DynamicMapHttpClient() {
  running_.store(false);
  queue_.shutdown();

  if (send_thread_.joinable()) {
    send_thread_.join();
  }

  if (curl_handle_) {
    curl_easy_cleanup(curl_handle_);
    curl_handle_ = nullptr;
  }

  if (curl_initialized_) {
    curl_global_cleanup();
  }
}

void DynamicMapHttpClient::enqueue(StateSnapshot snapshot) {
  if (!running_.load()) {
    ++kafka_write_failures_;
    return;
  }

  const auto overflow_before = queue_.overflow_count();
  queue_.push(std::move(snapshot));
  const auto overflow_after = queue_.overflow_count();

  if (overflow_after > overflow_before) {
    kafka_write_failures_ += (overflow_after - overflow_before);
    RCLCPP_WARN(dynamicMapLogger(),
                "Dynamic map export queue overflowed. Dropped %zu snapshot(s).",
                overflow_after - overflow_before);
  }
}

uint64_t DynamicMapHttpClient::kafka_write_failures() const {
  return kafka_write_failures_.load();
}

uint64_t DynamicMapHttpClient::successful_posts() const {
  return successful_posts_.load();
}

uint64_t DynamicMapHttpClient::failed_posts() const {
  return failed_posts_.load();
}

void DynamicMapHttpClient::sendLoop() {
  if (!curl_initialized_) {
    return;
  }

  curl_handle_ = curl_easy_init();
  if (!curl_handle_) {
    running_.store(false);
    RCLCPP_ERROR(dynamicMapLogger(), "curl_easy_init failed");
    return;
  }

  StateSnapshot snapshot;
  while (queue_.pop(snapshot)) {
    postSnapshot(snapshot);
  }
}

void DynamicMapHttpClient::postSnapshot(const StateSnapshot &snapshot) {
  if (!curl_handle_) {
    ++failed_posts_;
    ++kafka_write_failures_;
    return;
  }

  const auto payload = toJson(snapshot);
  auto retry_delay = kInitialRetryDelay;

  for (int attempt = 1; attempt <= kMaxAttempts; ++attempt) {
    curl_easy_reset(curl_handle_);

    struct curl_slist *headers = nullptr;
    headers = curl_slist_append(headers, "Content-Type: application/json");

    curl_easy_setopt(curl_handle_, CURLOPT_URL, endpoint_url_.c_str());
    curl_easy_setopt(curl_handle_, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl_handle_, CURLOPT_POST, 1L);
    curl_easy_setopt(curl_handle_, CURLOPT_POSTFIELDS, payload.c_str());
    curl_easy_setopt(curl_handle_, CURLOPT_POSTFIELDSIZE,
                     static_cast<long>(payload.size()));
    curl_easy_setopt(curl_handle_, CURLOPT_NOSIGNAL, 1L);
    curl_easy_setopt(curl_handle_, CURLOPT_CONNECTTIMEOUT_MS, 1000L);
    curl_easy_setopt(curl_handle_, CURLOPT_TIMEOUT_MS, 3000L);
    // Capture response body for error diagnostics
    std::string response_body;
    curl_easy_setopt(
        curl_handle_, CURLOPT_WRITEFUNCTION,
        +[](char *data, size_t /*size*/, size_t nmemb,
            void *userdata) -> size_t {
          auto *body = static_cast<std::string *>(userdata);
          body->append(data, nmemb);
          return nmemb;
        });
    curl_easy_setopt(curl_handle_, CURLOPT_WRITEDATA, &response_body);

    const auto perform_result = curl_easy_perform(curl_handle_);
    long http_status = 0;
    if (perform_result == CURLE_OK) {
      curl_easy_getinfo(curl_handle_, CURLINFO_RESPONSE_CODE, &http_status);
    }

    curl_slist_free_all(headers);

    if (perform_result == CURLE_OK && http_status >= 200 && http_status < 300) {
      ++successful_posts_;
      return;
    }

    const bool retryable_http_error = http_status >= 500 && http_status <= 599;
    const bool retryable_transport_error = perform_result != CURLE_OK;
    const bool should_retry =
        attempt < kMaxAttempts &&
        (retryable_transport_error || retryable_http_error);

    if (should_retry) {
      if (perform_result != CURLE_OK) {
        RCLCPP_WARN(dynamicMapLogger(),
                    "Dynamic map export transport failure on attempt %d/%d: %s",
                    attempt, kMaxAttempts, curl_easy_strerror(perform_result));
      } else {
        RCLCPP_WARN(dynamicMapLogger(),
                    "Dynamic map export HTTP %ld on attempt %d/%d", http_status,
                    attempt, kMaxAttempts);
      }

      response_body.clear();
      std::this_thread::sleep_for(retry_delay);
      retry_delay = std::min(retry_delay * 2, kMaxRetryDelay);
      continue;
    }

    if (perform_result != CURLE_OK) {
      RCLCPP_WARN(dynamicMapLogger(),
                  "Dynamic map export dropped after %d attempts: %s", attempt,
                  curl_easy_strerror(perform_result));
    } else {
      // Truncate response body for logging
      const std::string truncated_body =
          response_body.size() > 500
              ? response_body.substr(0, 500) + "...(truncated)"
              : response_body;
      RCLCPP_WARN(
          dynamicMapLogger(),
          "Dynamic map export dropped with HTTP %ld after %d attempt(s). "
          "Response: %s",
          http_status, attempt, truncated_body.c_str());
    }
    ++failed_posts_;
    ++kafka_write_failures_;
    return;
  }
}

std::string DynamicMapHttpClient::toJson(const StateSnapshot &snapshot) {
  nlohmann::json entity_states = nlohmann::json::array();
  for (const auto &entity_state : snapshot.entity_states) {
    entity_states.push_back(nlohmann::json{
        {"entity_id", entity_state.entity_id},
        {"entity_role", entity_state.entity_role},
        {"lanelet_id", entity_state.has_lanelet_id
                           ? nlohmann::json(entity_state.lanelet_id)
                           : nlohmann::json(nullptr)},
        {"on_lane", entity_state.on_lane},
        {"route_progress", entity_state.route_progress},
        {"pose",
         {{"position", toJsonVector3(entity_state.pose.position)},
          {"orientation", toJsonQuaternion(entity_state.pose.orientation)}}},
        {"twist",
         {{"linear", toJsonVector3(entity_state.twist.linear)},
          {"angular", toJsonVector3(entity_state.twist.angular)}}},
        {"acceleration",
         {{"linear", toJsonVector3(entity_state.acceleration.linear)},
          {"angular", toJsonVector3(entity_state.acceleration.angular)}}},
        {"bounding_box",
         {{"dimensions", toJsonVector3(entity_state.bounding_box.dimensions)}}},
        {"published_at_unix_ms", entity_state.published_at_unix_ms},
    });
  }

  nlohmann::json traffic_light_states = nlohmann::json::array();
  for (const auto &traffic_light_state : snapshot.traffic_light_states) {
    traffic_light_states.push_back(nlohmann::json{
        {"signal_id", traffic_light_state.signal_id},
        {"way_id", traffic_light_state.way_id},
        {"relation_ids", traffic_light_state.relation_ids},
        {"color", traffic_light_state.color},
        {"state_string", traffic_light_state.state_string},
        {"last_seen_sim_time", traffic_light_state.last_seen_sim_time},
    });
  }

  return nlohmann::json{
      {"schema_version", snapshot.schema_version},
      {"run_id", snapshot.run_id},
      {"simulation_time", snapshot.simulation_time},
      {"entity_states", entity_states},
      {"traffic_light_states", traffic_light_states},
  }
      .dump();
}

std::string DynamicMapHttpClient::makeEndpointUrl(const std::string &base_url) {
  if (base_url.empty()) {
    return std::string(kSs2StateEndpoint);
  }

  if (base_url.size() >= std::char_traits<char>::length(kSs2StateEndpoint) &&
      base_url.compare(base_url.size() -
                           std::char_traits<char>::length(kSs2StateEndpoint),
                       std::char_traits<char>::length(kSs2StateEndpoint),
                       kSs2StateEndpoint) == 0) {
    return base_url;
  }

  if (base_url.back() == '/') {
    return base_url.substr(0, base_url.size() - 1) + kSs2StateEndpoint;
  }

  return base_url + kSs2StateEndpoint;
}

DynamicMapStateExporter::DynamicMapStateExporter(
    rclcpp_lifecycle::LifecycleNode *node, const std::string &broker_url,
    size_t max_queue_size)
    : logger_(node ? node->get_logger().get_child("dynamic_map_exporter")
                   : dynamicMapLogger()) {
  if (!node) {
    RCLCPP_ERROR(logger_, "DynamicMapStateExporter requires a valid node");
    return;
  }

  if (!node->has_parameter("scenic_dynamic_map_run_id")) {
    node->declare_parameter<std::string>("scenic_dynamic_map_run_id", "");
  }
  run_id_ = node->get_parameter("scenic_dynamic_map_run_id").as_string();

  if (run_id_.empty()) {
    RCLCPP_WARN(logger_,
                "scenic_dynamic_map_run_id is empty. Dynamic map exporter "
                "disabled.");
    return;
  }

  http_client_ =
      std::make_unique<DynamicMapHttpClient>(broker_url, max_queue_size);
}

void DynamicMapStateExporter::onNpcStatesUpdated(
    const std::vector<EntityStateSnapshot> &entity_states,
    const std::vector<TrafficLightStateSnapshot> &traffic_light_states,
    double simulation_time) {
  if (!is_enabled()) {
    return;
  }

  http_client_->enqueue(
      buildSnapshot(entity_states, traffic_light_states, simulation_time));
  logTransportStatsIfNeeded();
}

bool DynamicMapStateExporter::is_enabled() const {
  return !run_id_.empty() && static_cast<bool>(http_client_);
}

void DynamicMapStateExporter::logTransportStatsIfNeeded() {
  if (!http_client_) {
    return;
  }

  const auto success_count = http_client_->successful_posts();
  const auto failure_count = http_client_->failed_posts();

  if (success_count > 0 && last_logged_success_count_ == 0) {
    RCLCPP_INFO(
        logger_,
        "Dynamic map exporter posted the first /v1/admin/ss2-state snapshot "
        "for run_id=%s (successful_posts=%llu, failed_posts=%llu).",
        run_id_.c_str(), static_cast<unsigned long long>(success_count),
        static_cast<unsigned long long>(failure_count));
  }

  if (failure_count > last_logged_failure_count_) {
    RCLCPP_WARN(logger_,
                "Dynamic map exporter counters: successful_posts=%llu, "
                "failed_posts=%llu.",
                static_cast<unsigned long long>(success_count),
                static_cast<unsigned long long>(failure_count));
  }

  if (success_count / kSuccessSummaryPeriod >
      last_logged_success_count_ / kSuccessSummaryPeriod) {
    RCLCPP_INFO(logger_,
                "Dynamic map exporter counters: successful_posts=%llu, "
                "failed_posts=%llu.",
                static_cast<unsigned long long>(success_count),
                static_cast<unsigned long long>(failure_count));
  }

  last_logged_success_count_ =
      std::max(last_logged_success_count_, success_count);
  last_logged_failure_count_ =
      std::max(last_logged_failure_count_, failure_count);
}

StateSnapshot DynamicMapStateExporter::buildSnapshot(
    const std::vector<EntityStateSnapshot> &entity_states,
    const std::vector<TrafficLightStateSnapshot> &traffic_light_states,
    double simulation_time) const {
  StateSnapshot snapshot;
  snapshot.run_id = run_id_;
  snapshot.simulation_time = simulation_time;
  snapshot.traffic_light_states = traffic_light_states;

  const auto now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                          std::chrono::system_clock::now().time_since_epoch())
                          .count();

  snapshot.entity_states.reserve(entity_states.size());
  for (const auto &entity_state : entity_states) {
    auto stamped_entity_state = entity_state;
    stamped_entity_state.published_at_unix_ms = now_ms;
    snapshot.entity_states.push_back(std::move(stamped_entity_state));
  }

  return snapshot;
}

} // namespace scenic_interpreter
