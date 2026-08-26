#ifndef SCENIC_INTERPRETER__DYNAMIC_MAP_STATE_EXPORTER_HPP_
#define SCENIC_INTERPRETER__DYNAMIC_MAP_STATE_EXPORTER_HPP_

#include <rclcpp/logger.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <scenic_interpreter/dynamic_map_http_client.hpp>

#include <memory>
#include <string>
#include <vector>

namespace scenic_interpreter {

class DynamicMapStateExporter {
public:
  explicit DynamicMapStateExporter(rclcpp_lifecycle::LifecycleNode *node,
                                   const std::string &broker_url,
                                   size_t max_queue_size = 256);

  void onNpcStatesUpdated(
      const std::vector<EntityStateSnapshot> &entity_states,
      const std::vector<TrafficLightStateSnapshot> &traffic_light_states,
      double simulation_time);

  bool is_enabled() const;

private:
  StateSnapshot buildSnapshot(
      const std::vector<EntityStateSnapshot> &entity_states,
      const std::vector<TrafficLightStateSnapshot> &traffic_light_states,
      double simulation_time) const;
  void logTransportStatsIfNeeded();

  std::string run_id_;
  std::unique_ptr<DynamicMapHttpClient> http_client_;
  rclcpp::Logger logger_;
  uint64_t last_logged_success_count_{0};
  uint64_t last_logged_failure_count_{0};
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__DYNAMIC_MAP_STATE_EXPORTER_HPP_
