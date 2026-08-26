#ifndef SCENIC_INTERPRETER__DYNAMIC_MAP_TYPES_HPP_
#define SCENIC_INTERPRETER__DYNAMIC_MAP_TYPES_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace scenic_interpreter {

struct Vector3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Quaternion {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double w{1.0};
};

struct Pose {
  Vector3 position;
  Quaternion orientation;
};

struct Twist {
  Vector3 linear;
  Vector3 angular;
};

struct Acceleration {
  Vector3 linear;
  Vector3 angular;
};

struct BoundingBox {
  Vector3 dimensions;
};

struct EntityStateSnapshot {
  std::string entity_id;
  std::string entity_role;
  int64_t lanelet_id{-1};
  bool has_lanelet_id{false};
  bool on_lane{false};
  double route_progress{-1.0};
  Pose pose;
  Twist twist;
  Acceleration acceleration;
  BoundingBox bounding_box;
  int64_t published_at_unix_ms{0};
};

struct TrafficLightStateSnapshot {
  std::string signal_id;
  int64_t way_id{0};
  std::vector<int64_t> relation_ids;
  std::string color{"unknown"};
  std::string state_string;
  double last_seen_sim_time{0.0};
};

struct StateSnapshot {
  std::string schema_version{"1.0"};
  std::string run_id;
  double simulation_time{0.0};
  std::vector<EntityStateSnapshot> entity_states;
  std::vector<TrafficLightStateSnapshot> traffic_light_states;
};

} // namespace scenic_interpreter

#endif // SCENIC_INTERPRETER__DYNAMIC_MAP_TYPES_HPP_
