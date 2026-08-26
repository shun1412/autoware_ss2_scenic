cmake_minimum_required(VERSION 3.14)
project(scenic_interpreter)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(autoware_adapi_v1_msgs REQUIRED)
find_package(autoware_internal_msgs REQUIRED)
find_package(autoware_internal_planning_msgs REQUIRED)
find_package(autoware_perception_msgs REQUIRED)
find_package(autoware_planning_msgs REQUIRED)
find_package(CURL REQUIRED)
find_package(libcurl_vendor REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(traffic_simulator REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(traffic_simulator_msgs REQUIRED)
find_package(Protobuf REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(ZMQ REQUIRED libzmq)

# Find cppzmq (header-only)
find_path(CPPZMQ_INCLUDE_DIR zmq.hpp
  HINTS /usr/include /usr/local/include
)

# Protobuf generation
set(PROTO_FILES proto/scenic_api_schema.proto)
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTO_FILES})

set(
  SCENIC_SCHEMA_VERSION_FILE
  "${CMAKE_CURRENT_SOURCE_DIR}/../../../../../../Scenic/src/scenic/simulators/scenario_simulator/bridge/proto/scenic_api_schema.version"
)
if(NOT EXISTS "${SCENIC_SCHEMA_VERSION_FILE}")
  message(FATAL_ERROR "Missing schema version file: ${SCENIC_SCHEMA_VERSION_FILE}")
endif()
file(READ "${SCENIC_SCHEMA_VERSION_FILE}" SCENIC_API_SCHEMA_VERSION_RAW)
string(STRIP "${SCENIC_API_SCHEMA_VERSION_RAW}" SCENIC_API_SCHEMA_VERSION)
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/scenic_interpreter")
configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/include/scenic_interpreter/scenic_api_schema_version.hpp.in
  ${CMAKE_CURRENT_BINARY_DIR}/scenic_interpreter/scenic_api_schema_version.hpp
  @ONLY
)

# Library
add_library(${PROJECT_NAME}_lib SHARED
  src/scenic_dynamic_map_state_exporter.cpp
  src/ego_route_progress_tracker.cpp
  src/scenic_interpreter.cpp
  src/scenic_v2x_bridge_node.cpp
  src/scenic_v2x_object_merger_node.cpp
  src/scenic_bridge.cpp
  src/scenic_message_converter.cpp
  ${PROTO_SRCS}
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
  $<INSTALL_INTERFACE:include>
  ${ZMQ_INCLUDE_DIRS}
  ${CPPZMQ_INCLUDE_DIR}
  ${Protobuf_INCLUDE_DIRS}
)

target_link_libraries(${PROJECT_NAME}_lib
  CURL::libcurl
  nlohmann_json::nlohmann_json
  ${Protobuf_LIBRARIES}
  ${ZMQ_LIBRARIES}
)

ament_target_dependencies(${PROJECT_NAME}_lib
  autoware_adapi_v1_msgs
  autoware_internal_msgs
  autoware_internal_planning_msgs
  autoware_perception_msgs
  autoware_planning_msgs
  rclcpp
  rclcpp_lifecycle
  rosgraph_msgs
  traffic_simulator
  geometry_msgs
  nav_msgs
  tf2_ros
  traffic_simulator_msgs
)

# Node executable
add_executable(scenic_interpreter_node src/scenic_interpreter_node.cpp)
target_link_libraries(scenic_interpreter_node ${PROJECT_NAME}_lib)
add_executable(scenic_v2x_bridge_node src/scenic_v2x_bridge_node_main.cpp)
target_link_libraries(scenic_v2x_bridge_node
  ${PROJECT_NAME}_lib
  ${autoware_perception_msgs_TARGETS}
  autoware_perception_msgs::autoware_perception_msgs__rosidl_typesupport_introspection_cpp
)
add_executable(scenic_v2x_object_merger_node
  src/scenic_v2x_object_merger_node_main.cpp
)
target_link_libraries(scenic_v2x_object_merger_node
  ${PROJECT_NAME}_lib
)

# Install
install(TARGETS scenic_interpreter_node scenic_v2x_bridge_node
  scenic_v2x_object_merger_node ${PROJECT_NAME}_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)
install(
  FILES ${CMAKE_CURRENT_BINARY_DIR}/scenic_interpreter/scenic_api_schema_version.hpp
  DESTINATION include/scenic_interpreter
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  
  find_package(ament_cmake_gtest REQUIRED)
  
  # Message converter unit tests
  ament_add_gtest(test_scenic_message_converter
    test/test_scenic_message_converter.cpp
  )
  target_link_libraries(test_scenic_message_converter
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_ego_route_progress_tracker
    test/test_ego_route_progress_tracker.cpp
  )
  target_link_libraries(test_ego_route_progress_tracker
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_despawn_entity_logic
    test/test_despawn_entity_logic.cpp
  )
  target_link_libraries(test_despawn_entity_logic
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_reset_simulation_session_logic
    test/test_reset_simulation_session_logic.cpp
  )
  target_link_libraries(test_reset_simulation_session_logic
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_engage_transition_logic
    test/test_engage_transition_logic.cpp
  )
  target_link_libraries(test_engage_transition_logic
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_dynamic_map_state_exporter
    test/test_dynamic_map_state_exporter.cpp
  )
  target_link_libraries(test_dynamic_map_state_exporter
    ${PROJECT_NAME}_lib
  )

  ament_add_gtest(test_scenic_v2x_bridge_node
    test/test_scenic_v2x_bridge_node.cpp
  )
  target_link_libraries(test_scenic_v2x_bridge_node
    ${PROJECT_NAME}_lib
    ${autoware_perception_msgs_TARGETS}
    autoware_perception_msgs::autoware_perception_msgs__rosidl_typesupport_introspection_cpp
    ${CMAKE_DL_LIBS}
  )

  ament_add_gtest(test_scenic_v2x_object_merger_node
    test/test_scenic_v2x_object_merger_node.cpp
  )
  target_link_libraries(test_scenic_v2x_object_merger_node
    ${PROJECT_NAME}_lib
    ${autoware_perception_msgs_TARGETS}
    autoware_perception_msgs::autoware_perception_msgs__rosidl_typesupport_introspection_cpp
    ${CMAKE_DL_LIBS}
  )
endif()

ament_package()
