#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Copyright 2020 TIER IV, Inc. All rights reserved.
# Copyright 2024 Scenic Interpreter Authors. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Scenic Test Runner Launch File.

This launch file starts all required nodes for running Scenic scenarios
with ScenarioSimulator v2, AWSIM, and Autoware.

Usage:
    ros2 launch scenic_interpreter scenic_test_runner.launch.py

Nodes launched:
    - scenic_interpreter_node: Receives Scenic commands via ZMQ (port 5556)
    - simple_sensor_simulator_node: AWSIM communication (port 8080)
    - visualization_node: Traffic simulator visualization
    - rviz2: (optional) RViz visualization

Note: Scenic (Python) should be started separately after this launch.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, LifecycleNode
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.events.lifecycle import ChangeState
import lifecycle_msgs.msg

from pathlib import Path


def as_bool(value):
    """Parse a launch configuration value as bool."""
    return str(value).strip().lower() in {"1", "true", "yes", "on"}


def architecture_types():
    """Supported Autoware architecture types."""
    return ["awf/universe/20230906", "awf/universe/20240605", "awf/universe/20250130"]


def default_autoware_launch_package_of(architecture_type):
    """Get default Autoware launch package for architecture type."""
    if architecture_type not in architecture_types():
        raise KeyError(
            f"architecture_type := {architecture_type} is not supported. "
            f"Choose one of {architecture_types()}."
        )
    return {
        "awf/universe/20230906": "autoware_launch",
        "awf/universe/20240605": "autoware_launch",
        "awf/universe/20250130": "autoware_launch",
    }[architecture_type]


def default_autoware_launch_file_of(architecture_type):
    """Get default Autoware launch file for architecture type."""
    if architecture_type not in architecture_types():
        raise KeyError(
            f"architecture_type := {architecture_type} is not supported. "
            f"Choose one of {architecture_types()}."
        )
    return {
        "awf/universe/20230906": "e2e_simulator.launch.xml",
        "awf/universe/20240605": "e2e_simulator.launch.xml",
        "awf/universe/20250130": "e2e_simulator.launch.xml",
    }[architecture_type]


def default_rviz_config_file():
    """Get default RViz configuration file path."""
    return Path(get_package_share_directory("traffic_simulator")) / "config/scenario_simulator_v2.rviz"


def default_map_path():
    """Get default map path."""
    return Path("/home/shun-lab/autoware_map/Shinjuku-Map/map")


def launch_setup(context, *args, **kwargs):
    """Set up launch configuration and nodes."""
    # fmt: off
    # Autoware configuration
    architecture_type                   = LaunchConfiguration("architecture_type",                      default="awf/universe/20250130")
    autoware_launch_file                = LaunchConfiguration("autoware_launch_file",                   default=default_autoware_launch_file_of(architecture_type.perform(context)))
    autoware_launch_package             = LaunchConfiguration("autoware_launch_package",                default=default_autoware_launch_package_of(architecture_type.perform(context)))
    
    # Simulation parameters
    consider_acceleration_by_road_slope = LaunchConfiguration("consider_acceleration_by_road_slope",    default=False)
    consider_pose_by_road_slope         = LaunchConfiguration("consider_pose_by_road_slope",            default=True)
    global_frame_rate                   = LaunchConfiguration("global_frame_rate",                      default=30.0)
    global_real_time_factor             = LaunchConfiguration("global_real_time_factor",                default=1.0)
    initialize_duration                 = LaunchConfiguration("initialize_duration",                    default=120)
    
    # Launch options
    launch_autoware                     = LaunchConfiguration("launch_autoware",                        default=True)
    launch_rviz                         = LaunchConfiguration("launch_rviz",                            default=False)
    launch_simple_sensor_simulator      = LaunchConfiguration("launch_simple_sensor_simulator",         default=False)
    
    # Scenic interpreter configuration
    scenic_bridge_port                  = LaunchConfiguration("scenic_bridge_port",                     default=5556)
    scenic_bridge_admin_port            = LaunchConfiguration("scenic_bridge_admin_port",               default=5557)
    scenic_bridge_address               = LaunchConfiguration("scenic_bridge_address",                  default="0.0.0.0")
    scenic_dynamic_map_broker_url       = LaunchConfiguration("scenic_dynamic_map_broker_url",         default="http://127.0.0.1:5563")
    scenic_dynamic_map_query_url        = LaunchConfiguration("scenic_dynamic_map_query_url",          default="http://127.0.0.1:5561")
    scenic_dynamic_map_run_id           = LaunchConfiguration("scenic_dynamic_map_run_id",             default="")
    scenic_dynamic_map_v2x_mode         = LaunchConfiguration("scenic_dynamic_map_v2x_mode",           default="observe_only")
    scenic_dynamic_map_external_object_stale_ms = LaunchConfiguration("scenic_dynamic_map_external_object_stale_ms", default=100)
    enable_traffic_signal_arbiter       = LaunchConfiguration("enable_traffic_signal_arbiter",         default=False)
    scenic_internal_objects_topic       = LaunchConfiguration("scenic_internal_objects_topic",         default="/perception/object_recognition/objects")
    scenic_external_objects_topic       = LaunchConfiguration("scenic_external_objects_topic",         default="/external/v2x/objects")
    scenic_fused_objects_topic          = LaunchConfiguration("scenic_fused_objects_topic",            default="/perception/object_recognition/objects_fused")
    scenic_external_traffic_signals_topic = LaunchConfiguration("scenic_external_traffic_signals_topic", default="/perception/traffic_light_recognition/external/traffic_signals")
    scenic_disabled_traffic_signals_topic = LaunchConfiguration("scenic_disabled_traffic_signals_topic", default="/scenic/v2x/traffic_signals_disabled")
    planning_input_objects_topic        = LaunchConfiguration("planning_input_objects_topic",          default="")
    control_input_objects_topic         = LaunchConfiguration("control_input_objects_topic",           default="")
    
    # Other parameters
    pedestrian_ignore_see_around        = LaunchConfiguration("pedestrian_ignore_see_around",           default="blind")
    port                                = LaunchConfiguration("port",                                   default=8080)  # AWSIM port
    rviz_config                         = LaunchConfiguration("rviz_config",                            default=default_rviz_config_file())
    sensor_model                        = LaunchConfiguration("sensor_model",                           default="")
    sigterm_timeout                     = LaunchConfiguration("sigterm_timeout",                        default=20)
    simulate_localization               = LaunchConfiguration("simulate_localization",                  default=True)
    use_custom_centerline               = LaunchConfiguration("use_custom_centerline",                  default=True)
    use_sim_time                        = LaunchConfiguration("use_sim_time",                           default=False)
    vehicle_model                       = LaunchConfiguration("vehicle_model",                          default="")
    vehicle_id                          = LaunchConfiguration("vehicle_id",                             default="default")
    initialize_localization             = LaunchConfiguration("initialize_localization",                default=10)
    map_path                            = LaunchConfiguration("map_path",                               default=default_map_path())
    lanelet2_map_file                   = LaunchConfiguration("lanelet2_map_file",                      default="lanelet2_map.osm")
    pointcloud_map_file                 = LaunchConfiguration("pointcloud_map_file",                    default="pointcloud_map.pcd")
    # fmt: on

    v2x_mode_value = scenic_dynamic_map_v2x_mode.perform(context)
    internal_objects_topic_value = scenic_internal_objects_topic.perform(context)
    fused_objects_topic_value = scenic_fused_objects_topic.perform(context)
    planning_input_objects_topic_value = planning_input_objects_topic.perform(context)
    control_input_objects_topic_value = control_input_objects_topic.perform(context)

    effective_planning_input_objects_topic = (
        planning_input_objects_topic_value
        if planning_input_objects_topic_value
        else fused_objects_topic_value if v2x_mode_value == "on"
        else internal_objects_topic_value
    )
    effective_control_input_objects_topic = (
        control_input_objects_topic_value
        if control_input_objects_topic_value
        else fused_objects_topic_value if v2x_mode_value == "on"
        else internal_objects_topic_value
    )
    effective_external_traffic_signals_topic = (
        scenic_external_traffic_signals_topic.perform(context)
        if as_bool(enable_traffic_signal_arbiter.perform(context)) and v2x_mode_value == "on"
        else scenic_disabled_traffic_signals_topic.perform(context)
    )

    # Print configuration for debugging
    print("=" * 60)
    print("Scenic Test Runner Configuration")
    print("=" * 60)
    print(f"architecture_type             := {architecture_type.perform(context)}")
    print(f"autoware_launch_file          := {autoware_launch_file.perform(context)}")
    print(f"autoware_launch_package       := {autoware_launch_package.perform(context)}")
    print(f"global_frame_rate             := {global_frame_rate.perform(context)}")
    print(f"global_real_time_factor       := {global_real_time_factor.perform(context)}")
    print(f"launch_autoware               := {launch_autoware.perform(context)}")
    print(f"launch_rviz                   := {launch_rviz.perform(context)}")
    print(f"launch_simple_sensor_simulator:= {launch_simple_sensor_simulator.perform(context)}")
    print(f"scenic_bridge_port            := {scenic_bridge_port.perform(context)}")
    print(f"scenic_bridge_admin_port      := {scenic_bridge_admin_port.perform(context)}")
    print(f"scenic_bridge_address         := {scenic_bridge_address.perform(context)}")
    print(f"scenic_dynamic_map_broker_url := {scenic_dynamic_map_broker_url.perform(context)}")
    print(f"scenic_dynamic_map_query_url  := {scenic_dynamic_map_query_url.perform(context)}")
    print(f"scenic_dynamic_map_run_id     := {scenic_dynamic_map_run_id.perform(context)}")
    print(f"scenic_dynamic_map_v2x_mode   := {v2x_mode_value}")
    print(
        "effective planning objects    := "
        f"{effective_planning_input_objects_topic}"
    )
    print(
        "effective control objects     := "
        f"{effective_control_input_objects_topic}"
    )
    print(
        "effective ext traffic topic   := "
        f"{effective_external_traffic_signals_topic}"
    )
    print(f"port (AWSIM)                  := {port.perform(context)}")
    print(f"vehicle_model                 := {vehicle_model.perform(context)}")
    print(f"sensor_model                  := {sensor_model.perform(context)}")
    print(f"sigterm_timeout              := {sigterm_timeout.perform(context)}")
    print(f"map_path                      := {map_path.perform(context)}")
    print(f"lanelet2_map_file             := {lanelet2_map_file.perform(context)}")
    print(f"pointcloud_map_file           := {pointcloud_map_file.perform(context)}")
    print(f"simulate_localization         := {simulate_localization.perform(context)}")
    print("=" * 60)

    def make_parameters():
        """Create parameter list for nodes."""
        parameters = [
            {"architecture_type": architecture_type},
            {"autoware_launch_file": autoware_launch_file},
            {"autoware_launch_package": autoware_launch_package},
            {"consider_acceleration_by_road_slope": consider_acceleration_by_road_slope},
            {"consider_pose_by_road_slope": consider_pose_by_road_slope},
            {"initialize_duration": initialize_duration},
            {"launch_autoware": launch_autoware},
            {"pedestrian_ignore_see_around": pedestrian_ignore_see_around},
            {"port": port},
            {"sensor_model": sensor_model},
            {"sigterm_timeout": sigterm_timeout},
            {"simulate_localization": simulate_localization},
            {"use_custom_centerline": use_custom_centerline},
            {"use_sim_time": use_sim_time},
            {"vehicle_model": vehicle_model},
            {"vehicle_id": vehicle_id},
            {"initialize_localization": initialize_localization},
            {"map_path": map_path},
            {"lanelet2_map_file": lanelet2_map_file},
            {"pointcloud_map_file": pointcloud_map_file},
        ]

        # Add vehicle parameters if vehicle_model is specified
        if vehicle_model_name := vehicle_model.perform(context):
            try:
                description = get_package_share_directory(vehicle_model_name + "_description")
                parameters.append(description + "/config/vehicle_info.param.yaml")
                parameters.append(description + "/config/simulator_model.param.yaml")
            except Exception:
                pass

        # Add prefixed autoware parameters
        prefixed = [
            item[0][9:] + ':=' + item[1] 
            for item in context.launch_configurations.items() 
            if item[0][:9] == 'autoware.'
        ]

        def append_prefixed_if_missing(argument_name, argument_value):
            prefix = argument_name + ":="
            if not any(item.startswith(prefix) for item in prefixed):
                prefixed.append(f"{argument_name}:={argument_value}")

        append_prefixed_if_missing(
            "planning_input_objects_topic_name",
            effective_planning_input_objects_topic,
        )
        append_prefixed_if_missing(
            "control_input_objects_topic_name",
            effective_control_input_objects_topic,
        )
        
        # [FIX] Force launch_driver to false to prevent Nebula/Velodyne driver errors in AWSIM environment
        # Real sensor drivers should not be launched when using generic sensor kit with AWSIM.
        if not any(p.startswith("launch_driver:=") for p in prefixed):
            prefixed.append("launch_driver:=false")

        if prefixed:
            parameters.append({"autoware.": prefixed})

        return parameters

    def make_agnocast_additional_environment():
        """Create additional environment for agnocast if enabled."""
        if os.getenv('ENABLE_AGNOCAST', '') == '1':
            return {
                'LD_PRELOAD': f"/opt/ros/{os.environ['ROS_DISTRO']}/lib/libagnocast_heaphook.so:{os.getenv('LD_PRELOAD', '')}",
                'AGNOCAST_MEMPOOL_SIZE': '134217728',
            }
        return {}

    # ===== Define nodes =====
    
    # Simple Sensor Simulator (AWSIM Communication)
    simple_sensor_simulator_node = Node(
        package="simple_sensor_simulator",
        executable="simple_sensor_simulator_node",
        namespace="simulation",
        output="screen",
        parameters=make_parameters(),
        condition=IfCondition(launch_simple_sensor_simulator),
        additional_env=make_agnocast_additional_environment(),
    )
    
    # Scenic Interpreter (Lifecycle Node)
    scenic_interpreter_node = LifecycleNode(
        package="scenic_interpreter",
        executable="scenic_interpreter_node",
        namespace="simulation",
        name="scenic_interpreter",
        output="screen",
        parameters=make_parameters() + [
            # Scenic-specific parameters
            {"scenic_bridge_port": int(scenic_bridge_port.perform(context))},
            {"scenic_bridge_admin_port": int(scenic_bridge_admin_port.perform(context))},
            {"scenic_bridge_address": scenic_bridge_address.perform(context)},
            {"scenic_dynamic_map_broker_url": scenic_dynamic_map_broker_url.perform(context)},
            {"scenic_dynamic_map_run_id": scenic_dynamic_map_run_id.perform(context)},
            # Override port for AWSIM connection (default 8080)
            {"port": int(port.perform(context))},
            # Add rviz_config for EgoEntity
            {"rviz_config": str(rviz_config.perform(context))},
        ],
    )

    # Current Autoware perception launch already starts traffic_light_arbiter.
    # Wire the bridge output into its external input topic instead of launching
    # a duplicate arbiter process here.
    scenic_v2x_bridge_node = Node(
        package="scenic_interpreter",
        executable="scenic_v2x_bridge_node",
        name="scenic_v2x_bridge_node",
        output="screen",
        parameters=[
            {
                "scenic_dynamic_map_run_id": scenic_dynamic_map_run_id.perform(context),
                "scenic_dynamic_map_query_url": scenic_dynamic_map_query_url.perform(context),
                "scenic_dynamic_map_v2x_mode": v2x_mode_value,
            }
        ],
        remappings=[
            ("/external/v2x/objects", scenic_external_objects_topic.perform(context)),
            ("/external/traffic_signals", effective_external_traffic_signals_topic),
        ],
    )

    scenic_v2x_object_merger_node = Node(
        package="scenic_interpreter",
        executable="scenic_v2x_object_merger_node",
        name="scenic_v2x_object_merger_node",
        output="screen",
        parameters=[
            {
                "scenic_dynamic_map_v2x_mode": v2x_mode_value,
                "scenic_dynamic_map_external_object_stale_ms": int(
                    scenic_dynamic_map_external_object_stale_ms.perform(context)
                ),
            }
        ],
        remappings=[
            (
                "/perception/object_recognition/objects",
                internal_objects_topic_value,
            ),
            (
                "/external/v2x/objects",
                scenic_external_objects_topic.perform(context),
            ),
            (
                "/perception/object_recognition/objects_fused",
                fused_objects_topic_value,
            ),
        ],
    )
    
    # Auto-configure scenic_interpreter after it starts
    configure_event = RegisterEventHandler(
        OnProcessStart(
            target_action=scenic_interpreter_node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=lambda node: node == scenic_interpreter_node,
                        transition_id=lifecycle_msgs.msg.Transition.TRANSITION_CONFIGURE,
                    )
                )
            ]
        )
    )
    
    # Auto-activate after configure (triggered by timer to allow configure to complete)
    activate_event = TimerAction(
        period=2.0,  # Wait for configure to complete
        actions=[
            EmitEvent(
                event=ChangeState(
                    lifecycle_node_matcher=lambda node: node == scenic_interpreter_node,
                    transition_id=lifecycle_msgs.msg.Transition.TRANSITION_ACTIVATE,
                )
            )
        ]
    )
    
    # Visualization node
    visualization_node = Node(
        package="traffic_simulator",
        executable="visualization_node",
        namespace="simulation",
        name="visualizer",
        output="screen",
    )
    
    # RViz (Optional)
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output={"stderr": "log", "stdout": "log"},
        condition=IfCondition(launch_rviz),
        arguments=["-d", str(default_rviz_config_file())],
    )

    # ===== Build result list =====
    result = [
        # Launch Arguments
        DeclareLaunchArgument("architecture_type",                   default_value=architecture_type),
        DeclareLaunchArgument("autoware_launch_file",                default_value=autoware_launch_file),
        DeclareLaunchArgument("autoware_launch_package",             default_value=autoware_launch_package),
        DeclareLaunchArgument("consider_acceleration_by_road_slope", default_value=consider_acceleration_by_road_slope),
        DeclareLaunchArgument("consider_pose_by_road_slope",         default_value=consider_pose_by_road_slope),
        DeclareLaunchArgument("global_frame_rate",                   default_value=global_frame_rate),
        DeclareLaunchArgument("global_real_time_factor",             default_value=global_real_time_factor),
        DeclareLaunchArgument("launch_autoware",                     default_value=launch_autoware),
        DeclareLaunchArgument("launch_rviz",                         default_value=launch_rviz),
        DeclareLaunchArgument("launch_simple_sensor_simulator",      default_value=launch_simple_sensor_simulator),
        DeclareLaunchArgument("scenic_bridge_port",                  default_value=scenic_bridge_port),
        DeclareLaunchArgument("scenic_bridge_admin_port",            default_value=scenic_bridge_admin_port),
        DeclareLaunchArgument("scenic_bridge_address",               default_value=scenic_bridge_address),
        DeclareLaunchArgument("scenic_dynamic_map_broker_url",       default_value=scenic_dynamic_map_broker_url),
        DeclareLaunchArgument("scenic_dynamic_map_query_url",        default_value=scenic_dynamic_map_query_url),
        DeclareLaunchArgument("scenic_dynamic_map_run_id",           default_value=scenic_dynamic_map_run_id),
        DeclareLaunchArgument("scenic_dynamic_map_v2x_mode",         default_value=scenic_dynamic_map_v2x_mode),
        DeclareLaunchArgument(
            "scenic_dynamic_map_external_object_stale_ms",
            default_value=scenic_dynamic_map_external_object_stale_ms,
        ),
        DeclareLaunchArgument(
            "enable_traffic_signal_arbiter",
            default_value=enable_traffic_signal_arbiter,
        ),
        DeclareLaunchArgument(
            "scenic_internal_objects_topic",
            default_value=scenic_internal_objects_topic,
        ),
        DeclareLaunchArgument(
            "scenic_external_objects_topic",
            default_value=scenic_external_objects_topic,
        ),
        DeclareLaunchArgument(
            "scenic_fused_objects_topic",
            default_value=scenic_fused_objects_topic,
        ),
        DeclareLaunchArgument(
            "scenic_external_traffic_signals_topic",
            default_value=scenic_external_traffic_signals_topic,
        ),
        DeclareLaunchArgument(
            "scenic_disabled_traffic_signals_topic",
            default_value=scenic_disabled_traffic_signals_topic,
        ),
        DeclareLaunchArgument(
            "planning_input_objects_topic",
            default_value=planning_input_objects_topic,
        ),
        DeclareLaunchArgument(
            "control_input_objects_topic",
            default_value=control_input_objects_topic,
        ),
        DeclareLaunchArgument("rviz_config",                         default_value=rviz_config),
        DeclareLaunchArgument("sensor_model",                        default_value=sensor_model),
        DeclareLaunchArgument("sigterm_timeout",                     default_value=sigterm_timeout),
        DeclareLaunchArgument("simulate_localization",               default_value=simulate_localization),
        DeclareLaunchArgument("use_custom_centerline",               default_value=use_custom_centerline),
        DeclareLaunchArgument("use_sim_time",                        default_value=use_sim_time),
        DeclareLaunchArgument("vehicle_model",                       default_value=vehicle_model),
        DeclareLaunchArgument("initialize_localization",             default_value=initialize_localization),
        DeclareLaunchArgument("map_path",                            default_value=map_path),
        DeclareLaunchArgument("lanelet2_map_file",                   default_value=lanelet2_map_file),
        DeclareLaunchArgument("pointcloud_map_file",                 default_value=pointcloud_map_file),
        
        # Nodes
        simple_sensor_simulator_node,
        scenic_interpreter_node,
        scenic_v2x_bridge_node,
        scenic_v2x_object_merger_node,
        configure_event,
        activate_event,
        visualization_node,
        rviz_node,
    ]
    
    return result


def generate_launch_description():
    """Generate the launch description."""
    return LaunchDescription([OpaqueFunction(function=launch_setup)])
