# Copyright 2025 Shun Lab. All rights reserved.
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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.events.lifecycle import ChangeState
import lifecycle_msgs.msg


def generate_launch_description():
    """Generate launch description for scenic_interpreter."""
    scenic_dynamic_map_broker_url = LaunchConfiguration(
        'scenic_dynamic_map_broker_url', default='http://127.0.0.1:5563')
    scenic_dynamic_map_run_id = LaunchConfiguration(
        'scenic_dynamic_map_run_id', default='')
    
    scenic_interpreter_node = LifecycleNode(
        package='scenic_interpreter',
        executable='scenic_interpreter_node',
        name='scenic_interpreter',
        namespace='',
        output='screen',
        parameters=[{
            'scenic_bridge_port': 5556,
            'scenic_bridge_admin_port': 5557,
            'scenic_bridge_address': '0.0.0.0',
            'scenic_dynamic_map_broker_url': scenic_dynamic_map_broker_url,
            'scenic_dynamic_map_run_id': scenic_dynamic_map_run_id,
            'use_sim_time': True,
        }]
    )
    
    # Automatically configure after node starts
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
    
    # Note: Activation is handled separately or via lifecycle manager
    # For now, manual activation is required after configure
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'scenic_dynamic_map_broker_url',
            default_value='http://127.0.0.1:5563'),
        DeclareLaunchArgument(
            'scenic_dynamic_map_run_id',
            default_value=''),
        scenic_interpreter_node,
        configure_event,
    ])
