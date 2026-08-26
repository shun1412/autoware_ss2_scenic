"""Converters between Scenic objects and Protobuf messages.

Provides functions to convert Scenic objects and properties to/from
the scenic_api_schema Protobuf messages.
"""

import logging
from typing import Any, Dict, List, Optional, Tuple

from scenic.simulators.scenario_simulator.bridge.utils import (
    heading_to_quaternion,
    quaternion_to_heading,
)

# Import generated protobuf module
from scenic.simulators.scenario_simulator.bridge.proto import scenic_api_schema_pb2 as proto

logger = logging.getLogger(__name__)


def _bounding_box_to_dict(box: proto.BoundingBox) -> Dict[str, float]:
    """Convert a protobuf bounding box into a Scenic-friendly dictionary."""
    return {
        "length": float(box.length),
        "width": float(box.width),
        "height": float(box.height),
    }


def _normalize_route_progress(route_progress: float) -> float:
    """Clamp valid progress to [0, 1] while preserving -1.0 as unknown."""
    progress = float(route_progress)
    if progress < 0.0:
        return -1.0
    return max(0.0, min(progress, 1.0))


def _get_elevation_from_map(obj: Any) -> float:
    """Get elevation from map for an object.
    
    Args:
        obj: Scenic Object with position attribute.
    
    Returns:
        Elevation (z) value from map, or 0.0 if not found.
    """
    try:
        # Try to use the object's correct_elevation method if available
        if hasattr(obj, 'correct_elevation'):
            corrected = obj.correct_elevation()
            if corrected is not None and hasattr(corrected, 'z'):
                return float(corrected.z)
        
        # Try to access network from global parameters
        from scenic.core.scenarios import currentSimulation
        if currentSimulation is not None and hasattr(currentSimulation, 'scene'):
            params = getattr(currentSimulation.scene, 'params', {})
            network = params.get('network')
            if network is not None:
                corrected = network.correct_elevation(obj)
                if corrected is not None and hasattr(corrected, 'z'):
                    return float(corrected.z)
        
        # Fallback: try to import the network directly from the module
        from scenic.simulators.scenario_simulator.network import load_map
        # Check if there's a map_path in the object's properties
        map_path = getattr(obj, '_map_path', None)
        if map_path is not None:
            network = load_map(map_path)
            corrected = network.correct_elevation(obj)
            if corrected is not None and hasattr(corrected, 'z'):
                return float(corrected.z)
        
    except Exception as e:
        logger.debug(f"Could not get elevation from map: {e}")
    
    return 0.0


def scenic_object_to_pose(obj: Any, auto_correct_elevation: bool = True) -> proto.Pose:
    """Convert Scenic object to Protobuf Pose.
    
    Args:
        obj: Scenic Object with position and heading attributes.
        auto_correct_elevation: If True and elevation is 0, try to get from map.
    
    Returns:
        Protobuf Pose message with quaternion orientation.
    """
    pose = proto.Pose()
    
    # Position
    pose.position.x = float(obj.position.x)
    pose.position.y = float(obj.position.y)
    
    # Elevation handling
    elevation = float(getattr(obj, 'elevation', 0.0))
    
    if auto_correct_elevation and elevation == 0.0:
        # Try to get elevation from map
        map_elevation = _get_elevation_from_map(obj)
        if map_elevation != 0.0:
            elevation = map_elevation
            logger.info(f"Auto-corrected elevation for {type(obj).__name__}: z={elevation:.2f}")
    
    pose.position.z = elevation
    
    # Orientation (heading → quaternion conversion)
    heading = float(getattr(obj, 'heading', 0.0))
    qx, qy, qz, qw = heading_to_quaternion(heading)
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    
    return pose


def scenic_object_to_vehicle_params(
    obj: Any,
    name: str,
    asset_key: Optional[str] = None,
) -> proto.VehicleParameters:
    """Convert Scenic object to Protobuf VehicleParameters.
    
    Args:
        obj: Scenic Object with vehicle properties.
        name: Entity name.
        asset_key: Optional asset key, defaults to object's asset_key or "lexus_rx450h".
    
    Returns:
        Protobuf VehicleParameters message.
    """
    params = proto.VehicleParameters()
    params.name = name
    params.asset_key = asset_key or getattr(obj, 'asset_key', 'lexus_rx450h')
    params.length = float(getattr(obj, 'length', 0.0))
    params.width = float(getattr(obj, 'width', 0.0))
    params.height = float(getattr(obj, 'height', 0.0))
    return params


def scenic_object_to_pedestrian_params(
    obj: Any,
    name: str,
    asset_key: Optional[str] = None,
) -> proto.PedestrianParameters:
    """Convert Scenic object to Protobuf PedestrianParameters.
    
    Args:
        obj: Scenic Object with pedestrian properties.
        name: Entity name.
        asset_key: Optional asset key, defaults to "human_male_1".
    
    Returns:
        Protobuf PedestrianParameters message.
    """
    params = proto.PedestrianParameters()
    params.name = name
    params.asset_key = asset_key or getattr(obj, 'asset_key', 'human')  # T5: unified asset_key
    params.height = float(getattr(obj, 'height', 1.8))
    params.radius = float(getattr(obj, 'radius', 0.3))
    return params


def entity_state_to_scenic_props(state: proto.EntityState) -> Dict[str, Any]:
    """Convert Protobuf EntityState to Scenic property dictionary.
    
    Args:
        state: Protobuf EntityState message.
    
    Returns:
        Dictionary of Scenic-compatible properties.
    """
    # Convert quaternion back to heading (yaw)
    heading = quaternion_to_heading(
        state.pose.orientation.x,
        state.pose.orientation.y,
        state.pose.orientation.z,
        state.pose.orientation.w,
    )
    
    # Extract linear velocity
    linear = state.twist.linear
    speed = (linear.x ** 2 + linear.y ** 2 + linear.z ** 2) ** 0.5
    
    # Extract angular velocity
    angular = state.twist.angular
    
    # Import Vector for Scenic compatibility
    from scenic.core.vectors import Vector
    
    return {
        # Position properties
        'position': Vector(state.pose.position.x, state.pose.position.y),
        'elevation': state.pose.position.z,
        
        # Orientation properties (Scenic uses heading, but also needs roll/pitch/yaw)
        'heading': heading,
        'yaw': heading,  # yaw is the same as heading in 2D
        'pitch': 0.0,    # Assume flat ground
        'roll': 0.0,     # Assume no roll
        
        # Velocity properties
        'velocity': Vector(linear.x, linear.y),
        'speed': speed,
        
        # Angular velocity properties
        'angularVelocity': Vector(angular.x, angular.y, angular.z),
        'angularSpeed': angular.z,  # Angular speed around z-axis

        # Extended dynamics properties
        'acceleration': Vector(
            state.acceleration.x,
            state.acceleration.y,
            state.acceleration.z,
        ),
        'bounding_box': _bounding_box_to_dict(state.bounding_box),
        'lanelet_id': int(state.lanelet_id),
        'on_lane': bool(state.on_lane),
        'route_progress': _normalize_route_progress(state.route_progress),
        
        # Autoware state (Ego only - empty string for NPCs or when not available)
        # Note: We use empty string "" instead of None to maintain consistent type (str)
        # after the first non-empty value is received.
        'autoware_state': state.autoware_state if state.autoware_state else "",
    }


def entity_state_to_trace_dict(state: proto.EntityState) -> Dict[str, Any]:
    """Convert Protobuf EntityState into a JSON-safe trace dictionary."""
    type_name = "ENTITY_TYPE_UNSPECIFIED"
    try:
        type_name = proto.EntityType.Name(state.type)
    except ValueError:
        type_name = str(state.type)

    return {
        "name": state.name,
        "type": type_name,
        "pose": {
            "position": {
                "x": state.pose.position.x,
                "y": state.pose.position.y,
                "z": state.pose.position.z,
            },
            "orientation": {
                "x": state.pose.orientation.x,
                "y": state.pose.orientation.y,
                "z": state.pose.orientation.z,
                "w": state.pose.orientation.w,
            },
        },
        "twist": {
            "linear": {
                "x": state.twist.linear.x,
                "y": state.twist.linear.y,
                "z": state.twist.linear.z,
            },
            "angular": {
                "x": state.twist.angular.x,
                "y": state.twist.angular.y,
                "z": state.twist.angular.z,
            },
        },
        "autoware_state": state.autoware_state,
        "acceleration": {
            "x": state.acceleration.x,
            "y": state.acceleration.y,
            "z": state.acceleration.z,
        },
        "bounding_box": _bounding_box_to_dict(state.bounding_box),
        "lanelet_id": int(state.lanelet_id),
        "on_lane": bool(state.on_lane),
        "route_progress": _normalize_route_progress(state.route_progress),
    }


def traffic_light_state_to_trace_dict(
    state: proto.TrafficLightState,
) -> Dict[str, Any]:
    """Convert Protobuf TrafficLightState into a JSON-safe trace dictionary."""
    color_name = "TRAFFIC_LIGHT_COLOR_UNSPECIFIED"
    try:
        color_name = proto.TrafficLightColor.Name(state.color)
    except ValueError:
        color_name = str(state.color)
    return {
        "lanelet_id": state.lanelet_id,
        "color": color_name,
        "state_string": state.state_string,
    }


def simulation_event_to_trace_dict(
    event: proto.SimulationEvent,
) -> Dict[str, Any]:
    """Convert Protobuf SimulationEvent into a JSON-safe trace dictionary."""
    event_type = "SIM_EVENT_UNSPECIFIED"
    try:
        event_type = proto.SimulationEventType.Name(event.type)
    except ValueError:
        event_type = str(event.type)
    return {
        "type": event_type,
        "simulation_time": event.simulation_time,
        "primary_entity": event.primary_entity,
        "secondary_entity": event.secondary_entity,
        "distance": event.distance,
        "lanelet_id": event.lanelet_id,
        "description": event.description,
    }


def create_set_pose_action(entity_name: str, obj: Any) -> proto.NPCAction:
    """Create a SetPoseAction for an entity.
    
    Args:
        entity_name: Name of the entity.
        obj: Scenic object with position and heading.
    
    Returns:
        NPCAction with set_pose set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    action.set_pose.pose.CopyFrom(scenic_object_to_pose(obj))
    return action


def create_set_velocity_action(entity_name: str, velocity: float) -> proto.NPCAction:
    """Create a SetVelocityAction for an entity.
    
    Args:
        entity_name: Name of the entity.
        velocity: Target linear velocity in m/s.
    
    Returns:
        NPCAction with set_velocity set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    action.set_velocity.linear_velocity = float(velocity)
    return action


def create_set_acceleration_action(
    entity_name: str,
    acceleration: float,
) -> proto.NPCAction:
    """Create a SetAccelerationAction for an entity.
    
    Args:
        entity_name: Name of the entity.
        acceleration: Target linear acceleration in m/s^2.
    
    Returns:
        NPCAction with set_acceleration set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    action.set_acceleration.linear_acceleration = float(acceleration)
    return action


def create_follow_lane_action(
    entity_name: str,
    target_speed: float,
    lanelet_ids: Optional[List[int]] = None,
) -> proto.NPCAction:
    """Create a FollowLaneAction for an entity.
    
    Args:
        entity_name: Name of the entity.
        target_speed: Target speed in m/s.
        lanelet_ids: Optional list of lanelet IDs for route.
    
    Returns:
        NPCAction with follow_lane set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    action.follow_lane.target_speed = float(target_speed)
    if lanelet_ids:
        action.follow_lane.lanelet_ids.extend(lanelet_ids)
    return action


def create_follow_trajectory_action(
    entity_name: str,
    waypoints: List[Tuple[float, float, float, float]],  # (x, y, z, heading)
    times: Optional[List[float]] = None,
) -> proto.NPCAction:
    """Create a FollowTrajectoryAction for an entity.
    
    Args:
        entity_name: Name of the entity.
        waypoints: List of (x, y, z, heading) tuples.
        times: Optional list of arrival times.
    
    Returns:
        NPCAction with follow_trajectory set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    
    for x, y, z, heading in waypoints:
        pose = proto.Pose()
        pose.position.x = float(x)
        pose.position.y = float(y)
        pose.position.z = float(z)
        qx, qy, qz, qw = heading_to_quaternion(heading)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        action.follow_trajectory.waypoints.append(pose)
    
    if times:
        action.follow_trajectory.times.extend(times)
    
    return action


def create_lane_change_action(
    entity_name: str,
    lanelet_id: Optional[int] = None,
    direction: Optional[str] = None,
) -> proto.NPCAction:
    """Create a RequestLaneChangeAction for an entity.
    
    Args:
        entity_name: Name of the entity.
        lanelet_id: Target lanelet ID (mutually exclusive with direction).
        direction: "left" or "right" (mutually exclusive with lanelet_id).
    
    Returns:
        NPCAction with lane_change set.
    
    Raises:
        ValueError: If neither or both lanelet_id and direction are specified.
    """
    if (lanelet_id is None) == (direction is None):
        raise ValueError("Exactly one of lanelet_id or direction must be specified")
    
    action = proto.NPCAction()
    action.entity_name = entity_name
    
    if lanelet_id is not None:
        action.lane_change.lanelet_id = int(lanelet_id)
    else:
        action.lane_change.direction = direction
    
    return action


def traffic_light_state_to_proto(
    lanelet_id: int,
    color: str,
    state_string: Optional[str] = None,
) -> proto.TrafficLightState:
    """Create a TrafficLightState message.
    
    Args:
        lanelet_id: Lanelet ID of the traffic light.
        color: Color string ("green", "yellow", "red").
        state_string: Optional detailed state string.
    
    Returns:
        TrafficLightState message.
    """
    state = proto.TrafficLightState()
    state.lanelet_id = int(lanelet_id)
    
    color_map = {
        'green': proto.TRAFFIC_LIGHT_COLOR_GREEN,
        'yellow': proto.TRAFFIC_LIGHT_COLOR_YELLOW,
        'red': proto.TRAFFIC_LIGHT_COLOR_RED,
    }
    state.color = color_map.get(color.lower(), proto.TRAFFIC_LIGHT_COLOR_UNSPECIFIED)
    
    if state_string:
        state.state_string = state_string
    
    return state


# ============================================================
# Vehicle Off-Lane Movement Actions
# ============================================================

def create_drive_to_position_action(
    entity_name: str,
    target: Tuple[float, float],
    speed: float,
    heading: float,
) -> proto.NPCAction:
    """Create a DriveToPositionAction for a vehicle.
    
    This action enables vehicles to move directly to specified coordinates,
    ignoring lane constraints. Useful for lane crossing maneuvers.
    
    Args:
        entity_name: Name of the entity.
        target: Target position as (x, y) tuple.
        speed: Driving speed in m/s.
        heading: Target heading in radians.
    
    Returns:
        NPCAction with drive_to_position set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    action.drive_to_position.target_position.x = float(target[0])
    action.drive_to_position.target_position.y = float(target[1])
    action.drive_to_position.target_position.z = 0.0  # Ground level
    action.drive_to_position.speed = float(speed)
    action.drive_to_position.heading = float(heading)
    return action


def create_drive_straight_action(
    entity_name: str,
    speed: float,
    duration: Optional[float] = None,
) -> proto.NPCAction:
    """Create a DriveStraightAction for a vehicle.
    
    This action makes the vehicle drive in its current facing direction,
    ignoring lane constraints.
    
    Args:
        entity_name: Name of the entity.
        speed: Driving speed in m/s.
        duration: Optional duration in seconds. If None, continues indefinitely.
    
    Returns:
        NPCAction with drive_straight set.
    """
    action = proto.NPCAction()
    action.entity_name = entity_name
    action.drive_straight.speed = float(speed)
    if duration is not None:
        action.drive_straight.duration = float(duration)
    return action
