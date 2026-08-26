"""Actions for ScenarioSimulator v2.

This module defines Scenic actions that can be used in behaviors
to control NPC entities in the simulation.

Actions in this module store their parameters and are applied
during the simulation's step() method, where they are converted
to protobuf messages and sent to SS2.
"""

from typing import Any, List, Optional, Tuple

from scenic.core.dynamics.actions import Action


class SetPositionAction(Action):
    """Set entity position directly.
    
    Note: This action is for NPCs only. Ego position cannot be
    changed during simulation.
    
    Args:
        position: Target position (x, y) or (x, y, z).
        heading: Optional target heading in radians.
    """
    
    def __init__(self, position: Tuple[float, ...], heading: Optional[float] = None):
        self.position = position
        self.heading = heading
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"SetPositionAction({self.position}, heading={self.heading})"


class SetVelocityAction(Action):
    """Set entity velocity.
    
    Args:
        velocity: Target linear velocity in m/s.
    """
    
    def __init__(self, velocity: float):
        self.velocity = float(velocity)
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"SetVelocityAction({self.velocity})"


class SetAccelerationAction(Action):
    """Set entity acceleration.
    
    Args:
        acceleration: Target linear acceleration in m/s^2.
    """
    
    def __init__(self, acceleration: float):
        self.acceleration = float(acceleration)
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"SetAccelerationAction({self.acceleration})"


class FollowLaneAction(Action):
    """Follow lane at target speed.
    
    Args:
        target_speed: Target speed in m/s.
        lanelet_ids: Optional list of lanelet IDs defining route.
    """
    
    def __init__(
        self,
        target_speed: float,
        lanelet_ids: Optional[List[int]] = None,
    ):
        self.target_speed = float(target_speed)
        self.lanelet_ids = lanelet_ids or []
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"FollowLaneAction(speed={self.target_speed}, lanes={self.lanelet_ids})"


class FollowTrajectoryAction(Action):
    """Follow a predefined trajectory.
    
    Args:
        waypoints: List of (x, y, z, heading) tuples.
        times: Optional list of arrival times at each waypoint.
    """
    
    def __init__(
        self,
        waypoints: List[Tuple[float, float, float, float]],
        times: Optional[List[float]] = None,
    ):
        self.waypoints = waypoints
        self.times = times
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"FollowTrajectoryAction({len(self.waypoints)} waypoints)"


class LaneChangeAction(Action):
    """Request lane change.
    
    Args:
        lanelet_id: Target lanelet ID (mutually exclusive with direction).
        direction: "left" or "right" (mutually exclusive with lanelet_id).
    
    Raises:
        ValueError: If neither or both parameters are specified.
    """
    
    def __init__(
        self,
        lanelet_id: Optional[int] = None,
        direction: Optional[str] = None,
    ):
        if (lanelet_id is None) == (direction is None):
            raise ValueError(
                "Exactly one of lanelet_id or direction must be specified"
            )
        self.lanelet_id = lanelet_id
        self.direction = direction
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        if self.lanelet_id is not None:
            return f"LaneChangeAction(lanelet_id={self.lanelet_id})"
        return f"LaneChangeAction(direction={self.direction})"


class DespawnEntityAction(Action):
    """Explicitly remove an entity from the running simulation.

    Args:
        target: Scenic object to despawn. If omitted, despawns the acting agent.
        reason: Optional operator-readable reason recorded in lifecycle trace events.
    """

    def __init__(self, target: Optional[Any] = None, reason: str = ""):
        self.target = target
        self.reason = reason

    def applyTo(self, obj, sim):
        """Queue the despawn so it is applied before the next simulator step."""
        target = self.target if self.target is not None else obj
        sim.request_entity_despawn(target, reason=self.reason)

    def __str__(self):
        target = "self" if self.target is None else repr(self.target)
        return f"DespawnEntityAction(target={target}, reason={self.reason!r})"


# Convenience aliases
ChangeSpeedAction = SetVelocityAction
AccelerateAction = SetAccelerationAction


class SetTrafficLightColorAction(Action):
    """Set traffic light color.
    
    Args:
        color: Target color ("green", "yellow", "red").
    """
    
    def __init__(self, color: str):
        if color.lower() not in ["green", "yellow", "red", "amber"]:
            raise ValueError(f"Invalid traffic light color: {color}")
        self.color = color.lower()
        if self.color == "amber":
            self.color = "yellow"
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"SetTrafficLightColorAction({self.color})"


class SetTrafficLightStateAction(Action):
    """Set traffic light state string directly.
    
    Args:
        state_string: Target state string (e.g. "red flashing circle").
    """
    
    def __init__(self, state_string: str):
        self.state_string = state_string
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"SetTrafficLightStateAction({self.state_string})"


# ============================================================
# Pedestrian-Specific Actions
# ============================================================

class SetWalkingDirectionAction(Action):
    """Set pedestrian walking direction.
    
    This action sets the pedestrian's heading and optionally updates speed.
    Useful for implementing random walk or direction changes.
    
    Args:
        heading: Walking direction in radians (Scenic coordinate system).
        speed: Optional walking speed in m/s. If None, maintains current speed.
    
    Example:
        take SetWalkingDirectionAction(90 deg, speed=1.5)
    """
    
    def __init__(self, heading: float, speed: Optional[float] = None):
        self.heading = float(heading)
        self.speed = float(speed) if speed is not None else None
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"SetWalkingDirectionAction(heading={self.heading:.2f}, speed={self.speed})"


class StopWalkingAction(Action):
    """Immediately stop the pedestrian.
    
    This is a convenience action that sets velocity to 0.
    Equivalent to SetVelocityAction(0.0) but with clearer semantics.
    
    Example:
        take StopWalkingAction()
    """
    
    def __init__(self):
        pass
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return "StopWalkingAction()"


class WalkToPositionAction(Action):
    """Walk to a specified position.
    
    The pedestrian will walk towards the target position at the specified speed.
    The action continues until the destination is reached or changed.
    
    Args:
        target: Target position as (x, y) tuple or Vector.
        speed: Walking speed in m/s. Default: 1.4 m/s (typical walking speed).
    
    Example:
        take WalkToPositionAction((100, 200), speed=1.2)
    """
    
    def __init__(self, target, speed: float = 1.4):
        if hasattr(target, 'x') and hasattr(target, 'y'):
            self.target = (float(target.x), float(target.y))
        else:
            self.target = (float(target[0]), float(target[1]))
        self.speed = float(speed)
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"WalkToPositionAction(target={self.target}, speed={self.speed})"


# ============================================================
# Vehicle Off-Lane Movement Actions
# ============================================================

class DriveToPositionAction(Action):
    """Drive vehicle to a specified position directly (off-lane movement).
    
    This action enables vehicles to move to arbitrary coordinates,
    ignoring lane constraints. Useful for scenarios like:
    - Lane crossing maneuvers
    - Off-road driving
    - Parking lot navigation
    - Collision avoidance maneuvers
    
    The vehicle will drive directly towards the target position at the
    specified speed, regardless of lane boundaries.
    
    Args:
        target: Target position as (x, y) tuple or Vector.
        speed: Driving speed in m/s. Default: 5.0 m/s (~18 km/h).
        heading: Optional target heading in radians. If None, heading is
                 computed to face the target position.
    
    Example:
        # Cross to the other side of the road
        take DriveToPositionAction((current_x + 10, current_y - 3.5), speed=3.0)
        
        # Drive with specific heading
        take DriveToPositionAction((100, 200), speed=5.0, heading=90 deg)
    """
    
    def __init__(self, target, speed: float = 5.0, heading: Optional[float] = None):
        if hasattr(target, 'x') and hasattr(target, 'y'):
            self.target = (float(target.x), float(target.y))
        else:
            self.target = (float(target[0]), float(target[1]))
        self.speed = float(speed)
        self.heading = float(heading) if heading is not None else None
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"DriveToPositionAction(target={self.target}, speed={self.speed}, heading={self.heading})"


class DriveStraightAction(Action):
    """Drive vehicle straight in its current facing direction (off-lane).
    
    Similar to WalkStraight for pedestrians, this makes the vehicle
    move in its facing direction regardless of lanes.
    
    Args:
        speed: Driving speed in m/s.
        duration: Optional duration in seconds. If None, continues indefinitely.
    
    Example:
        take DriveStraightAction(speed=3.0, duration=5.0)
    """
    
    def __init__(self, speed: float, duration: Optional[float] = None):
        self.speed = float(speed)
        self.duration = float(duration) if duration is not None else None
    
    def applyTo(self, obj, sim):
        """Store action on object for later processing."""
        obj._pendingAction = self
    
    def __str__(self):
        return f"DriveStraightAction(speed={self.speed}, duration={self.duration})"


# Pedestrian action aliases
StopAction = StopWalkingAction
