"""Traffic lane data structures for OSM/Lanelet2 maps.

Adapted from awsimlabs/traffic_lane.py for ScenarioSimulator integration.
"""

from enum import Enum
import math
from typing import Optional

import numpy as np

from scenic.core.regions import PolygonalRegion, PolylineRegion
from scenic.core.type_support import toVector
from scenic.core.vectors import Vector


class TurnDirection(Enum):
    """Turn direction at intersection."""
    UNDEFINED = 0
    STRAIGHT = 1
    LEFT = 2
    RIGHT = 3


class LocationType(Enum):
    """Location type of lane."""
    PRIVATE = 0
    URBAN = 1


class TrafficParticipant(Enum):
    """Type of traffic participant for the lane."""
    UNDEFINED = 0
    VEHICLE = 1
    PEDESTRIAN = 2


class TrafficLane:
    """Represents a traffic lane parsed from Lanelet2/OSM.
    
    Attributes:
        id: Lane ID.
        turn_direction: Turn direction at intersection.
        speed_limit: Speed limit in km/h.
        left_coords: Left boundary coordinates [(x,y,z), ...].
        right_coords: Right boundary coordinates [(x,y,z), ...].
        location: Location type (urban/private).
        participant: Traffic participant type.
        way_points: Center line waypoints.
        polygon_2d_region: 2D polygon region for sampling.
        next_lanes: Connected lanes after this one.
        prev_lanes: Connected lanes before this one.
    """
    
    def __init__(
        self,
        id: int,
        turn_direction: TurnDirection,
        speed_limit: float,
        left_coords,
        right_coords,
        location=LocationType.URBAN,
        participant=TrafficParticipant.UNDEFINED,
    ):
        self.id = id
        self.turn_direction = turn_direction
        self.speed_limit = speed_limit
        self.left_coords = left_coords
        self.right_coords = right_coords
        self.participant = participant
        
        self.next_lanes = []
        self.prev_lanes = []
        
        if not location:
            location = LocationType.URBAN
        self.location = location
        
        self.way_points = self._compute_waypoints()
        self.polygon_2d_region = self._compute_2d_polygon()
    
    def _compute_waypoints(self):
        """Compute center line waypoints from left/right boundaries."""
        waypoints = []
        i = 0
        while i < len(self.left_coords) and i < len(self.right_coords):
            left_coord = np.array(self.left_coords[i])
            right_coord = np.array(self.right_coords[i])
            waypoints.append((left_coord + right_coord) / 2)
            i += 1
        
        if i < len(self.left_coords) or i < len(self.right_coords):
            waypoints.append(
                (np.array(self.left_coords[-1]) + np.array(self.right_coords[-1])) / 2
            )
        return waypoints
    
    def _compute_2d_polygon(self):
        """Compute 2D polygon region for sampling."""
        poly_coords = self.left_coords + self.right_coords[::-1]
        poly_2d_coords = [(x, y) for (x, y, _) in poly_coords]
        return PolygonalRegion(points=poly_2d_coords)
    
    def is_intersection_lane(self) -> bool:
        """Check if this is an intersection lane."""
        return self.turn_direction != TurnDirection.UNDEFINED
    
    def get_2d_waypoints(self):
        """Get 2D waypoints (without elevation)."""
        return [(x, y) for (x, y, _) in self.way_points]
    
    def is_2dpoint_on_lane(
        self,
        point2d,
        heading: Optional[float] = None,
        heading_tolerance: float = 0.15,
    ) -> bool:
        """Check if a 2D point is on this lane.
        
        Args:
            point2d: (x, y) tuple.
            heading: Optional heading to check lane direction.
            heading_tolerance: Tolerance for heading check in radians.
        
        Returns:
            True if point is on lane.
        """
        if not self.polygon_2d_region.containsPoint(point2d):
            return False
        if heading is None:
            return True
        
        # Check if lane direction matches heading
        _, wp_id = self.correct_position(point2d)
        if wp_id == -1:
            wp_id = 0
        
        direction = self.way_points[wp_id + 1] - self.way_points[wp_id]
        yaw = math.atan2(direction[1], direction[0])
        lane_heading = _to_scenic_heading_angle(yaw)
        
        return abs(heading - lane_heading) < heading_tolerance
    
    def correct_position(self, point2d):
        """Project 2D point onto lane center line with elevation.
        
        Args:
            point2d: (x, y) tuple inside the lane.
        
        Returns:
            Tuple of (Vector with elevation, waypoint index).
        """
        px, py = point2d
        waypoints = self.way_points
        
        for i in range(len(waypoints) - 1):
            proj, inside = _project_point_to_line_3d(
                (px, py, 0), waypoints[i], waypoints[i + 1]
            )
            if inside:
                return Vector(float(proj[0]), float(proj[1]), float(proj[2])), i
        
        return Vector(px, py, 0), -1
    
    def heading(self, wp_id: int = 0) -> float:
        """Get lane heading at waypoint.
        
        Args:
            wp_id: Waypoint index.
        
        Returns:
            Scenic heading in radians.
        """
        segment = self.way_points[wp_id + 1] - self.way_points[wp_id]
        yaw = math.atan2(segment[1], segment[0])
        return _to_scenic_heading_angle(yaw)
    
    def __str__(self):
        next_ids = [lane.id for lane in self.next_lanes]
        prev_ids = [lane.id for lane in self.prev_lanes]
        return f'Lane #{self.id}, next: {next_ids}, prev: {prev_ids}'


# ============================================================
# Helper functions (local to avoid import cycles)
# ============================================================

def _to_scenic_heading_angle(yaw: float) -> float:
    """Convert ROS yaw to Scenic heading.
    
    Scenic: north(+Y)=0, counter-clockwise positive
    ROS: east(+X)=0, counter-clockwise positive
    
    Formula: heading = yaw - π/2
    (This is consistent with quaternion_to_heading in bridge/utils.py)
    """
    heading = yaw - math.pi / 2
    # Normalize to [-π, π]
    while heading > math.pi:
        heading -= 2 * math.pi
    while heading < -math.pi:
        heading += 2 * math.pi
    return heading


def _project_point_to_line_3d(P, A, B):
    """Project point P onto line segment A-B."""
    p = np.array(P)
    a = np.array(A)
    b = np.array(B)
    
    if len(p) == 3 and p[2] == 0:
        # When elevation of P is 0, calculate in 2D then interpolate
        p2, a2, b2 = p[0:2], a[0:2], b[0:2]
        proj2d, proj_inside = _project_point_to_line_3d(p2, a2, b2)
        if np.dot(proj2d - a2, b2 - a2) < 0:
            t = np.linalg.norm(proj2d - b2) / max(np.linalg.norm(a2 - b2), 1e-9)
            return b + t * (a - b), proj_inside
        else:
            t = np.linalg.norm(proj2d - a2) / max(np.linalg.norm(b2 - a2), 1e-9)
            return a + t * (b - a), proj_inside
    
    ab = b - a
    if np.allclose(ab, 0):
        return a, True
    
    t = np.dot(p - a, ab) / np.dot(ab, ab)
    proj_inside = 0 <= t <= 1
    proj = a + t * ab
    return proj, proj_inside
