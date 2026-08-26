"""Network and map support for Lanelet2/OSM maps.

Adapted from awsimlabs/network.py for ScenarioSimulator integration.
Provides OSM/Lanelet2 parsing and Scenic-compatible road regions.
"""

import math
import xml.etree.ElementTree as ET
from typing import Optional, List

import numpy as np

from scenic.core.distributions import RejectionException
from scenic.core.object_types import OrientedPoint
from scenic.core.regions import PolygonalRegion, PolylineRegion
from scenic.core.type_support import toVector
from scenic.core.vectors import Orientation, Vector, VectorField

from scenic.simulators.scenario_simulator.traffic_lane import (
    TrafficLane,
    TurnDirection,
    LocationType,
    TrafficParticipant,
)
from scenic.simulators.scenario_simulator import utils


# ============================================================
# Lane Filters
# ============================================================

def no_private_lane(lane):
    """Filter out private lanes."""
    return lane.location != LocationType.PRIVATE


def no_pedestrian_lane(lane):
    """Filter out pedestrian lanes."""
    return lane.participant != TrafficParticipant.PEDESTRIAN


def vehicle_lane_only(lane):
    """Filter for vehicle lanes only."""
    return lane.participant == TrafficParticipant.VEHICLE or lane.participant == TrafficParticipant.UNDEFINED


# ============================================================
# Network Class
# ============================================================

class Network:
    """Road network parsed from Lanelet2/OSM map.
    
    Provides:
    - Lane lookup by position
    - Road direction vector field
    - Sampling regions (road, intersection, etc.)
    - Elevation correction
    
    Attributes:
        traffic_lanes: List of all TrafficLane objects.
        lanes: Alias for traffic_lanes.
        road_direction: VectorField for road direction at any point.
    """
    
    def __init__(
        self,
        traffic_lanes: List[TrafficLane],
        crosswalk_lanes: List[TrafficLane] = None,
        walkway_lanes: List[TrafficLane] = None,
    ):
        self.traffic_lanes = traffic_lanes
        self.crosswalk_lanes = crosswalk_lanes or []
        self.walkway_lanes = walkway_lanes or []
        self.road_direction = VectorField("road_direction", self._road_direction_at_point)
        
        # Pre-compute regions
        self._vehicle_road_region = None
        self._intersection_region = None
        self._sidewalk_region = None
        self._crosswalk_region = None
        self._all_pedestrian_region = None
    
    @property
    def lanes(self) -> List[TrafficLane]:
        """Alias for traffic_lanes for convenience."""
        return self.traffic_lanes
    
    def _road_direction_at_point(self, point: Vector):
        """Get road direction at a point.
        
        Args:
            point: Scenic Vector.
        
        Returns:
            Orientation aligned with road direction.
        """
        lane, _, wp_id = self.find_lane_and_correct_position((point.x, point.y))
        if lane is None or wp_id < 0 or wp_id >= len(lane.way_points) - 1:
            return Orientation.fromEuler(0, 0, 0)
        
        direction = lane.way_points[wp_id + 1] - lane.way_points[wp_id]
        yaw = math.atan2(direction[1], direction[0])
        return Orientation.fromEuler(utils.to_scenic_heading_angle(yaw), 0, 0)
    
    def get_traffic_lane(self, lane_id: int) -> Optional[TrafficLane]:
        """Get traffic lane by ID."""
        for lane in self.traffic_lanes:
            if lane.id == lane_id:
                return lane
        return None
    
    def extract_lanes(self, *conditions) -> List[TrafficLane]:
        """Extract lanes matching all conditions.
        
        Args:
            *conditions: Filter functions (lane -> bool).
        
        Returns:
            List of matching lanes.
        """
        result = []
        for lane in self.traffic_lanes:
            if all(condition(lane) for condition in conditions):
                result.append(lane)
        return result
    
    def extract_vehicle_lanes(self) -> List[TrafficLane]:
        """Extract all drivable vehicle lanes."""
        return self.extract_lanes(no_pedestrian_lane, no_private_lane)
    
    def extract_non_intersection_lanes(self) -> List[TrafficLane]:
        """Extract non-intersection vehicle lanes."""
        non_intersection = lambda lane: not lane.is_intersection_lane()
        return self.extract_lanes(no_pedestrian_lane, no_private_lane, non_intersection)
    
    def extract_intersection_lanes(self) -> List[TrafficLane]:
        """Extract intersection lanes only."""
        intersection_only = lambda lane: lane.is_intersection_lane()
        return self.extract_lanes(no_pedestrian_lane, no_private_lane, intersection_only)
    
    def extract_pedestrian_lanes(self) -> List[TrafficLane]:
        """歩道 lanelet を抽出する。

        Returns:
            List of walkway lanes (sidewalks).
        """
        return self.extract_walkway_lanes()

    def extract_walkway_lanes(self) -> List[TrafficLane]:
        """歩道 lanelet を抽出する。"""
        return [lane for lane in self.walkway_lanes if lane.location != LocationType.PRIVATE]

    def extract_crosswalk_lanes(self) -> List[TrafficLane]:
        """横断歩道 lanelet を抽出する。"""
        return [lane for lane in self.crosswalk_lanes if lane.location != LocationType.PRIVATE]
    
    # ============================================================
    # Sampling Regions
    # ============================================================
    
    def vehicle_road_region(self) -> PolygonalRegion:
        """Get union of all drivable vehicle lanes as a region.
        
        Returns:
            PolygonalRegion for sampling.
        """
        if self._vehicle_road_region is None:
            filtered_lanes = self.extract_vehicle_lanes()
            if not filtered_lanes:
                raise RuntimeError("No vehicle lanes found in map")
            polygon_regions = [lane.polygon_2d_region for lane in filtered_lanes]
            self._vehicle_road_region = PolygonalRegion.unionAll(polygon_regions)
        return self._vehicle_road_region
    
    def non_intersection_road_region(self) -> PolygonalRegion:
        """Get non-intersection road region."""
        filtered_lanes = self.extract_non_intersection_lanes()
        if not filtered_lanes:
            return self.vehicle_road_region()  # Fallback
        polygon_regions = [lane.polygon_2d_region for lane in filtered_lanes]
        return PolygonalRegion.unionAll(polygon_regions)
    
    def intersection_road_region(self) -> PolygonalRegion:
        """Get intersection-only region."""
        filtered_lanes = self.extract_intersection_lanes()
        if not filtered_lanes:
            # Return empty region if no intersections
            return PolygonalRegion(points=[(0, 0), (0.001, 0), (0, 0.001)])
        polygon_regions = [lane.polygon_2d_region for lane in filtered_lanes]
        return PolygonalRegion.unionAll(polygon_regions)
    
    def road_center_lines(self) -> PolylineRegion:
        """Get center lines of all drivable lanes."""
        filtered_lanes = self.extract_vehicle_lanes()
        line_regions = [PolylineRegion(points=lane.get_2d_waypoints()) for lane in filtered_lanes]
        return PolylineRegion.unionAll(line_regions)
    
    def sidewalk_region(self) -> PolygonalRegion:
        """歩道リージョンを取得する。
        
        マップ内の全ての歩道エリアの結合リージョン。
        歩道がない場合は空のリージョンを返す。
        
        Returns:
            PolygonalRegion for pedestrian placement.
        """
        if self._sidewalk_region is None:
            walkway_lanes = self.extract_walkway_lanes()
            if not walkway_lanes:
                # 歩道がない場合は空のリージョンを返す
                self._sidewalk_region = PolygonalRegion(points=[(0, 0), (0.001, 0), (0, 0.001)])
            else:
                polygon_regions = [lane.polygon_2d_region for lane in walkway_lanes]
                self._sidewalk_region = PolygonalRegion.unionAll(polygon_regions)
        return self._sidewalk_region
    
    def crosswalk_region(self) -> PolygonalRegion:
        """横断歩道リージョンを取得する。
        
        Lanelet2マップ内の横断歩道エリアの結合リージョン。
        横断歩道がない場合は空のリージョンを返す。
        
        Returns:
            PolygonalRegion for crosswalk placement.
        """
        if self._crosswalk_region is None:
            crosswalk_lanes = self.extract_crosswalk_lanes()
            if not crosswalk_lanes:
                # 横断歩道がない場合は空のリージョンを返す
                self._crosswalk_region = PolygonalRegion(points=[(0, 0), (0.001, 0), (0, 0.001)])
            else:
                polygon_regions = [lane.polygon_2d_region for lane in crosswalk_lanes]
                self._crosswalk_region = PolygonalRegion.unionAll(polygon_regions)
        return self._crosswalk_region
    
    def all_pedestrian_region(self) -> PolygonalRegion:
        """全ての歩行者移動可能エリア（歩道＋横断歩道＋車道）。
        
        エッジケーステスト用：歩行者を任意の場所に配置可能にする。
        警告: このリージョンは危険な配置（車道上など）を許可する。
        
        Returns:
            PolygonalRegion for any pedestrian placement.
        """
        if self._all_pedestrian_region is None:
            regions = []
            
            # 歩道リージョンを追加（存在する場合）
            sidewalk = self.sidewalk_region()
            if sidewalk is not None:
                regions.append(sidewalk)
            
            # 横断歩道リージョンを追加（存在する場合）
            crosswalk = self.crosswalk_region()
            if crosswalk is not None:
                regions.append(crosswalk)
            
            # 車道リージョンを追加
            try:
                vehicle_road = self.vehicle_road_region()
                regions.append(vehicle_road)
            except RuntimeError:
                pass  # 車道がない場合はスキップ
            
            if regions:
                self._all_pedestrian_region = PolygonalRegion.unionAll(regions)
            else:
                self._all_pedestrian_region = PolygonalRegion(points=[(0, 0), (0.001, 0), (0, 0.001)])
        
        return self._all_pedestrian_region
    
    # ============================================================
    # Lane Lookup
    # ============================================================
    
    def find_lane_for_point(
        self,
        point2d,
        heading: Optional[float] = None,
        heading_tolerance: float = 0.174,
    ) -> TrafficLane:
        """Find lane containing the given 2D point.
        
        Args:
            point2d: (x, y) tuple.
            heading: Optional heading for disambiguation.
            heading_tolerance: Tolerance for heading match.
        
        Returns:
            TrafficLane containing the point.
        
        Raises:
            RejectionException: If point is not on any lane.
        """
        lanes = [lane for lane in self.traffic_lanes 
                 if lane.is_2dpoint_on_lane(point2d, heading, heading_tolerance)]
        
        if not lanes:
            raise RejectionException(f"Position {point2d} is not inside any lane")
        
        if len(lanes) == 1:
            return lanes[0]
        
        # Multiple lanes - prefer non-turn lanes
        straight_lanes = [lane for lane in lanes 
                         if lane.turn_direction in (TurnDirection.UNDEFINED, TurnDirection.STRAIGHT)]
        
        if straight_lanes:
            return utils.find_lane_with_highest_elevation(straight_lanes)
        
        return utils.find_lane_with_highest_elevation(lanes)
    
    def find_lane_and_correct_position(
        self,
        point,
        heading: Optional[float] = None,
        heading_tolerance: float = 0.174,
    ):
        """Find lane and correct elevation for a point.
        
        Args:
            point: 2D point or Vector.
            heading: Optional heading.
            heading_tolerance: Tolerance for heading match.
        
        Returns:
            Tuple of (lane, corrected_point_3d, waypoint_index).
        """
        vec = toVector(point)
        point2d = (vec.x, vec.y)
        
        try:
            lane = self.find_lane_for_point(point2d, heading, heading_tolerance)
        except RejectionException:
            return None, Vector(vec.x, vec.y, 0), -1
        
        point3d, wp_id = lane.correct_position(point2d)
        return lane, point3d, wp_id
    
    def correct_elevation(self, point, heading: Optional[float] = None) -> Vector:
        """Get elevation-corrected point.
        
        Args:
            point: 2D point, Vector, or OrientedPoint.
            heading: Optional heading for lane disambiguation.
        
        Returns:
            Vector with corrected elevation.
        """
        if isinstance(point, OrientedPoint):
            pos = point.position
            _, corrected, _ = self.find_lane_and_correct_position(
                (pos.x, pos.y), point.heading
            )
            return corrected
        
        vec = toVector(point)
        _, corrected, _ = self.find_lane_and_correct_position((vec.x, vec.y), heading)
        return corrected
    
    # ============================================================
    # Along Lane Operations
    # ============================================================
    
    def along_lane(self, base: Vector, distance: float):
        """Get point along lane at distance from base.
        
        Args:
            base: Starting point.
            distance: Distance to travel along lane (positive = forward).
        
        Returns:
            Tuple of (position Vector, heading).
        """
        vec = toVector(base)
        lane, point3d, wp_id = self.find_lane_and_correct_position(vec)
        
        if lane is None or wp_id < 0:
            raise RejectionException(f"Cannot find lane for point {base}")
        
        segment = lane.way_points[wp_id + 1] - point3d
        dist_to_next = np.linalg.norm(segment)
        
        if distance <= dist_to_next:
            pos = toVector(distance / dist_to_next * segment + point3d)
            yaw = math.atan2(segment[1], segment[0])
            return pos, utils.to_scenic_heading_angle(yaw)
        else:
            return self._do_along_lane(lane, wp_id + 1, distance - dist_to_next)
    
    def _do_along_lane(self, lane, wp_id, distance):
        """Internal: follow lane from waypoint."""
        if wp_id >= len(lane.way_points) - 1:
            next_lane = self._get_next_straight_lane(lane)
            if next_lane is None:
                raise RejectionException(f"Lane {lane.id} has no next lane")
            return self._do_along_lane(next_lane, 0, distance)
        
        segment = lane.way_points[wp_id + 1] - lane.way_points[wp_id]
        dist_to_next = np.linalg.norm(segment)
        
        if distance <= dist_to_next:
            pos = toVector(distance / dist_to_next * segment + lane.way_points[wp_id])
            yaw = math.atan2(segment[1], segment[0])
            return pos, utils.to_scenic_heading_angle(yaw)
        else:
            return self._do_along_lane(lane, wp_id + 1, distance - dist_to_next)
    
    def _get_next_straight_lane(self, lane, heading_threshold=0.15):
        """Get next straight lane."""
        if not lane.next_lanes:
            return None
        
        straight_lanes = [nlane for nlane in lane.next_lanes
                         if nlane.turn_direction in (TurnDirection.UNDEFINED, TurnDirection.STRAIGHT)]
        
        if not straight_lanes:
            return lane.next_lanes[0]  # Fallback to any next lane
        
        if len(straight_lanes) == 1:
            return straight_lanes[0]
        
        # Multiple straight lanes - pick closest heading
        heading_last = lane.heading(len(lane.way_points) - 2)
        best = min(straight_lanes, key=lambda l: abs(l.heading() - heading_last))
        return best


# ============================================================
# OSM/Lanelet2 Parser
# ============================================================

def load_map(map_path: str) -> Network:
    """Load Lanelet2/OSM map.
    
    Args:
        map_path: Path to .osm file OR directory containing .osm file.
    
    Returns:
        Network object with parsed lanes.
    """
    from pathlib import Path
    
    path = Path(map_path)
    
    # If directory, find the .osm file
    if path.is_dir():
        osm_files = list(path.glob("*.osm"))
        if not osm_files:
            raise FileNotFoundError(f"No .osm file found in directory: {map_path}")
        osm_file_path = str(osm_files[0])
    else:
        osm_file_path = str(path)
    
    tree = ET.parse(osm_file_path)
    root = tree.getroot()
    
    # Extract nodes
    node_map = {}
    for node in root.findall('node'):
        node_id = int(node.attrib['id'])
        tags = {tag.attrib['k']: tag.attrib['v'] for tag in node.findall('tag')}
        if 'local_x' in tags and 'local_y' in tags and 'ele' in tags:
            x = float(tags['local_x'])
            y = float(tags['local_y'])
            z = float(tags['ele'])
            node_map[node_id] = (x, y, z)
    
    # Extract ways
    way_map = {}
    for way in root.findall('way'):
        way_id = int(way.attrib['id'])
        nds = [int(nd.attrib['ref']) for nd in way.findall('nd')]
        way_map[way_id] = nds
    
    # Extract lanelet relations
    lanes = []
    crosswalk_lanes = []
    walkway_lanes = []
    
    for relation in root.findall('relation'):
        tags = {tag.attrib['k']: tag.attrib['v'] for tag in relation.findall('tag')}
        
        # Check for lanelet type
        if tags.get('type') != 'lanelet':
            continue
        
        subtype = tags.get('subtype', '')
        
        # Parse vehicle roads plus pedestrian-only lanelets kept outside traffic_lanes.
        if subtype not in ('road', 'crosswalk', 'walkway'):
            continue
        
        speed_limit = float(tags.get('speed_limit', 30 if subtype == 'road' else 5))
        turn_direction = _parse_turn_direction(tags.get('turn_direction'))
        location_str = tags.get('location')
        location = LocationType.URBAN if not location_str or location_str == 'urban' else LocationType.PRIVATE
        
        # Determine participant type
        if subtype in ('crosswalk', 'walkway'):
            participant = TrafficParticipant.PEDESTRIAN
        elif tags.get('participant:vehicle'):
            participant = TrafficParticipant.VEHICLE
        elif tags.get('participant:pedestrian'):
            participant = TrafficParticipant.PEDESTRIAN
        else:
            participant = TrafficParticipant.UNDEFINED
        
        left = None
        right = None
        for member in relation.findall('member'):
            role = member.attrib.get('role')
            ref = int(member.attrib['ref'])
            if member.attrib['type'] == 'way':
                if role == 'left':
                    left = ref
                elif role == 'right':
                    right = ref
        
        if left in way_map and right in way_map:
            left_coords = [np.array(node_map[nid]) for nid in way_map[left] if nid in node_map]
            right_coords = [np.array(node_map[nid]) for nid in way_map[right] if nid in node_map]
            
            if left_coords and right_coords:
                try:
                    lane = TrafficLane(
                        int(relation.attrib['id']),
                        turn_direction,
                        speed_limit,
                        left_coords,
                        right_coords,
                        location,
                        participant,
                    )
                    
                    if subtype == 'crosswalk':
                        crosswalk_lanes.append(lane)
                    elif subtype == 'walkway':
                        walkway_lanes.append(lane)
                    else:
                        lanes.append(lane)
                except ValueError:
                    # Skip lanes with invalid polygons (e.g., self-intersecting crosswalks)
                    pass
    
    # Parse lane connections
    lanes = _parse_lane_connections(lanes)
    
    return Network(lanes, crosswalk_lanes, walkway_lanes)


def _parse_lane_connections(lanes: List[TrafficLane]) -> List[TrafficLane]:
    """Parse lane connections (next/prev)."""
    for i, lane in enumerate(lanes):
        for lane2 in lanes[i + 1:]:
            if _refer_to_same_point(
                lane.left_coords[0], lane.right_coords[0],
                lane2.left_coords[-1], lane2.right_coords[-1],
            ):
                lane.prev_lanes.append(lane2)
                lane2.next_lanes.append(lane)
            
            if _refer_to_same_point(
                lane.left_coords[-1], lane.right_coords[-1],
                lane2.left_coords[0], lane2.right_coords[0],
            ):
                lane.next_lanes.append(lane2)
                lane2.prev_lanes.append(lane)
    return lanes


def _refer_to_same_point(left1, right1, left2, right2) -> bool:
    """Check if lane endpoints refer to same point."""
    left_diff = np.linalg.norm(np.array(left1) - np.array(left2))
    right_diff = np.linalg.norm(np.array(right1) - np.array(right2))
    return left_diff <= 1e-3 and right_diff <= 1e-3


def _parse_turn_direction(turn_direction: Optional[str]) -> TurnDirection:
    """Parse turn direction string."""
    if not turn_direction:
        return TurnDirection.UNDEFINED
    elif turn_direction == "left":
        return TurnDirection.LEFT
    elif turn_direction == "right":
        return TurnDirection.RIGHT
    elif turn_direction == "straight":
        return TurnDirection.STRAIGHT
    return TurnDirection.UNDEFINED
