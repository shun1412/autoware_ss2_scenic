#!/usr/bin/env python3
"""Tests for ScenarioSimulator v2 Scenic integration.

These tests verify the core functionality of the Scenic SS2 bridge,
converters, actions, and network components without requiring a running SS2 instance.

Usage:
    python test_scenario_simulator.py
"""

import math
import sys
import os

# Add Scenic src to path
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src'))

import numpy as np


# ============================================================
# Bridge Utils Tests
# ============================================================

def test_heading_to_quaternion_north():
    """North-facing (heading=0) should give yaw=π/2."""
    from scenic.simulators.scenario_simulator.bridge.utils import heading_to_quaternion
    
    qx, qy, qz, qw = heading_to_quaternion(0.0)
    
    assert abs(qx) < 1e-6
    assert abs(qy) < 1e-6
    assert abs(qz - math.sin(math.pi / 4)) < 1e-6
    assert abs(qw - math.cos(math.pi / 4)) < 1e-6
    print("  test_heading_to_quaternion_north: PASS")


def test_heading_to_quaternion_east():
    """East-facing (heading=π/2) should give yaw=0."""
    from scenic.simulators.scenario_simulator.bridge.utils import heading_to_quaternion
    
    qx, qy, qz, qw = heading_to_quaternion(math.pi / 2)
    
    assert abs(qx) < 1e-6
    assert abs(qy) < 1e-6
    assert abs(qz) < 1e-6
    assert abs(qw - 1.0) < 1e-6
    print("  test_heading_to_quaternion_east: PASS")


def test_quaternion_to_heading_roundtrip():
    """Round-trip conversion should preserve heading."""
    from scenic.simulators.scenario_simulator.bridge.utils import (
        heading_to_quaternion,
        quaternion_to_heading,
    )
    
    test_headings = [0, math.pi/4, math.pi/2, math.pi, 3*math.pi/2, 5.5]
    
    for h in test_headings:
        qx, qy, qz, qw = heading_to_quaternion(h)
        h_back = quaternion_to_heading(qx, qy, qz, qw)
        
        h_norm = h % (2 * math.pi)
        h_back_norm = h_back % (2 * math.pi)
        
        assert abs(h_back_norm - h_norm) < 1e-6, \
            f"Round-trip failed for heading={h}: got {h_back}"
    print("  test_quaternion_to_heading_roundtrip: PASS")


# ============================================================
# Package Utils Tests
# ============================================================

def test_to_scenic_heading_angle():
    """Test ROS yaw to Scenic heading conversion."""
    from scenic.simulators.scenario_simulator.utils import to_scenic_heading_angle
    
    # East in ROS (yaw=0) -> heading=-π/2 in Scenic (normalized)
    result = to_scenic_heading_angle(0)
    expected = -math.pi / 2  # normalizeAngle(0 - π/2)
    assert abs(result - expected) < 1e-6, f"Expected {expected}, got {result}"
    print("  test_to_scenic_heading_angle: PASS")


def test_to_ros_heading_angle():
    """Test Scenic heading to ROS yaw conversion."""
    from scenic.simulators.scenario_simulator.utils import to_ros_heading_angle
    
    # North in Scenic (heading=0) -> yaw=π/2 in ROS
    result = to_ros_heading_angle(0)
    expected = math.pi / 2
    assert abs(result - expected) < 1e-6, f"Expected {expected}, got {result}"
    print("  test_to_ros_heading_angle: PASS")


def test_project_point_to_line_3d():
    """Test 3D point projection."""
    from scenic.simulators.scenario_simulator.utils import project_point_to_line_3d
    
    # Project point onto horizontal line
    P = (5, 2, 0)
    A = np.array([0, 0, 0])
    B = np.array([10, 0, 0])
    
    proj, inside = project_point_to_line_3d(P, A, B)
    
    assert inside, "Projection should be inside segment"
    assert abs(proj[0] - 5) < 1e-6, f"X should be 5, got {proj[0]}"
    print("  test_project_point_to_line_3d: PASS")


# ============================================================
# Protobuf Tests
# ============================================================

def test_pose_creation():
    """Test creating a Protobuf Pose message."""
    from scenic.simulators.scenario_simulator.bridge.proto import scenic_api_schema_pb2 as proto
    
    pose = proto.Pose()
    pose.position.x = 1.5
    pose.position.y = 2.5
    pose.position.z = 0.0
    pose.orientation.w = 1.0
    
    assert pose.position.x == 1.5
    assert pose.position.y == 2.5
    assert pose.orientation.w == 1.0
    print("  test_pose_creation: PASS")


def test_request_serialization():
    """Test serializing and deserializing a request."""
    from scenic.simulators.scenario_simulator.bridge.proto import scenic_api_schema_pb2 as proto
    
    request = proto.ScenicRequest()
    request.initialize.step_time = 0.02
    request.initialize.map_path = "/path/to/map.osm"
    
    data = request.SerializeToString()
    assert len(data) > 0
    
    request2 = proto.ScenicRequest()
    request2.ParseFromString(data)
    
    assert request2.initialize.step_time == 0.02
    assert request2.initialize.map_path == "/path/to/map.osm"
    print("  test_request_serialization: PASS")


# ============================================================
# Converter Tests
# ============================================================

def test_scenic_object_to_vehicle_params():
    """Test converting mock object to VehicleParameters."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        scenic_object_to_vehicle_params,
    )
    
    class MockVehicle:
        length = 4.5
        width = 1.8
        height = 1.5
    
    params = scenic_object_to_vehicle_params(MockVehicle(), "test_car", "Taxi")
    
    assert params.name == "test_car"
    assert params.asset_key == "Taxi"
    assert params.length == 4.5
    assert params.width == 1.8
    print("  test_scenic_object_to_vehicle_params: PASS")


def test_create_set_velocity_action():
    """Test creating SetVelocityAction protobuf."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        create_set_velocity_action,
    )
    
    action = create_set_velocity_action("npc1", 15.0)
    
    assert action.entity_name == "npc1"
    assert action.set_velocity.linear_velocity == 15.0
    print("  test_create_set_velocity_action: PASS")


# ============================================================
# Action Tests
# ============================================================

def test_set_velocity_action():
    """Test SetVelocityAction creation."""
    from scenic.simulators.scenario_simulator.actions import SetVelocityAction
    
    action = SetVelocityAction(12.5)
    
    assert action.velocity == 12.5
    assert "12.5" in str(action)
    print("  test_set_velocity_action: PASS")


def test_lane_change_action_direction():
    """Test LaneChangeAction with direction."""
    from scenic.simulators.scenario_simulator.actions import LaneChangeAction
    
    action = LaneChangeAction(direction="left")
    
    assert action.direction == "left"
    assert action.lanelet_id is None
    print("  test_lane_change_action_direction: PASS")


def test_lane_change_action_lanelet():
    """Test LaneChangeAction with lanelet_id."""
    from scenic.simulators.scenario_simulator.actions import LaneChangeAction
    
    action = LaneChangeAction(lanelet_id=500)
    
    assert action.lanelet_id == 500
    assert action.direction is None
    print("  test_lane_change_action_lanelet: PASS")


# ============================================================
# Dynamic Behavior Processing Tests
# ============================================================

class MockScenicObject:
    """Mock Scenic object for testing."""
    def __init__(self, x=0, y=0, z=0, heading=0, speed=0):
        self.position = type('Position', (), {'x': x, 'y': y, 'z': z})()
        self.heading = heading
        self.speed = speed
        self.elevation = z
        self._pendingAction = None


def test_pending_action_set_velocity():
    """Test that SetVelocityAction is properly processed from pendingAction."""
    from scenic.simulators.scenario_simulator.actions import SetVelocityAction
    
    obj = MockScenicObject(x=10, y=20, heading=0.5)
    action = SetVelocityAction(15.0)
    action.applyTo(obj, None)
    
    assert obj._pendingAction is action
    assert obj._pendingAction.velocity == 15.0
    print("  test_pending_action_set_velocity: PASS")


def test_pending_action_set_acceleration():
    """Test that SetAccelerationAction is properly processed from pendingAction."""
    from scenic.simulators.scenario_simulator.actions import SetAccelerationAction
    
    obj = MockScenicObject()
    action = SetAccelerationAction(2.5)
    action.applyTo(obj, None)
    
    assert obj._pendingAction is action
    assert obj._pendingAction.acceleration == 2.5
    print("  test_pending_action_set_acceleration: PASS")


def test_pending_action_follow_lane():
    """Test that FollowLaneAction is properly processed from pendingAction."""
    from scenic.simulators.scenario_simulator.actions import FollowLaneAction
    
    obj = MockScenicObject()
    action = FollowLaneAction(target_speed=10.0, lanelet_ids=[100, 101, 102])
    action.applyTo(obj, None)
    
    assert obj._pendingAction is action
    assert obj._pendingAction.target_speed == 10.0
    assert obj._pendingAction.lanelet_ids == [100, 101, 102]
    print("  test_pending_action_follow_lane: PASS")


def test_pending_action_follow_trajectory():
    """Test that FollowTrajectoryAction is properly processed from pendingAction."""
    from scenic.simulators.scenario_simulator.actions import FollowTrajectoryAction
    
    waypoints = [(0, 0, 0, 0), (10, 0, 0, 0), (20, 10, 0, 1.57)]
    times = [0.0, 1.0, 2.0]
    
    obj = MockScenicObject()
    action = FollowTrajectoryAction(waypoints=waypoints, times=times)
    action.applyTo(obj, None)
    
    assert obj._pendingAction is action
    assert len(obj._pendingAction.waypoints) == 3
    assert obj._pendingAction.times == [0.0, 1.0, 2.0]
    print("  test_pending_action_follow_trajectory: PASS")


def test_pending_action_lane_change():
    """Test that LaneChangeAction is properly processed from pendingAction."""
    from scenic.simulators.scenario_simulator.actions import LaneChangeAction
    
    obj = MockScenicObject()
    action = LaneChangeAction(direction="left")
    action.applyTo(obj, None)
    
    assert obj._pendingAction is action
    assert obj._pendingAction.direction == "left"
    print("  test_pending_action_lane_change: PASS")


def test_converter_set_acceleration_action():
    """Test creating SetAccelerationAction protobuf."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        create_set_acceleration_action,
    )
    
    action = create_set_acceleration_action("npc1", 3.5)
    
    assert action.entity_name == "npc1"
    assert action.set_acceleration.linear_acceleration == 3.5
    print("  test_converter_set_acceleration_action: PASS")


def test_converter_follow_lane_action():
    """Test creating FollowLaneAction protobuf."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        create_follow_lane_action,
    )
    
    action = create_follow_lane_action("npc1", 12.0, [100, 101])
    
    assert action.entity_name == "npc1"
    assert action.follow_lane.target_speed == 12.0
    assert list(action.follow_lane.lanelet_ids) == [100, 101]
    print("  test_converter_follow_lane_action: PASS")


def test_converter_follow_trajectory_action():
    """Test creating FollowTrajectoryAction protobuf."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        create_follow_trajectory_action,
    )
    
    waypoints = [(0, 0, 0, 0), (10, 5, 0, 0.5)]
    times = [0.0, 2.0]
    
    action = create_follow_trajectory_action("npc1", waypoints, times)
    
    assert action.entity_name == "npc1"
    assert len(action.follow_trajectory.waypoints) == 2
    assert list(action.follow_trajectory.times) == [0.0, 2.0]
    print("  test_converter_follow_trajectory_action: PASS")


def test_converter_lane_change_action_direction():
    """Test creating LaneChangeAction protobuf with direction."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        create_lane_change_action,
    )
    
    action = create_lane_change_action("npc1", direction="right")
    
    assert action.entity_name == "npc1"
    assert action.lane_change.direction == "right"
    print("  test_converter_lane_change_action_direction: PASS")


def test_converter_lane_change_action_lanelet():
    """Test creating LaneChangeAction protobuf with lanelet_id."""
    from scenic.simulators.scenario_simulator.bridge.converters import (
        create_lane_change_action,
    )
    
    action = create_lane_change_action("npc1", lanelet_id=200)
    
    assert action.entity_name == "npc1"
    assert action.lane_change.lanelet_id == 200
    print("  test_converter_lane_change_action_lanelet: PASS")


# ============================================================
# Traffic Lane Tests
# ============================================================

def test_traffic_lane_creation():
    """Test TrafficLane creation."""
    from scenic.simulators.scenario_simulator.traffic_lane import (
        TrafficLane, TurnDirection, LocationType, TrafficParticipant
    )
    
    left = [np.array([0, 0, 0]), np.array([10, 0, 0])]
    right = [np.array([0, 3, 0]), np.array([10, 3, 0])]
    
    lane = TrafficLane(
        id=1,
        turn_direction=TurnDirection.STRAIGHT,
        speed_limit=30.0,
        left_coords=left,
        right_coords=right,
        location=LocationType.URBAN,
        participant=TrafficParticipant.VEHICLE,
    )
    
    assert lane.id == 1
    assert lane.speed_limit == 30.0
    assert len(lane.way_points) == 2
    print("  test_traffic_lane_creation: PASS")


def test_traffic_lane_waypoints():
    """Test TrafficLane computes correct waypoints."""
    from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane, TurnDirection
    
    left = [np.array([0, 0, 0]), np.array([10, 0, 0])]
    right = [np.array([0, 4, 0]), np.array([10, 4, 0])]
    
    lane = TrafficLane(1, TurnDirection.STRAIGHT, 30.0, left, right)
    
    # Waypoints should be center: (0,2,0) and (10,2,0)
    assert abs(lane.way_points[0][1] - 2.0) < 1e-6
    assert abs(lane.way_points[1][0] - 10.0) < 1e-6
    print("  test_traffic_lane_waypoints: PASS")


def test_traffic_lane_2d_polygon():
    """Test TrafficLane creates polygon region."""
    from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane, TurnDirection
    
    left = [np.array([0, 0, 0]), np.array([10, 0, 0])]
    right = [np.array([0, 3, 0]), np.array([10, 3, 0])]
    
    lane = TrafficLane(1, TurnDirection.STRAIGHT, 30.0, left, right)
    
    # Check polygon contains a point inside
    assert lane.polygon_2d_region.containsPoint((5, 1.5))
    # Check polygon does not contain point outside
    assert not lane.polygon_2d_region.containsPoint((5, 5))
    print("  test_traffic_lane_2d_polygon: PASS")


# ============================================================
# Network Tests
# ============================================================

def test_network_creation():
    """Test Network creation with lanes."""
    from scenic.simulators.scenario_simulator.network import Network
    from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane, TurnDirection
    
    left = [np.array([0, 0, 0]), np.array([10, 0, 0])]
    right = [np.array([0, 3, 0]), np.array([10, 3, 0])]
    lane = TrafficLane(1, TurnDirection.STRAIGHT, 30.0, left, right)
    
    network = Network([lane])
    
    assert len(network.traffic_lanes) == 1
    print("  test_network_creation: PASS")


def test_network_road_region():
    """Test Network creates road region."""
    from scenic.simulators.scenario_simulator.network import Network
    from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane, TurnDirection
    from scenic.core.regions import PolygonalRegion
    
    left = [np.array([0, 0, 0]), np.array([10, 0, 0])]
    right = [np.array([0, 3, 0]), np.array([10, 3, 0])]
    lane = TrafficLane(1, TurnDirection.STRAIGHT, 30.0, left, right)
    
    network = Network([lane])
    region = network.vehicle_road_region()
    
    assert isinstance(region, PolygonalRegion)
    print("  test_network_road_region: PASS")


def test_network_find_lane():
    """Test Network find_lane_for_point."""
    from scenic.simulators.scenario_simulator.network import Network
    from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane, TurnDirection
    
    left = [np.array([0, 0, 0]), np.array([10, 0, 0])]
    right = [np.array([0, 3, 0]), np.array([10, 3, 0])]
    lane = TrafficLane(1, TurnDirection.STRAIGHT, 30.0, left, right)
    
    network = Network([lane])
    
    found_lane = network.find_lane_for_point((5, 1.5))
    assert found_lane.id == 1
    print("  test_network_find_lane: PASS")


def test_network_correct_elevation():
    """Test Network correct_elevation."""
    from scenic.simulators.scenario_simulator.network import Network
    from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane, TurnDirection
    
    # Create lane with elevation
    left = [np.array([0, 0, 5]), np.array([10, 0, 10])]
    right = [np.array([0, 3, 5]), np.array([10, 3, 10])]
    lane = TrafficLane(1, TurnDirection.STRAIGHT, 30.0, left, right)
    
    network = Network([lane])
    corrected = network.correct_elevation((5, 1.5))
    
    # Z should be interpolated (around 7.5)
    assert corrected.z > 5 and corrected.z < 10
    print("  test_network_correct_elevation: PASS")


# ============================================================
# OSM Map Loading Test (requires actual file)
# ============================================================

def test_load_map():
    """Test loading actual OSM map."""
    from scenic.simulators.scenario_simulator.network import load_map
    
    map_path = "/home/shun-lab/ws_origin/map/lanelet2_map.osm"
    
    if not os.path.exists(map_path):
        print("  test_load_map: SKIPPED (map file not found)")
        return
    
    network = load_map(map_path)
    
    assert len(network.traffic_lanes) > 0
    assert len(network.extract_vehicle_lanes()) > 0
    print(f"  test_load_map: PASS (loaded {len(network.traffic_lanes)} lanes)")


def test_load_map_walkways_separate_from_vehicle_lanes():
    """Walkways should be parsed separately from vehicle lanes."""
    from scenic.simulators.scenario_simulator.network import load_map
    
    map_path = "/home/shun-lab/ws_origin/map/lanelet2_map.osm"
    
    if not os.path.exists(map_path):
        print("  test_load_map_walkways_separate_from_vehicle_lanes: SKIPPED (map file not found)")
        return
    
    network = load_map(map_path)
    
    assert len(network.walkway_lanes) > 0
    assert len(network.extract_walkway_lanes()) == len(network.walkway_lanes)
    assert len(network.extract_pedestrian_lanes()) == len(network.walkway_lanes)
    assert all(lane.participant.name == "PEDESTRIAN" for lane in network.walkway_lanes)
    assert all(lane.id not in {wl.id for wl in network.walkway_lanes} for lane in network.traffic_lanes)
    print(
        "  test_load_map_walkways_separate_from_vehicle_lanes: PASS "
        f"(loaded {len(network.walkway_lanes)} walkways)"
    )


def test_load_map_crosswalks_still_separate():
    """Crosswalks should remain separate from both vehicle lanes and walkways."""
    from scenic.simulators.scenario_simulator.network import load_map
    
    map_path = "/home/shun-lab/ws_origin/map/lanelet2_map.osm"
    
    if not os.path.exists(map_path):
        print("  test_load_map_crosswalks_still_separate: SKIPPED (map file not found)")
        return
    
    network = load_map(map_path)
    
    assert len(network.crosswalk_lanes) > 0
    assert len(network.extract_crosswalk_lanes()) == len(network.crosswalk_lanes)
    walkway_ids = {lane.id for lane in network.walkway_lanes}
    vehicle_ids = {lane.id for lane in network.traffic_lanes}
    assert all(lane.id not in walkway_ids for lane in network.crosswalk_lanes)
    assert all(lane.id not in vehicle_ids for lane in network.crosswalk_lanes)
    print(
        "  test_load_map_crosswalks_still_separate: PASS "
        f"(loaded {len(network.crosswalk_lanes)} crosswalks)"
    )


# ============================================================
# Run All Tests
# ============================================================

def run_all_tests():
    """Run all tests."""
    print("=" * 60)
    print("ScenarioSimulator v2 Scenic Integration Tests")
    print("=" * 60)
    
    tests = [
        ("Bridge Utils", [
            test_heading_to_quaternion_north,
            test_heading_to_quaternion_east,
            test_quaternion_to_heading_roundtrip,
        ]),
        ("Package Utils", [
            test_to_scenic_heading_angle,
            test_to_ros_heading_angle,
            test_project_point_to_line_3d,
        ]),
        ("Protobuf", [
            test_pose_creation,
            test_request_serialization,
        ]),
        ("Converters", [
            test_scenic_object_to_vehicle_params,
            test_create_set_velocity_action,
        ]),
        ("Actions", [
            test_set_velocity_action,
            test_lane_change_action_direction,
            test_lane_change_action_lanelet,
        ]),
        ("Dynamic Behavior - Pending Actions", [
            test_pending_action_set_velocity,
            test_pending_action_set_acceleration,
            test_pending_action_follow_lane,
            test_pending_action_follow_trajectory,
            test_pending_action_lane_change,
        ]),
        ("Dynamic Behavior - Converters", [
            test_converter_set_acceleration_action,
            test_converter_follow_lane_action,
            test_converter_follow_trajectory_action,
            test_converter_lane_change_action_direction,
            test_converter_lane_change_action_lanelet,
        ]),
        ("TrafficLane", [
            test_traffic_lane_creation,
            test_traffic_lane_waypoints,
            test_traffic_lane_2d_polygon,
        ]),
        ("Network", [
            test_network_creation,
            test_network_road_region,
            test_network_find_lane,
            test_network_correct_elevation,
        ]),
        ("OSM Map Loading", [
            test_load_map,
            test_load_map_walkways_separate_from_vehicle_lanes,
            test_load_map_crosswalks_still_separate,
        ]),
    ]
    
    passed = 0
    failed = 0
    
    for category, test_funcs in tests:
        print(f"\n[{category}]")
        for test_func in test_funcs:
            try:
                test_func()
                passed += 1
            except Exception as e:
                print(f"  {test_func.__name__}: FAILED - {e}")
                failed += 1
    
    print("\n" + "=" * 60)
    print(f"Results: {passed} passed, {failed} failed")
    print("=" * 60)
    
    return failed == 0


if __name__ == "__main__":
    success = run_all_tests()
    sys.exit(0 if success else 1)
