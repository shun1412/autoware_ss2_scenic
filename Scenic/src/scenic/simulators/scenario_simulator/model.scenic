"""Scenario Simulator v2 domain model for Scenic.

This model defines entity types and provides OSM/Lanelet2 map support
for scenarios running on ScenarioSimulator v2 with AWSIM and Autoware.

Usage:
    param map = localPath("./lanelet2_map.osm")
    model scenic.simulators.scenario_simulator.model
    
    ego = new EgoVehicle on road
    npc = new NPCVehicle at (100, 200)
"""

# ============================================================
# Map Loading (MUST be done before network is used)
# ============================================================

if 'map' not in globalParameters:
    raise RuntimeError(
        'need to specify map before importing scenario_simulator model '
        '(set the global parameter "map")'
    )

from scenic.simulators.scenario_simulator.network import load_map, Network

#: The road network loaded from OSM/Lanelet2 map.
network: Network = load_map(globalParameters.map)

# ============================================================
# Workspace and Regions
# ============================================================

from scenic.core.workspaces import Workspace
from scenic.core.regions import everywhere

# Workspace based on road region
workspace = Workspace(network.vehicle_road_region())

#: Union of all drivable roads
road = network.vehicle_road_region()

#: Non-intersection roads only
straight_road = network.non_intersection_road_region()

#: Intersection areas only
intersection = network.intersection_road_region()

#: Road direction vector field
roadDirection = network.road_direction

# ============================================================
# Pedestrian Regions
# ============================================================

#: Sidewalk area (歩道エリア)
sidewalk = network.sidewalk_region()

#: Crosswalk area (横断歩道エリア)
crosswalk = network.crosswalk_region()

#: All pedestrian walkable area (全歩行可能エリア - エッジケーステスト用)
#: Warning: This includes vehicle roads for dangerous scenario testing
all_pedestrian_area = network.all_pedestrian_region()

# ============================================================
# Simulator Configuration
# ============================================================

param map_path = globalParameters.map
param ss2_address = '127.0.0.1'
param ss2_port = 5556
param ss2_admin_port = 5557
param timestep = 0.02

try:
    from scenic.simulators.scenario_simulator.simulator import ScenarioSimulatorSimulator
    
    simulator ScenarioSimulatorSimulator(
        map_path=globalParameters.map_path,
        ss2_address=globalParameters.ss2_address,
        ss2_port=int(globalParameters.ss2_port),
        ss2_admin_port=int(globalParameters.ss2_admin_port),
        timestep=float(globalParameters.timestep),
    )
except ModuleNotFoundError:
    from scenic.core.simulators import SimulatorInterfaceWarning
    import warnings
    warnings.warn(
        'the "pyzmq" package is not installed; '
        'will not be able to run dynamic simulations',
        SimulatorInterfaceWarning
    )
    
    def ScenarioSimulatorSimulator(*args, **kwargs):
        raise RuntimeError(
            'the "pyzmq" package is required to run simulations from this scenario'
        )

# ============================================================
# Actions Import
# ============================================================

from scenic.simulators.scenario_simulator.actions import (
    SetPositionAction,
    SetVelocityAction,
    SetAccelerationAction,
    FollowLaneAction,
    FollowTrajectoryAction,
    LaneChangeAction,
    DespawnEntityAction,
    SetTrafficLightColorAction,
    SetTrafficLightStateAction,
    # Vehicle off-lane movement actions
    DriveToPositionAction,
    DriveStraightAction,
)

# ============================================================
# Default Behaviors
# ============================================================
# 
# The following basic behaviors are available by default:
#   - AutowareBehavior: For Ego vehicle (does nothing, Autoware controls)
#   - DriveBehavior: NPC drives at constant speed
#   - WalkBehavior: Pedestrian walks at constant speed
#   - FollowLaneBehavior: NPC follows lane at target speed
#
# For extended behaviors, import from behaviors.scenic:
#   from scenic.simulators.scenario_simulator.behaviors import (
#       # Autoware synchronization behaviors (recommended for NPC timing)
#       WaitForAutowareDriving,           # Wait for DRIVING state, then run behavior
#       WaitForAutowareState,             # Wait for any specified state
#       WaitForAutowareDrivingThenDrive,  # Shortcut: wait then drive at speed
#       WaitForAutowareDrivingThenFollowLane,  # Shortcut: wait then follow lane
#       DespawnAfterSimulationTime,       # Explicit despawn after a simulation-time threshold
#       DespawnWhenRouteProgressAtLeast,  # Explicit despawn gated by Ego route progress
#       DespawnWhenAutowareState,         # Explicit despawn gated by Autoware state
#       # Vehicle behaviors
#       AccelerateBehavior, DecelerateBehavior, StopBehavior,
#       ChangeLaneBehavior, FollowTrajectoryBehavior,
#       ParkedVehicleBehavior, DriveAndStopBehavior,
#       # Pedestrian behaviors
#       StandBehavior, RunBehavior, CrossRoadBehavior,
#       WalkAndStopBehavior,
#       # Edge case pedestrian behaviors
#       DangerousCrossingBehavior, RandomWalkBehavior,
#       SuddenDashBehavior, HesitantCrossingBehavior,
#   )
# ============================================================

behavior AutowareBehavior():
    """Default behavior for Ego vehicle.
    
    This behavior does nothing as Ego is controlled by Autoware.
    """
    while True:
        wait


behavior DriveBehavior(target_speed=10.0):
    """Basic driving behavior for NPC vehicles.
    
    Args:
        target_speed: Target speed in m/s (default: 10.0).
    """
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior WalkBehavior(target_speed=1.4):
    """Basic walking behavior for pedestrians.
    
    Args:
        target_speed: Target speed in m/s (default: 1.4).
    """
    take SetVelocityAction(target_speed)
    while True:
        wait


behavior FollowLaneBehavior(target_speed=10.0, lanelet_ids=None):
    """Lane following behavior.
    
    Args:
        target_speed: Target speed in m/s.
        lanelet_ids: Optional list of lanelet IDs for route.
    """
    take FollowLaneAction(target_speed, lanelet_ids)
    while True:
        wait


# ============================================================
# Base Object Class
# ============================================================

class DrivingObject:
    """Base class for objects in scenario.
    
    Provides convenience properties for lane lookup, elevation correction,
    and SS2 feedback state shared by Ego/NPC/Pedestrian entities.
    """
    
    elevation: 0.0
    requireVisible: False
    lanelet_id[dynamic]: 0
    on_lane[dynamic]: False
    route_progress[dynamic]: -1.0
    bounding_box[dynamic]: {"length": 0.0, "width": 0.0, "height": 0.0}
    
    @property
    def lane(self):
        """The TrafficLane at this object's position."""
        return network.find_lane_for_point((self.position.x, self.position.y), self.heading)
    
    @property
    def _lane(self):
        """The TrafficLane at this object's position, or None."""
        try:
            return self.lane
        except:
            return None
    
    def correct_elevation(self):
        """Get position with corrected elevation from map."""
        return network.correct_elevation(self)

# ============================================================
# Entity Types
# ============================================================

class Vehicle(DrivingObject):
    """Base class for vehicles.
    
    Properties:
        regionContainedIn: Default is road.
        parentOrientation: Default is aligned with road direction.
    """
    regionContainedIn: road
    position: new Point on road
    parentOrientation: roadDirection at self.position
    viewAngle: 90 deg
    width: 2
    length: 4.5
    color: [0.5, 0.5, 0.5]


class Car(Vehicle):
    """A car."""
    pass


class EgoVehicle(Car):
    """Ego vehicle controlled by Autoware.
    
    The Ego vehicle is spawned with an initial position and goal.
    After spawning, it is controlled exclusively by Autoware.
    Dynamic control from Scenic is prohibited.
    
    Properties:
        goal: Goal position for Autoware routing.
        asset_key: AWSIM vehicle model (default: 'lexus_rx450h').
        is_ego: Always True for Ego vehicles.
        behavior: AutowareBehavior (waits while Autoware controls).
        autoware_state (str, dynamic): Current Autoware state from SS2.
            Examples: "INITIALIZING", "WAITING_FOR_ROUTE", "PLANNING",
            "WAITING_FOR_ENGAGE", "DRIVING", "ARRIVED_GOAL", etc.
            This property is only valid for EgoVehicle and is updated
            every simulation step by the simulator.
    """
    goal: None
    asset_key: 'lexus_rx450h'
    is_ego: True
    behavior: AutowareBehavior()
    
    # Dynamic property: Autoware state (updated from SS2 each step)
    # Initial value is empty string "" until simulation starts and state is received
    # Examples: "INITIALIZING", "WAITING_FOR_ROUTE", "PLANNING",
    #           "WAITING_FOR_ENGAGE", "DRIVING", "ARRIVED_GOAL"
    autoware_state[dynamic]: ""
    
    # Default dimensions for Lexus RX450h
    length: 4.89
    width: 1.895
    height: 1.71


class NPCVehicle(Car):
    """NPC vehicle controlled by Scenic.
    
    NPC vehicles can be dynamically controlled during simulation
    using actions and behaviors.
    
    Properties:
        asset_key: AWSIM vehicle model.
        is_ego: Always False for NPCs.
        behavior: DriveBehavior at 10.0 m/s by default.
    
    Available asset_keys (AWSIM registered):
        - 'hatchback'
        - 'small_car'
        - 'taxi'
        - 'truck_2t'
        - 'van'
    """
    goal: None
    asset_key: 'hatchback'
    is_ego: False
    behavior: DriveBehavior(10.0)
    
    # Default dimensions
    length: 4.5
    width: 1.8
    height: 1.5


class Pedestrian(DrivingObject):
    """Pedestrian entity controlled by Scenic.
    
    Properties:
        asset_key: AWSIM pedestrian model.
        is_pedestrian: Always True.
        behavior: WalkBehavior at 1.4 m/s by default.
    
    Available asset_keys (AWSIM registered):
        - 'human'
    """
    asset_key: 'human'
    is_pedestrian: True
    behavior: WalkBehavior(1.4)
    
    # Default dimensions
    width: 0.5
    length: 0.3
    height: 1.8
    radius: 0.25
    
    regionContainedIn: everywhere
    viewAngle: 90 deg


# ============================================================
# Convenience Aliases
# ============================================================

Ego = EgoVehicle


# ============================================================
# Actions Import
# ============================================================

from scenic.simulators.scenario_simulator.actions import (
    SetPositionAction,
    SetVelocityAction,
    SetAccelerationAction,
    FollowLaneAction,
    FollowTrajectoryAction,
    LaneChangeAction,
    SetTrafficLightColorAction,
    SetTrafficLightStateAction,
    # Vehicle off-lane movement actions
    DriveToPositionAction,
    DriveStraightAction,
)


# ============================================================
# Traffic Lights
# ============================================================

class TrafficLight(Object):
    """Traffic Light entity.
    
    Properties:
        lanelet_id: Lanelet ID of the traffic light.
        light_color: Current color ("green", "yellow", "red").
        state_string: Detailed state string (optional).
    
    Note: We use 'light_color' instead of 'color' because Scenic's Object
    class reserves 'color' for RGB tuple values used in visualization.
    
    Note: Position is not used for traffic lights - only lanelet_id matters.
    The default position (0, 0) is a placeholder since Scenic Objects require coordinates.
    
    Usage:
        traffic_light = new TrafficLight with lanelet_id 1162,
            with behavior MyTrafficLightBehavior
    """
    lanelet_id: 0
    light_color: "red"
    state_string: ""
    
    # Default position (not used, but required by Scenic)
    position: (0, 0)
    
    # Not a physical object in Scenic simulation space (no collision)
    width: 0.1
    length: 0.1
    height: 0.1
    regionContainedIn: everywhere
