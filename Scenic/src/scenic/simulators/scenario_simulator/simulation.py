"""Simulation instance for ScenarioSimulator v2.

This module provides the simulation runtime that manages entity lifecycle,
executes actions, and synchronizes state with SS2.
"""

import json
import logging
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

from scenic.core.simulators import SimulationCreationError
from scenic.domains.driving.simulators import DrivingSimulation
from scenic.simulators.scenario_simulator.bridge.zmq_client import (
    ScenicBridgeClient,
    SimulationError,
)
from scenic.simulators.scenario_simulator.bridge.converters import (
    create_set_pose_action,
    create_set_velocity_action,
    entity_state_to_scenic_props,
    entity_state_to_trace_dict,
    scenic_object_to_pedestrian_params,
    scenic_object_to_pose,
    scenic_object_to_vehicle_params,
    simulation_event_to_trace_dict,
    traffic_light_state_to_trace_dict,
)
from scenic.simulators.scenario_simulator.bridge.proto import scenic_api_schema_pb2 as proto

logger = logging.getLogger(__name__)


class ScenarioSimulatorSimulation(DrivingSimulation):
    """Simulation instance for ScenarioSimulator v2.
    
    Manages the lifecycle of a single simulation run including:
    - Entity spawning
    - Action execution
    - State synchronization
    - Time management (from SS2 as SSOT)
    
    Attributes:
        client: ZMQ client for SS2 communication.
        map_path: Path to Lanelet2 map.
        simulation_time: Current simulation time (from SS2).
        scenario_time: Time since simulation start (from SS2).
    """
    
    def __init__(
        self,
        scene,
        *,
        client: ScenicBridgeClient,
        admin_client_factory: Callable[[], Any],
        map_path: str,
        timestep: float,
        bootstrap_path: Optional[str] = None,
        **kwargs,
    ):
        """Initialize simulation instance.
        
        Args:
            scene: Scenic scene to simulate.
            client: ZMQ client instance.
            map_path: Path to Lanelet2 map.
            timestep: Simulation timestep.
            **kwargs: Additional arguments for parent class.
        """
        self.client = client
        self._admin_client_factory = admin_client_factory
        self.map_path = map_path
        
        # Load network for elevation correction
        from scenic.simulators.scenario_simulator.network import load_map
        self._network = load_map(map_path)
        
        # Time tracking (SSOT from SS2)
        self.simulation_time = 0.0
        self.scenario_time = 0.0
        self.is_running = False
        self.bootstrap_path = Path(bootstrap_path).resolve() if bootstrap_path else None
        
        # Entity tracking
        self._entity_states: Dict[str, proto.EntityState] = {}
        self._entity_name_map: Dict[Any, str] = {}  # Scenic object -> entity name
        self._entity_object_map: Dict[str, Any] = {}
        self._ego_object = None
        self._ego_name = None
        self.trace_frames: List[Dict[str, Any]] = []
        self.simulation_events: List[Dict[str, Any]] = []
        self._seen_event_keys: set[tuple[Any, ...]] = set()
        self._pending_lifecycle_events: List[Dict[str, Any]] = []
        self._runtime_created_objects: set[Any] = set()
        self._root_dynamic_scenario = getattr(scene, "dynamicScenario", None)
        
        # Counter for entity naming
        self._entity_counter = 0
        
        # Track which NPCs have been initialized (received at least one action)
        # NPCs need at least one action to exit "waiting for initializing" state
        self._initialized_npcs: set = set()
        
        # T12: Queue for dynamic entity spawning during step() (§17.2)
        self._pending_spawns: List = []
        self._pending_despawns: Dict[int, tuple[Any, str]] = {}
        
        super().__init__(scene, timestep=timestep, **kwargs)
    
    def _correct_object_elevation(self, obj, height_buffer: float = 0.5) -> None:
        """Correct object's elevation from map data.
        
        Modifies obj.elevation in-place if it's currently 0.0.
        Adds a height buffer to ensure the vehicle spawns above the ground.
        
        Args:
            obj: Scenic object to correct elevation for.
            height_buffer: Additional height above ground (default 0.5m).
        """
        current_elevation = float(getattr(obj, 'elevation', 0.0))
        if current_elevation == 0.0 and self._network is not None:
            try:
                point2d = (float(obj.position.x), float(obj.position.y))
                
                # Method 1: Find lane WITHOUT heading filter (heading filter causes false negatives)
                lane, corrected, wp_id = self._network.find_lane_and_correct_position(point2d, None)
                
                if lane is not None and corrected is not None and corrected.z != 0.0:
                    obj.elevation = float(corrected.z) + height_buffer
                    logger.info(
                        f"Corrected elevation for {type(obj).__name__}: z={obj.elevation:.2f} "
                        f"(map={corrected.z:.2f}, buffer={height_buffer})"
                    )
                    return
                
                # Method 2: Fallback - use waypoint elevation directly
                if lane is not None and wp_id >= 0 and len(lane.way_points) > wp_id:
                    wp_elevation = float(lane.way_points[wp_id][2])
                    obj.elevation = wp_elevation + height_buffer
                    logger.info(
                        f"Corrected elevation from waypoint for {type(obj).__name__}: "
                        f"z={obj.elevation:.2f} (waypoint={wp_elevation:.2f}, buffer={height_buffer})"
                    )
                    return
                
                # Method 3: Last resort - just use the buffer
                obj.elevation = height_buffer
                logger.warning(
                    f"Could not find elevation from map for {type(obj).__name__} at "
                    f"({point2d[0]:.2f}, {point2d[1]:.2f}), using buffer only: z={obj.elevation:.2f}"
                )
                
            except Exception as e:
                # Fallback: use minimal buffer
                obj.elevation = height_buffer
                logger.warning(f"Failed to correct elevation ({e}), using buffer: z={obj.elevation:.2f}")
    
    def _generate_entity_name(self, prefix: str) -> str:
        """Generate unique entity name.
        
        Args:
            prefix: Prefix for the entity name.
        
        Returns:
            Unique entity name.
        """
        self._entity_counter += 1
        return f"{prefix}_{self._entity_counter}"

    def _register_entity(self, obj: Any, entity_name: str) -> None:
        self._entity_name_map[obj] = entity_name
        self._entity_object_map[entity_name] = obj

    def _queue_lifecycle_event(
        self,
        event_type: int,
        *,
        primary_entity: str,
        description: str,
        secondary_entity: str = "",
        distance: float = 0.0,
        lanelet_id: int = 0,
    ) -> None:
        self._pending_lifecycle_events.append(
            {
                "type": int(event_type),
                "primary_entity": primary_entity,
                "secondary_entity": secondary_entity,
                "distance": float(distance),
                "lanelet_id": int(lanelet_id),
                "description": description,
            }
        )

    def _drain_lifecycle_events(self) -> List[Dict[str, Any]]:
        if not self._pending_lifecycle_events:
            return []

        drained = self._pending_lifecycle_events
        self._pending_lifecycle_events = []
        events: List[Dict[str, Any]] = []
        for payload in drained:
            event = proto.SimulationEvent()
            event.type = payload["type"]
            event.simulation_time = self.simulation_time
            event.primary_entity = payload["primary_entity"]
            event.secondary_entity = payload["secondary_entity"]
            event.distance = payload["distance"]
            event.lanelet_id = payload["lanelet_id"]
            event.description = payload["description"]
            events.append(simulation_event_to_trace_dict(event))
        return events

    def _remember_event(self, event_dict: Dict[str, Any]) -> None:
        event_key = self._event_key(event_dict)
        if event_key not in self._seen_event_keys:
            self._seen_event_keys.add(event_key)
            self.simulation_events.append(event_dict)

    def _parent_scenario_is_running(self, obj: Any) -> bool:
        parent_ref = getattr(obj, "_parentScenario", None)
        if parent_ref is None or not callable(parent_ref):
            return True

        parent = parent_ref()
        if parent is None:
            return False
        if parent is self._root_dynamic_scenario:
            return True
        return bool(getattr(parent, "_isRunning", False))

    def _forget_entity(
        self,
        obj: Any | None,
        entity_name: str | None,
        *,
        stop_behavior: bool = True,
    ) -> None:
        if obj is not None:
            if stop_behavior:
                behavior = getattr(obj, "behavior", None)
                if behavior is not None and getattr(behavior, "_isRunning", False):
                    behavior._stop("entity despawned")

            if hasattr(obj, "_pendingAction"):
                obj._pendingAction = None

            while obj in self.objects:
                self.objects.remove(obj)
            while obj in self.agents:
                self.agents.remove(obj)
            self._runtime_created_objects.discard(obj)
            self._entity_name_map.pop(obj, None)

        if entity_name is not None:
            self._entity_object_map.pop(entity_name, None)
            self._entity_states.pop(entity_name, None)
            self._initialized_npcs.discard(entity_name)

    def _track_runtime_entity(self, obj: Any) -> None:
        entity_name = self._entity_name_map.get(obj)
        if entity_name is None:
            return
        self._runtime_created_objects.add(obj)
        self._queue_lifecycle_event(
            proto.SIM_EVENT_ENTITY_SPAWNED,
            primary_entity=entity_name,
            description=f"{type(obj).__name__} spawned during simulation",
        )

    def _despawn_object(self, obj: Any, *, reason: str) -> None:
        entity_name = self._entity_name_map.get(obj)
        if entity_name is None:
            self._forget_entity(obj, None)
            return
        if entity_name == self._ego_name:
            raise SimulationError("Dynamic despawn of the Ego vehicle is not supported")

        response = self.client.despawn_entity(entity_name, reason=reason)
        description = reason
        if not response.entity_existed:
            description = f"{reason} (entity already absent in SS2)"

        self._queue_lifecycle_event(
            proto.SIM_EVENT_ENTITY_DESPAWNED,
            primary_entity=entity_name,
            description=description,
        )
        self._forget_entity(obj, entity_name)

    def request_entity_despawn(self, obj: Any, *, reason: str = "") -> None:
        """Queue an explicit despawn requested from Scenic authoring code."""
        if obj is None:
            raise SimulationError("Dynamic despawn target cannot be None")

        key = id(obj)
        existing = self._pending_despawns.get(key)
        if existing is None or reason:
            self._pending_despawns[key] = (obj, reason)

    def _process_pending_despawns(self) -> None:
        """Apply explicit despawns queued during Scenic behavior execution."""
        if not self._pending_despawns:
            return

        pending_despawns = list(self._pending_despawns.values())
        self._pending_despawns.clear()

        for obj, reason in pending_despawns:
            if (
                obj not in self.objects
                and obj not in self.agents
                and obj not in self._entity_name_map
            ):
                logger.debug(
                    "Skipping explicit despawn for already-forgotten object %s",
                    type(obj).__name__,
                )
                continue

            self._despawn_object(
                obj,
                reason=reason or "explicit despawn requested from Scenic",
            )

    def _reconcile_dynamic_entity_lifecycle(self) -> None:
        for obj in list(self._runtime_created_objects):
            if not self._parent_scenario_is_running(obj):
                self._despawn_object(
                    obj,
                    reason="parent scenario finished; despawning runtime entity",
                )

    def setup(self) -> None:
        """Initialize simulation in SS2.
        
        Sends Initialize request, spawns all entities, and starts simulation.
        
        Raises:
            SimulationCreationError: If setup fails.
        """
        try:
            # 1. Initialize SS2
            logger.info("Initializing SS2...")
            self.client.initialize(
                step_time=self.timestep,
                map_path=self.map_path,
            )
            
            # 2. Create objects in simulator (calls createObjectInSimulator for each)
            super().setup()
            
            # 3. Start simulation
            logger.info("Starting simulation...")
            self.client.start_simulation()
            self.is_running = True
            
            # 4. Run initialization steps to ensure odometry is published
            # This is necessary because Autoware's automatic_pose_initializer
            # requires continuous odometry updates to detect "vehicle is stopped".
            # Without this, Autoware fails with "The vehicle is not stopped" error.
            # At 50Hz (0.02s timestep), 50 steps = 1 second of simulation time.
            # IMPORTANT: We must send NPC actions during initialization to activate
            # their behaviors (otherwise they remain in "waiting for initializing" state).
            init_steps = 50
            logger.info(f"Running {init_steps} initialization steps for Autoware...")
            for i in range(init_steps):
                # Collect NPC actions to initialize their behaviors
                actions = self._collect_npc_actions()
                response = self.client.update_npc_states(actions)
                self.simulation_time = response.simulation_time
                self.scenario_time = response.scenario_time
                self.is_running = response.is_running
                
                # Check if SS2 terminated during initialization
                if not response.is_running:
                    logger.warning(f"SS2 terminated during init step {i}. simulation_time={self.simulation_time}")
                    break
                    
            logger.info(
                f"Initialization steps complete: sim_time={self.simulation_time:.3f}, "
                f"scenario_time={self.scenario_time:.3f}"
            )
            
            logger.info("Simulation setup complete")
            self._write_bootstrap_marker()
            
        except SimulationError as e:
            raise SimulationCreationError(f"Failed to setup simulation: {e}") from e
    
    def createObjectInSimulator(self, obj) -> None:
        """Create a Scenic object in SS2.
        
        Spawns the entity via the bridge client based on object type.
        
        Args:
            obj: Scenic object to create.
        
        Raises:
            SimulationCreationError: If spawn fails.
        """
        try:
            # Determine object type based on class name
            obj_type = type(obj).__name__
            
            # Skip TrafficLight - it's a logical object, not spawned in simulator
            # Traffic lights are controlled via UpdateTrafficLights API, not spawned
            if obj_type == 'TrafficLight':
                logger.debug(f"Skipping TrafficLight spawn (lanelet_id={getattr(obj, 'lanelet_id', 'unknown')})")
                return
            
            if obj_type == 'EgoVehicle' or getattr(obj, 'is_ego', False):
                self._spawn_ego(obj)
            elif obj_type == 'Pedestrian' or getattr(obj, 'is_pedestrian', False):
                self._spawn_pedestrian(obj)
            else:
                # Default to NPC vehicle
                self._spawn_npc_vehicle(obj)

            if self.is_running:
                self._track_runtime_entity(obj)
                
        except SimulationError as e:
            raise SimulationCreationError(
                f"Failed to spawn {type(obj).__name__}: {e}"
            ) from e
    
    def spawn_entity_during_simulation(self, obj) -> None:
        """Queue an entity to be spawned at the next simulation step.
        
        T12: Enables dynamic entity creation during simulation
        (e.g., from Scenic compose blocks or behavior functions).
        The entity will be spawned at the beginning of the next step().
        
        Args:
            obj: Scenic object to spawn dynamically.
        """
        self._pending_spawns.append(obj)
        logger.info(f"Queued dynamic spawn: {type(obj).__name__}")
    
    def _process_pending_spawns(self) -> None:
        """Process any entities queued for dynamic spawning.
        
        T12: Called at the start of each step() to spawn entities
        that were queued via spawn_entity_during_simulation().
        """
        while self._pending_spawns:
            obj = self._pending_spawns.pop(0)
            try:
                if obj in self.objects:
                    logger.debug(
                        "Skipping queued dynamic spawn for existing object %s",
                        type(obj).__name__,
                    )
                    continue
                self._createObject(obj)
                logger.info(f"Dynamically spawned: {type(obj).__name__}")
            except Exception as e:
                raise SimulationCreationError(
                    f"Failed to dynamically spawn {type(obj).__name__}: {e}"
                ) from e
    
    def _spawn_ego(self, obj) -> None:
        """Spawn Ego vehicle.
        
        Args:
            obj: Scenic Ego object with position, heading, and goal.
        """
        if self._ego_object is not None:
            raise SimulationCreationError("Only one Ego vehicle is allowed")
        
        # Correct elevation from map
        self._correct_object_elevation(obj)
        
        name = getattr(obj, 'name', None) or self._generate_entity_name("ego")
        
        # Get goal pose (required for Ego)
        goal_pose = self._get_goal_pose(obj)
        
        # Create parameters
        params = scenic_object_to_vehicle_params(
            obj,
            name=name,
            asset_key=getattr(obj, 'asset_key', 'lexus_rx450h'),
        )
        initial_pose = scenic_object_to_pose(obj)
        initial_speed = float(getattr(obj, 'speed', 0.0))
        
        # Spawn
        response = self.client.spawn_ego(
            params=params,
            initial_pose=initial_pose,
            goal_pose=goal_pose,
            initial_speed=initial_speed,
        )
        
        # Track
        self._ego_object = obj
        self._ego_name = response.entity_name
        self._register_entity(obj, response.entity_name)
        
        logger.info(f"Spawned Ego: {response.entity_name}")
    
    def _get_goal_pose(self, obj) -> proto.Pose:
        """Get goal pose for Ego vehicle.
        
        Args:
            obj: Scenic object with goal attribute.
        
        Returns:
            Protobuf Pose for goal.
        """
        goal = getattr(obj, 'goal', None)
        
        if goal is None:
            # Default: same as initial position (no movement)
            logger.warning("Ego has no goal set, using initial position")
            return scenic_object_to_pose(obj)
        
        # Goal can be a position tuple or an object with position
        if hasattr(goal, 'position'):
            goal_x = float(goal.position.x)
            goal_y = float(goal.position.y)
            # Check if heading is explicitly set (not just default 0.0)
            explicit_heading = getattr(goal, 'heading', None)
            if explicit_heading is not None:
                goal_heading = float(explicit_heading)
            else:
                # Infer heading from map (lane direction at goal position)
                goal_heading = self._infer_heading_from_map(goal_x, goal_y)
                logger.info(f"Goal heading inferred from map: {goal_heading:.4f} rad")
        elif hasattr(goal, 'x') and hasattr(goal, 'y'):
            goal_x = float(goal.x)
            goal_y = float(goal.y)
            explicit_heading = getattr(goal, 'heading', None)
            if explicit_heading is not None:
                goal_heading = float(explicit_heading)
            else:
                goal_heading = self._infer_heading_from_map(goal_x, goal_y)
                logger.info(f"Goal heading inferred from map: {goal_heading:.4f} rad")
        else:
            # Assume tuple-like
            goal_x = float(goal[0])
            goal_y = float(goal[1])
            if len(goal) > 2:
                goal_heading = float(goal[2])
            else:
                goal_heading = self._infer_heading_from_map(goal_x, goal_y)
                logger.info(f"Goal heading inferred from map: {goal_heading:.4f} rad")
        
        from scenic.simulators.scenario_simulator.bridge.utils import heading_to_quaternion
        
        pose = proto.Pose()
        pose.position.x = goal_x
        pose.position.y = goal_y
        pose.position.z = float(getattr(obj, 'elevation', 0.0))
        qx, qy, qz, qw = heading_to_quaternion(goal_heading)
        pose.orientation.x = qx
        pose.orientation.y = qy
        pose.orientation.z = qz
        pose.orientation.w = qw
        
        return pose
    
    def _infer_heading_from_map(self, x: float, y: float) -> float:
        """Infer heading from map lane direction at given position.
        
        When goal heading is not explicitly specified, this method calculates
        the appropriate heading based on the lane direction at the goal position.
        
        Args:
            x: X coordinate of the position.
            y: Y coordinate of the position.
        
        Returns:
            Scenic heading in radians. Returns 0.0 if lane cannot be found.
        """
        import math
        import numpy as np
        
        if self._network is None:
            logger.warning("Network not loaded, cannot infer heading from map")
            return 0.0
        
        try:
            # Find lane at the given position
            lane, corrected, wp_id = self._network.find_lane_and_correct_position((x, y))
            
            if lane is None or wp_id < 0 or wp_id >= len(lane.way_points) - 1:
                logger.warning(f"Could not find lane at ({x:.2f}, {y:.2f}), using default heading 0.0")
                return 0.0
            
            # Calculate direction from waypoint segment
            wp = lane.way_points
            direction = np.array(wp[wp_id + 1]) - np.array(wp[wp_id])
            yaw = math.atan2(direction[1], direction[0])
            
            # Convert ROS yaw to Scenic heading
            # Scenic: north=0, counter-clockwise positive
            # ROS: east=0, counter-clockwise positive
            # Formula: heading = yaw - π/2 (consistent with quaternion_to_heading)
            heading = yaw - math.pi / 2
            
            # Normalize to [-π, π]
            while heading > math.pi:
                heading -= 2 * math.pi
            while heading < -math.pi:
                heading += 2 * math.pi
            
            logger.debug(f"Inferred heading at ({x:.2f}, {y:.2f}): yaw={math.degrees(yaw):.2f}°, heading={math.degrees(heading):.2f}°")
            return heading
            
        except Exception as e:
            logger.warning(f"Failed to infer heading from map: {e}, using default 0.0")
            return 0.0
    
    def _spawn_npc_vehicle(self, obj) -> None:
        """Spawn NPC vehicle.
        
        Args:
            obj: Scenic NPC vehicle object.
        """
        # Correct elevation from map
        self._correct_object_elevation(obj)
        
        name = getattr(obj, 'name', None) or self._generate_entity_name("npc_vehicle")
        
        params = scenic_object_to_vehicle_params(
            obj,
            name=name,
            asset_key=getattr(obj, 'asset_key', 'hatchback'),
        )
        initial_pose = scenic_object_to_pose(obj)
        initial_speed = float(getattr(obj, 'speed', 0.0))
        
        response = self.client.spawn_npc_vehicle(
            params=params,
            initial_pose=initial_pose,
            initial_speed=initial_speed,
        )
        
        self._register_entity(obj, response.entity_name)
        logger.info(f"Spawned NPC vehicle: {response.entity_name}")
    
    def _spawn_pedestrian(self, obj) -> None:
        """Spawn pedestrian.
        
        Args:
            obj: Scenic pedestrian object.
        """
        # Correct elevation from map
        self._correct_object_elevation(obj)
        
        name = getattr(obj, 'name', None) or self._generate_entity_name("pedestrian")
        
        params = scenic_object_to_pedestrian_params(
            obj,
            name=name,
            asset_key=getattr(obj, 'asset_key', 'human'),  # T5: unified asset_key
        )
        initial_pose = scenic_object_to_pose(obj)
        initial_speed = float(getattr(obj, 'speed', 0.0))
        
        response = self.client.spawn_pedestrian(
            params=params,
            initial_pose=initial_pose,
            initial_speed=initial_speed,
        )
        
        self._register_entity(obj, response.entity_name)
        logger.info(f"Spawned pedestrian: {response.entity_name}")

    def scheduleForAgents(self):
        """Filter agents before action selection to enforce dynamic lifecycle."""
        self._reconcile_dynamic_entity_lifecycle()
        return super().scheduleForAgents()

    def executeActions(self, allActions):
        """Execute Scenic actions, then apply any queued explicit despawns."""
        super().executeActions(allActions)
        self._process_pending_despawns()
    
    def step(self) -> None:
        """Execute one simulation step.
        
        1. Process any pending dynamic entity spawns (T12)
        2. Collect NPC actions (Ego is excluded - controlled by Autoware)
        3. Send UpdateNPCStates request
        4. Update entity states from response
        5. Update time from response (SS2 is SSOT)
        """
        # T12: Process any pending dynamic spawns (§17.2)
        self._process_pending_spawns()
        
        # Collect actions for NPCs only
        actions = self._collect_npc_actions()
        
        # Send update and get new states
        response = self.client.update_npc_states(actions)
        
        # Process traffic lights
        tl_states = self._collect_traffic_light_actions()
        if tl_states:
            self.client.update_traffic_lights(tl_states)
        
        # Update time (SS2 is the Single Source of Truth)
        self.simulation_time = response.simulation_time
        self.scenario_time = response.scenario_time
        self.is_running = response.is_running
        
        previous_entity_names = set(self._entity_states)
        current_entity_names = {state.name for state in response.entity_states}

        frame_events = self._drain_lifecycle_events()
        for event_dict in frame_events:
            self._remember_event(event_dict)

        missing_entity_names = previous_entity_names - current_entity_names
        for entity_name in sorted(missing_entity_names):
            obj = self._entity_object_map.get(entity_name)
            self._forget_entity(obj, entity_name)
            event = proto.SimulationEvent()
            event.type = proto.SIM_EVENT_ENTITY_DESPAWNED
            event.simulation_time = self.simulation_time
            event.primary_entity = entity_name
            event.description = "entity disappeared from SS2 state response"
            event_dict = simulation_event_to_trace_dict(event)
            frame_events.append(event_dict)
            self._remember_event(event_dict)

        # Cache entity states for getProperties
        for state in response.entity_states:
            self._entity_states[state.name] = state

        for event in response.simulation_events:
            event_dict = simulation_event_to_trace_dict(event)
            frame_events.append(event_dict)
            self._remember_event(event_dict)

        self.trace_frames.append(
            {
                "step_index": len(self.trace_frames),
                "simulation_time": self.simulation_time,
                "scenario_time": self.scenario_time,
                "entity_states": [
                    entity_state_to_trace_dict(state)
                    for state in response.entity_states
                ],
                "traffic_light_states": [
                    traffic_light_state_to_trace_dict(state)
                    for state in response.traffic_light_states
                ],
                "simulation_events": frame_events,
            }
        )
        
        logger.debug(
            f"Step complete: sim_time={self.simulation_time:.3f}, "
            f"scenario_time={self.scenario_time:.3f}"
        )
    
    def _collect_npc_actions(self) -> List[proto.NPCAction]:
        """Collect actions for all NPC entities from their behaviors.
        
        Reads _pendingAction from each NPC object (set by behavior's `take` statement)
        and converts them to protobuf NPCAction messages.
        
        Ego is excluded as it's controlled by Autoware.
        
        Returns:
            List of NPCAction messages.
        """
        from scenic.simulators.scenario_simulator.actions import (
            SetPositionAction,
            SetVelocityAction,
            SetAccelerationAction,
            FollowLaneAction,
            FollowTrajectoryAction,
            LaneChangeAction,
            SetWalkingDirectionAction,
            StopWalkingAction,
            WalkToPositionAction,
            # Vehicle off-lane movement actions
            DriveToPositionAction,
            DriveStraightAction,
        )
        from scenic.simulators.scenario_simulator.bridge.converters import (
            create_set_acceleration_action,
            create_follow_lane_action,
            create_follow_trajectory_action,
            create_lane_change_action,
        )
        
        actions = []
        
        for obj in self.objects:
            if obj is self._ego_object:
                # Skip Ego - controlled by Autoware
                continue
            
            # Skip TrafficLight objects - handled by _collect_traffic_light_actions()
            if type(obj).__name__ == 'TrafficLight':
                continue
            
            entity_name = self._entity_name_map.get(obj)
            if entity_name is None:
                continue
            
            # Get pending action from behavior's `take` statement
            pending = getattr(obj, '_pendingAction', None)
            
            if pending is not None:
                # Convert Scenic action to protobuf NPCAction
                if isinstance(pending, SetPositionAction):
                    # Create pose from action parameters
                    pos = pending.position
                    action = create_set_pose_action(entity_name, obj)
                    # Override with action's position if specified
                    if len(pos) >= 2:
                        action.set_pose.pose.position.x = float(pos[0])
                        action.set_pose.pose.position.y = float(pos[1])
                        if len(pos) >= 3:
                            action.set_pose.pose.position.z = float(pos[2])
                    # T9: Reflect heading in orientation when explicitly specified (§17.3)
                    if pending.heading is not None:
                        from scenic.simulators.scenario_simulator.bridge.utils import heading_to_quaternion
                        qx, qy, qz, qw = heading_to_quaternion(pending.heading)
                        action.set_pose.pose.orientation.x = qx
                        action.set_pose.pose.orientation.y = qy
                        action.set_pose.pose.orientation.z = qz
                        action.set_pose.pose.orientation.w = qw
                    actions.append(action)
                    
                elif isinstance(pending, SetVelocityAction):
                    action = create_set_velocity_action(entity_name, pending.velocity)
                    actions.append(action)
                    
                elif isinstance(pending, SetAccelerationAction):
                    action = create_set_acceleration_action(entity_name, pending.acceleration)
                    actions.append(action)
                    
                elif isinstance(pending, FollowLaneAction):
                    action = create_follow_lane_action(
                        entity_name, 
                        pending.target_speed,
                        pending.lanelet_ids if pending.lanelet_ids else None
                    )
                    actions.append(action)
                    
                elif isinstance(pending, FollowTrajectoryAction):
                    action = create_follow_trajectory_action(
                        entity_name,
                        pending.waypoints,
                        pending.times
                    )
                    actions.append(action)
                    
                elif isinstance(pending, LaneChangeAction):
                    action = create_lane_change_action(
                        entity_name,
                        lanelet_id=pending.lanelet_id,
                        direction=pending.direction
                    )
                    actions.append(action)
                
                # Pedestrian-specific actions
                elif isinstance(pending, SetWalkingDirectionAction):
                    # T10: Propagate heading to SS2 via set_pose -> set_velocity (§17.3)
                    # IMPORTANT: set_pose must come FIRST to update heading before
                    # requestWalkStraight() is called by set_velocity processing in SS2.
                    obj.heading = pending.heading
                    pose_action = create_set_pose_action(entity_name, obj)
                    actions.append(pose_action)
                    speed = pending.speed if pending.speed is not None else float(getattr(obj, 'speed', 1.4))
                    vel_action = create_set_velocity_action(entity_name, speed)
                    actions.append(vel_action)
                    
                elif isinstance(pending, StopWalkingAction):
                    # Stop action is equivalent to setting velocity to 0
                    action = create_set_velocity_action(entity_name, 0.0)
                    actions.append(action)
                    
                elif isinstance(pending, WalkToPositionAction):
                    # For walk-to-position, create a trajectory with single waypoint
                    # Calculate heading towards target
                    import math
                    dx = pending.target[0] - obj.position.x
                    dy = pending.target[1] - obj.position.y
                    target_heading = math.atan2(dy, dx)
                    
                    # Create waypoint at target position with calculated heading
                    waypoint = (pending.target[0], pending.target[1], obj.position.z if hasattr(obj.position, 'z') else 0.0, target_heading)
                    action = create_follow_trajectory_action(entity_name, [waypoint], None)
                    actions.append(action)
                    
                    # Also set speed
                    speed_action = create_set_velocity_action(entity_name, pending.speed)
                    actions.append(speed_action)
                
                # Vehicle off-lane movement actions
                elif isinstance(pending, DriveToPositionAction):
                    # For drive-to-position, create proto message for off-lane vehicle movement
                    # Calculate heading towards target if not specified
                    import math
                    if pending.heading is not None:
                        target_heading = pending.heading
                    else:
                        dx = pending.target[0] - obj.position.x
                        dy = pending.target[1] - obj.position.y
                        target_heading = math.atan2(dy, dx)
                    
                    # Create drive_to_position action
                    from scenic.simulators.scenario_simulator.bridge.converters import (
                        create_drive_to_position_action,
                    )
                    action = create_drive_to_position_action(
                        entity_name, 
                        pending.target, 
                        pending.speed, 
                        target_heading
                    )
                    actions.append(action)
                
                elif isinstance(pending, DriveStraightAction):
                    # For drive-straight, create proto message for driving in facing direction
                    from scenic.simulators.scenario_simulator.bridge.converters import (
                        create_drive_straight_action,
                    )
                    action = create_drive_straight_action(
                        entity_name,
                        pending.speed,
                        pending.duration
                    )
                    actions.append(action)
                    
                else:
                    logger.warning(f"Unknown action type: {type(pending).__name__}")
                
                # Mark NPC as initialized (it has received at least one action)
                self._initialized_npcs.add(entity_name)
                
                # Clear pending action after processing
                obj._pendingAction = None
            else:
                # No pending action from behavior.
                # Only send default velocity action if NPC has not been initialized yet.
                # This ensures NPCs exit "waiting for initializing" state, but doesn't
                # interfere with behaviors that use non-velocity actions (e.g., FollowTrajectory).
                if entity_name not in self._initialized_npcs:
                    speed = float(getattr(obj, 'speed', 0.0))
                    action = create_set_velocity_action(entity_name, speed)
                    actions.append(action)
                    self._initialized_npcs.add(entity_name)
                    logger.debug(f"Sending initial velocity action for {entity_name}: speed={speed}")
        
        return actions
    
    def _collect_traffic_light_actions(self) -> List[proto.TrafficLightState]:
        """Collect actions for traffic light entities.
        
        Returns:
            List of TrafficLightState messages.
        """
        from scenic.simulators.scenario_simulator.actions import (
            SetTrafficLightColorAction,
            SetTrafficLightStateAction,
        )
        from scenic.simulators.scenario_simulator.bridge.converters import (
            traffic_light_state_to_proto,
        )
        
        states = []
        
        for obj in self.objects:
            # Check if object is a TrafficLight (by class name for now)
            if type(obj).__name__ != 'TrafficLight':
                continue
            
            # Get pending action
            pending = getattr(obj, '_pendingAction', None)
            
            if pending is not None:
                lanelet_id = int(getattr(obj, 'lanelet_id', 0))
                
                if isinstance(pending, SetTrafficLightColorAction):
                    state = traffic_light_state_to_proto(
                        lanelet_id,
                        color=pending.color
                    )
                    states.append(state)
                    # Update object property for visualization/debugging
                    obj.light_color = pending.color
                    
                elif isinstance(pending, SetTrafficLightStateAction):
                    state = traffic_light_state_to_proto(
                        lanelet_id,
                        color="unknown", # Color will be inferred from string if possible
                        state_string=pending.state_string
                    )
                    states.append(state)
                    obj.state_string = pending.state_string
                    
                # Clear pending action
                obj._pendingAction = None
        
        return states
    
    def getProperties(self, obj, properties) -> Dict[str, Any]:
        """Get properties for a Scenic object from cached state.
        
        Args:
            obj: Scenic object.
            properties: Set of property names to retrieve.
        
        Returns:
            Dictionary of property values.
        """
        from scenic.core.vectors import Vector
        
        entity_name = self._entity_name_map.get(obj)
        
        # Default values for all properties Scenic might request
        defaults = {
            'position': Vector(obj.position.x, obj.position.y) if hasattr(obj, 'position') else Vector(0, 0),
            'elevation': getattr(obj, 'elevation', 0.0),
            'heading': getattr(obj, 'heading', 0.0),
            'yaw': getattr(obj, 'heading', 0.0),
            'pitch': 0.0,
            'roll': 0.0,
            'velocity': Vector(0, 0),
            'speed': 0.0,
            'angularVelocity': Vector(0, 0, 0),
            'angularSpeed': 0.0,
            'acceleration': Vector(0, 0, 0),
            'bounding_box': {
                'length': float(getattr(obj, 'length', 0.0)),
                'width': float(getattr(obj, 'width', 0.0)),
                'height': float(getattr(obj, 'height', 0.0)),
            },
            'lanelet_id': 0,
            'on_lane': False,
            'route_progress': -1.0,
            # Autoware state (only valid for EgoVehicle, empty string for NPCs)
            'autoware_state': "",
        }
        
        # If we have cached state from SS2, use it
        if entity_name is not None:
            state = self._entity_states.get(entity_name)
            if state is not None:
                # Convert state to Scenic properties
                all_props = entity_state_to_scenic_props(state)
                defaults.update(all_props)
        
        # Return only requested properties
        return {k: defaults.get(k, None) for k in properties}
    
    def destroy(self) -> None:
        """Terminate simulation and cleanup.
        """
        cleanup_error = None

        try:
            admin_client_factory = getattr(self, "_admin_client_factory", None)
            if admin_client_factory is not None:
                with admin_client_factory() as admin_client:
                    admin_client.terminate("Scenic simulation cleanup")
        except Exception as exc:
            cleanup_error = SimulationError(
                f"Terminate failed during simulation cleanup: {exc}"
            )
            logger.error("%s", cleanup_error)
        finally:
            self._reset_runtime_state()
            super().destroy()
            logger.info("Simulation destroyed")

        if cleanup_error is not None:
            raise cleanup_error

    def _reset_runtime_state(self) -> None:
        """Drop live run state after SS2 cleanup while preserving artifacts."""
        self.is_running = False
        self._entity_states.clear()
        self._entity_name_map.clear()
        self._entity_object_map.clear()
        self._ego_object = None
        self._ego_name = None
        self._pending_lifecycle_events = []
        self._runtime_created_objects.clear()
        self._initialized_npcs.clear()
        self._pending_spawns = []
        self._pending_despawns = {}

    def _write_bootstrap_marker(self) -> None:
        if self.bootstrap_path is None:
            return
        payload = {
            "simulation_time": self.simulation_time,
            "scenario_time": self.scenario_time,
            "is_running": self.is_running,
        }
        self.bootstrap_path.parent.mkdir(parents=True, exist_ok=True)
        self.bootstrap_path.write_text(
            json.dumps(payload, indent=2, sort_keys=True) + "\n",
            encoding="utf-8",
        )

    @staticmethod
    def _event_key(event: Dict[str, Any]) -> tuple[Any, ...]:
        return (
            event.get("type"),
            round(float(event.get("simulation_time", 0.0)), 6),
            event.get("primary_entity"),
            event.get("secondary_entity"),
            round(float(event.get("distance", 0.0)), 6),
            event.get("lanelet_id"),
            event.get("description"),
        )
