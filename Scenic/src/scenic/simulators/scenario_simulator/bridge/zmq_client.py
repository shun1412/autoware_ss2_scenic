"""ZeroMQ clients for Scenic-SS2 communication."""

import logging
from typing import Any, List, Optional

try:
    import zmq
except ImportError as e:
    raise ModuleNotFoundError(
        'ScenarioSimulator scenarios require the "pyzmq" Python package'
    ) from e

from scenic.simulators.scenario_simulator.bridge.proto import scenic_api_schema_pb2 as proto
from scenic.simulators.scenario_simulator.bridge.proto.version import (
    SCENIC_API_SCHEMA_VERSION,
)

logger = logging.getLogger(__name__)


class ConnectionTimeoutError(Exception):
    """Raised when ZMQ connection times out."""
    pass


class ProtobufError(Exception):
    """Raised when Protobuf serialization/deserialization fails."""
    pass


class SimulationError(Exception):
    """Raised when SS2 returns an error response."""
    pass


class SchemaVersionError(SimulationError):
    """Raised when the bridge protocol version is missing or mismatched."""

    pass


class _BaseScenicClient:
    """Shared REQ-REP client transport for Scenic bridge endpoints."""

    DEFAULT_TIMEOUT_MS = 300000  # 300 seconds (5 minutes)

    def __init__(
        self,
        address: str,
        port: int,
        *,
        timeout_ms: Optional[int] = None,
    ):
        self.address = address
        self.port = port
        self.timeout_ms = (
            timeout_ms if timeout_ms is not None else self.DEFAULT_TIMEOUT_MS
        )
        self._context = zmq.Context()
        self._socket = self._context.socket(zmq.REQ)
        self._socket.setsockopt(zmq.RCVTIMEO, self.timeout_ms)
        self._socket.setsockopt(zmq.SNDTIMEO, self.timeout_ms)
        self._socket.setsockopt(zmq.LINGER, 0)

        endpoint = f"tcp://{address}:{port}"
        logger.info("Connecting to SS2 at %s", endpoint)
        self._socket.connect(endpoint)
        self._connected = True

    def send_request(self, request: proto.ScenicRequest) -> proto.ScenicResponse:
        """Send a raw ScenicRequest and decode the ScenicResponse."""
        if not self._connected:
            raise ConnectionTimeoutError("Client is not connected")

        try:
            data = request.SerializeToString()
            self._socket.send(data)
            response_data = self._socket.recv()
            response = proto.ScenicResponse()
            response.ParseFromString(response_data)
            return response

        except zmq.error.Again:
            self._connected = False
            raise ConnectionTimeoutError(
                f"Communication timeout after {self.timeout_ms}ms"
            )
        except Exception as e:
            raise ProtobufError(f"Protobuf error: {e}") from e
    
    @staticmethod
    def _check_result(result: proto.Result, operation: str) -> None:
        """Check result and raise error if not successful."""
        if not result.success:
            raise SimulationError(f"{operation} failed: {result.description}")

    def close(self) -> None:
        """Close ZMQ resources for this client."""
        if self._socket:
            self._socket.close()
            self._socket = None
        if self._context:
            self._context.term()
            self._context = None
        self._connected = False
        try:
            logger.info("ZMQ connection closed")
        except Exception:
            pass

    def __del__(self):
        """Cleanup on deletion."""
        try:
            self.close()
        except Exception:
            pass

    def __enter__(self):
        """Context manager entry."""
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.close()
        return False


class ScenicBridgeClient(_BaseScenicClient):
    """ZeroMQ client for Scenic simulation requests."""

    def __init__(
        self,
        address: str = "127.0.0.1",
        port: int = 5556,
        timeout_ms: int = None,
        expected_api_schema_version: Optional[str] = None,
        require_exact_version_match: bool = True,
    ):
        super().__init__(address, port, timeout_ms=timeout_ms)
        self.expected_api_schema_version = (
            expected_api_schema_version or SCENIC_API_SCHEMA_VERSION
        )
        self.require_exact_version_match = require_exact_version_match

    def configure_protocol(
        self,
        *,
        expected_api_schema_version: Optional[str] = None,
        require_exact_version_match: Optional[bool] = None,
    ) -> None:
        """Update protocol version expectations for future requests."""
        if expected_api_schema_version is not None:
            self.expected_api_schema_version = expected_api_schema_version
        if require_exact_version_match is not None:
            self.require_exact_version_match = require_exact_version_match

    def _validate_schema_version(self, actual: str, operation: str) -> None:
        """Validate a response schema version against the configured expectation."""
        if not self.require_exact_version_match:
            return
        if not actual:
            raise SchemaVersionError(
                f"{operation} response did not include api_schema_version"
            )
        if actual != self.expected_api_schema_version:
            raise SchemaVersionError(
                f"{operation} response schema mismatch: "
                f"expected {self.expected_api_schema_version}, got {actual}"
            )
    
    # ===== High-level API methods =====
    
    def initialize(self, step_time: float, map_path: str) -> proto.InitializeResponse:
        """Send Initialize request.
        
        Args:
            step_time: Simulation step time in seconds.
            map_path: Path to Lanelet2 map file.
        
        Returns:
            InitializeResponse message.
        
        Raises:
            SimulationError: If initialization fails.
        """
        request = proto.ScenicRequest()
        request.initialize.step_time = step_time
        request.initialize.map_path = str(map_path)  # Convert to str for Protobuf
        
        response = self.send_request(request)
        self._check_result(response.initialize.result, "Initialize")
        self._validate_schema_version(
            response.initialize.api_schema_version,
            "Initialize",
        )

        logger.info(f"Initialized with step_time={step_time}, map_path={map_path}")
        return response.initialize
    
    def spawn_ego(
        self,
        params: proto.VehicleParameters,
        initial_pose: proto.Pose,
        goal_pose: proto.Pose,
        initial_speed: float = 0.0,
    ) -> proto.SpawnEgoResponse:
        """Send SpawnEgo request.
        
        Args:
            params: Vehicle parameters.
            initial_pose: Initial pose.
            goal_pose: Goal pose for Autoware.
            initial_speed: Initial speed (default 0.0).
        
        Returns:
            SpawnEgoResponse message.
        
        Raises:
            SimulationError: If spawn fails.
        """
        request = proto.ScenicRequest()
        request.spawn_ego.parameters.CopyFrom(params)
        request.spawn_ego.initial_pose.CopyFrom(initial_pose)
        request.spawn_ego.goal_pose.CopyFrom(goal_pose)
        request.spawn_ego.initial_speed = initial_speed
        
        response = self.send_request(request)
        self._check_result(response.spawn_ego.result, "SpawnEgo")
        
        logger.info(f"Spawned Ego: {response.spawn_ego.entity_name}")
        return response.spawn_ego
    
    def spawn_npc_vehicle(
        self,
        params: proto.VehicleParameters,
        initial_pose: proto.Pose,
        initial_speed: float = 0.0,
    ) -> proto.SpawnNPCVehicleResponse:
        """Send SpawnNPCVehicle request.
        
        Args:
            params: Vehicle parameters.
            initial_pose: Initial pose.
            initial_speed: Initial speed (default 0.0).
        
        Returns:
            SpawnNPCVehicleResponse message.
        
        Raises:
            SimulationError: If spawn fails.
        """
        request = proto.ScenicRequest()
        request.spawn_npc_vehicle.parameters.CopyFrom(params)
        request.spawn_npc_vehicle.initial_pose.CopyFrom(initial_pose)
        request.spawn_npc_vehicle.initial_speed = initial_speed
        
        response = self.send_request(request)
        self._check_result(response.spawn_npc_vehicle.result, "SpawnNPCVehicle")
        
        logger.info(f"Spawned NPC vehicle: {response.spawn_npc_vehicle.entity_name}")
        return response.spawn_npc_vehicle
    
    def spawn_pedestrian(
        self,
        params: proto.PedestrianParameters,
        initial_pose: proto.Pose,
        initial_speed: float = 0.0,
    ) -> proto.SpawnPedestrianResponse:
        """Send SpawnPedestrian request.
        
        Args:
            params: Pedestrian parameters.
            initial_pose: Initial pose.
            initial_speed: Initial speed (default 0.0).
        
        Returns:
            SpawnPedestrianResponse message.
        
        Raises:
            SimulationError: If spawn fails.
        """
        request = proto.ScenicRequest()
        request.spawn_pedestrian.parameters.CopyFrom(params)
        request.spawn_pedestrian.initial_pose.CopyFrom(initial_pose)
        request.spawn_pedestrian.initial_speed = initial_speed
        
        response = self.send_request(request)
        self._check_result(response.spawn_pedestrian.result, "SpawnPedestrian")
        
        logger.info(f"Spawned pedestrian: {response.spawn_pedestrian.entity_name}")
        return response.spawn_pedestrian
    
    def start_simulation(self) -> proto.StartSimulationResponse:
        """Send StartSimulation request.
        
        Returns:
            StartSimulationResponse message.
        
        Raises:
            SimulationError: If start fails.
        """
        request = proto.ScenicRequest()
        # StartSimulationRequest has no fields
        request.start_simulation.SetInParent()
        
        response = self.send_request(request)
        self._check_result(response.start_simulation.result, "StartSimulation")
        
        logger.info("Simulation started")
        return response.start_simulation
    
    def update_npc_states(
        self,
        actions: List[proto.NPCAction],
    ) -> proto.UpdateNPCStatesResponse:
        """Send UpdateNPCStates request.
        
        Args:
            actions: List of NPC actions to execute.
        
        Returns:
            UpdateNPCStatesResponse with entity states and timing.
        
        Raises:
            SimulationError: If update fails.
        """
        request = proto.ScenicRequest()
        request.update_npc_states.actions.extend(actions)
        
        response = self.send_request(request)
        self._check_result(response.update_npc_states.result, "UpdateNPCStates")
        
        logger.debug(
            f"Updated NPC states: sim_time={response.update_npc_states.simulation_time:.3f}, "
            f"scenario_time={response.update_npc_states.scenario_time:.3f}"
        )
        return response.update_npc_states
    
    def update_traffic_lights(
        self,
        states: List[proto.TrafficLightState],
    ) -> proto.UpdateTrafficLightsResponse:
        """Send UpdateTrafficLights request.
        
        Args:
            states: List of traffic light states to set.
        
        Returns:
            UpdateTrafficLightsResponse message.
        
        Raises:
            SimulationError: If update fails.
        """
        request = proto.ScenicRequest()
        request.update_traffic_lights.traffic_light_states.extend(states)
        
        response = self.send_request(request)
        self._check_result(response.update_traffic_lights.result, "UpdateTrafficLights")
        
        logger.debug(f"Updated {len(states)} traffic lights")
        return response.update_traffic_lights
    
    def get_traffic_lights(
        self,
        lanelet_ids: List[int],
    ) -> proto.GetTrafficLightsResponse:
        """Send GetTrafficLights request.
        
        Args:
            lanelet_ids: List of lanelet IDs to query.
        
        Returns:
            GetTrafficLightsResponse with traffic light states.
        
        Raises:
            SimulationError: If query fails.
        """
        request = proto.ScenicRequest()
        request.get_traffic_lights.lanelet_ids.extend(lanelet_ids)
        
        response = self.send_request(request)
        self._check_result(response.get_traffic_lights.result, "GetTrafficLights")
        
        return response.get_traffic_lights

    def despawn_entity(
        self,
        entity_name: str,
        *,
        reason: str = "",
    ) -> proto.DespawnEntityResponse:
        """Send a DespawnEntity request.

        Args:
            entity_name: Name of the entity to remove from SS2.
            reason: Optional operator-readable reason for the despawn.

        Returns:
            DespawnEntityResponse message.

        Raises:
            SimulationError: If despawn fails.
        """
        request = proto.ScenicRequest()
        request.despawn_entity.entity_name = entity_name
        request.despawn_entity.reason = reason

        response = self.send_request(request)
        self._check_result(response.despawn_entity.result, "DespawnEntity")

        logger.info(
            "Despawned entity %s (existed=%s)",
            entity_name,
            response.despawn_entity.entity_existed,
        )
        return response.despawn_entity
    
    def terminate(self, reason: str = "Scenario completed") -> proto.TerminateResponse:
        """Send Terminate request.
        
        Args:
            reason: Reason for termination.
        
        Returns:
            TerminateResponse message.
        
        Raises:
            SimulationError: If termination fails.
        """
        request = proto.ScenicRequest()
        request.terminate.reason = reason
        
        response = self.send_request(request)
        self._check_result(response.terminate.result, "Terminate")
        
        logger.info(f"Simulation terminated: {reason}")
        return response.terminate


class ScenicAdminClient(_BaseScenicClient):
    """Short-lived admin client for cleanup-oriented SS2 requests."""

    def __init__(
        self,
        address: str = "127.0.0.1",
        port: int = 5557,
        *,
        timeout_ms: int = None,
    ):
        super().__init__(address, port, timeout_ms=timeout_ms)

    def terminate(self, reason: str = "Scenario completed") -> proto.TerminateResponse:
        """Send a Terminate request through the admin endpoint."""
        request = proto.ScenicRequest()
        request.terminate.reason = reason

        response = self.send_request(request)
        if response.WhichOneof("response") != "terminate":
            raise SimulationError(
                "Terminate failed: admin endpoint returned unexpected response type"
            )
        self._check_result(response.terminate.result, "Terminate")
        logger.info("Admin terminate completed: %s", reason)
        return response.terminate
