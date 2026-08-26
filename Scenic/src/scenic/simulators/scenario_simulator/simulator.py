"""Simulator interface for ScenarioSimulator v2.

This module provides the main entry point for running Scenic scenarios
on ScenarioSimulator v2 with AWSIM and Autoware.
"""

import logging
from typing import Optional

from scenic.domains.driving.simulators import DrivingSimulator
from scenic.simulators.scenario_simulator.bridge.zmq_client import (
    ScenicAdminClient,
    ScenicBridgeClient,
)
from scenic.simulators.scenario_simulator.simulation import ScenarioSimulatorSimulation
from scenic.simulators.scenario_simulator.bridge.proto.version import (
    SCENIC_API_SCHEMA_VERSION,
)

logger = logging.getLogger(__name__)


class ScenarioSimulatorSimulator(DrivingSimulator):
    """Scenic simulator interface for ScenarioSimulator v2.
    
    This class handles connection to SS2 and creates simulation instances
    for running Scenic scenarios.
    
    Attributes:
        map_path: Path to Lanelet2 map file.
        ss2_address: SS2 server address.
        ss2_port: SS2 server port.
        timestep: Simulation timestep in seconds.
    """
    
    def __init__(
        self,
        map_path: str,
        ss2_address: str = "127.0.0.1",
        ss2_port: int = 5556,
        ss2_admin_port: int = 5557,
        timestep: float = 0.02,
        zmq_timeout_ms: Optional[int] = None,
        expected_api_schema_version: Optional[str] = None,
        require_exact_version_match: bool = True,
    ):
        """Initialize the ScenarioSimulator interface.
        
        Args:
            map_path: Path to Lanelet2 map file (.osm).
            ss2_address: SS2 ZMQ server address.
            ss2_port: SS2 ZMQ server port.
            ss2_admin_port: SS2 admin ZMQ server port.
            timestep: Simulation timestep in seconds (default 0.02 = 50Hz).
            zmq_timeout_ms: ZMQ communication timeout in milliseconds.
                            Defaults to ScenicBridgeClient.DEFAULT_TIMEOUT_MS.
        """
        super().__init__()
        self.map_path = map_path
        self.ss2_address = ss2_address
        self.ss2_port = ss2_port
        self.ss2_admin_port = ss2_admin_port
        self.timestep = timestep
        self.zmq_timeout_ms = (
            zmq_timeout_ms
            if zmq_timeout_ms is not None
            else ScenicBridgeClient.DEFAULT_TIMEOUT_MS
        )
        self.expected_api_schema_version = (
            expected_api_schema_version or SCENIC_API_SCHEMA_VERSION
        )
        self.require_exact_version_match = require_exact_version_match
        self.bootstrap_path: Optional[str] = None
        
        # T18: Create ZMQ client with configurable timeout (§17.2)
        self.client = ScenicBridgeClient(
            ss2_address,
            ss2_port,
            timeout_ms=self.zmq_timeout_ms,
            expected_api_schema_version=self.expected_api_schema_version,
            require_exact_version_match=self.require_exact_version_match,
        )
        
        logger.info(
            f"ScenarioSimulatorSimulator initialized: "
            f"map={map_path}, address={ss2_address}:{ss2_port}, "
            f"admin_port={ss2_admin_port}, timestep={timestep}"
        )

    def create_admin_client(self) -> ScenicAdminClient:
        """Create a short-lived admin client for SS2 cleanup requests."""
        return ScenicAdminClient(
            self.ss2_address,
            self.ss2_admin_port,
            timeout_ms=self.zmq_timeout_ms,
        )

    def configure_protocol(
        self,
        *,
        expected_api_schema_version: Optional[str] = None,
        require_exact_version_match: Optional[bool] = None,
    ) -> None:
        """Update protocol expectations for this simulator instance."""
        if expected_api_schema_version is not None:
            self.expected_api_schema_version = expected_api_schema_version
        if require_exact_version_match is not None:
            self.require_exact_version_match = require_exact_version_match
        self.client.configure_protocol(
            expected_api_schema_version=expected_api_schema_version,
            require_exact_version_match=require_exact_version_match,
        )

    def configure_run(
        self,
        *,
        bootstrap_path: Optional[str] = None,
    ) -> None:
        """Configure per-run artifact hooks for the next simulation instance."""
        self.bootstrap_path = bootstrap_path
    
    def createSimulation(self, scene, *, timestep: Optional[float] = None, **kwargs):
        """Create a simulation instance for the given scene.
        
        Args:
            scene: Scenic scene to simulate.
            timestep: Optional timestep override (should match simulator timestep).
            **kwargs: Additional arguments passed to simulation.
        
        Returns:
            ScenarioSimulatorSimulation instance.
        
        Raises:
            RuntimeError: If timestep doesn't match simulator configuration.
        """
        if timestep is not None and timestep != self.timestep:
            raise RuntimeError(
                f"Cannot customize timestep for individual simulations; "
                f"set timestep when creating the ScenarioSimulatorSimulator instead. "
                f"(requested={timestep}, configured={self.timestep})"
            )
        
        return ScenarioSimulatorSimulation(
            scene,
            client=self.client,
            admin_client_factory=self.create_admin_client,
            map_path=self.map_path,
            timestep=self.timestep,
            bootstrap_path=self.bootstrap_path,
            **kwargs,
        )
    
    def destroy(self) -> None:
        """Release resources and close connections."""
        if self.client:
            self.client.close()
            self.client = None
        super().destroy()
        logger.info("ScenarioSimulatorSimulator destroyed")
