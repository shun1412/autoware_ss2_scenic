"""ScenarioSimulator v2 simulator package for Scenic.

This package provides Scenic integration with ScenarioSimulator v2,
enabling Scenic scenarios to run with AWSIM and Autoware.

Usage:
    from scenic.simulators.scenario_simulator import ScenarioSimulatorSimulator
    
    simulator = ScenarioSimulatorSimulator(
        map_path="/path/to/map.osm",
        ss2_address="127.0.0.1",
        ss2_port=5556,
    )

Or in a Scenic file:
    param map = localPath("./lanelet2_map.osm")
    model scenic.simulators.scenario_simulator.model

Note: This package requires pyzmq to be installed for full functionality.
"""

# Lazy imports to avoid issues with optional dependencies
def __getattr__(name):
    """Lazy import for module-level attributes."""
    if name == "ScenarioSimulatorSimulator":
        from scenic.simulators.scenario_simulator.simulator import ScenarioSimulatorSimulator
        return ScenarioSimulatorSimulator
    elif name == "ScenarioSimulatorSimulation":
        from scenic.simulators.scenario_simulator.simulation import ScenarioSimulatorSimulation
        return ScenarioSimulatorSimulation
    elif name in ("SetPositionAction", "SetVelocityAction", "SetAccelerationAction",
                  "FollowLaneAction", "FollowTrajectoryAction", "LaneChangeAction"):
        from scenic.simulators.scenario_simulator import actions
        return getattr(actions, name)
    elif name == "Network":
        from scenic.simulators.scenario_simulator.network import Network
        return Network
    elif name == "load_map":
        from scenic.simulators.scenario_simulator.network import load_map
        return load_map
    elif name == "TrafficLane":
        from scenic.simulators.scenario_simulator.traffic_lane import TrafficLane
        return TrafficLane
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    # Simulator classes
    "ScenarioSimulatorSimulator",
    "ScenarioSimulatorSimulation",
    # Actions
    "SetPositionAction",
    "SetVelocityAction",
    "SetAccelerationAction",
    "FollowLaneAction",
    "FollowTrajectoryAction",
    "LaneChangeAction",
    # Network
    "Network",
    "load_map",
    "TrafficLane",
]
