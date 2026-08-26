"""Bridge package for Scenic-SS2 communication.

This package provides ZeroMQ-based communication with ScenarioSimulator v2
and Protobuf message conversion utilities.

Note: Full functionality requires pyzmq to be installed.
"""

# Lazy imports to handle optional pyzmq dependency
def __getattr__(name):
    """Lazy import for module-level attributes."""
    if name == "ScenicBridgeClient":
        from scenic.simulators.scenario_simulator.bridge.zmq_client import ScenicBridgeClient
        return ScenicBridgeClient
    elif name == "heading_to_quaternion":
        from scenic.simulators.scenario_simulator.bridge.utils import heading_to_quaternion
        return heading_to_quaternion
    elif name == "quaternion_to_heading":
        from scenic.simulators.scenario_simulator.bridge.utils import quaternion_to_heading
        return quaternion_to_heading
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "ScenicBridgeClient",
    "heading_to_quaternion",
    "quaternion_to_heading",
]
