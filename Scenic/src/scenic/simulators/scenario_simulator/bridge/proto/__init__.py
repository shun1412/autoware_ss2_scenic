"""Proto package for Scenic-SS2 communication.

Contains the generated Protobuf bindings for scenic_api_schema.
"""

import os


os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")

from scenic.simulators.scenario_simulator.bridge.proto.scenic_api_schema_pb2 import *
