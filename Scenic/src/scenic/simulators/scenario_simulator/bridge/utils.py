"""Heading and quaternion conversion utilities for Scenic-SS2 bridge.

Provides conversions between Scenic heading (north=0, counter-clockwise positive)
and ROS quaternion orientation.
"""

import math
from typing import Tuple


def heading_to_quaternion(heading: float) -> Tuple[float, float, float, float]:
    """Convert Scenic heading to ROS quaternion.
    
    Args:
        heading: Scenic heading (radians). North(+Y)=0, counter-clockwise positive.
    
    Returns:
        Tuple of (qx, qy, qz, qw) representing quaternion.
        Only Z-axis rotation is represented.
    
    Example:
        >>> heading_to_quaternion(0.0)  # North-facing
        (0.0, 0.0, 0.7071..., 0.7071...)
        >>> heading_to_quaternion(-math.pi / 2)  # East-facing
        (0.0, 0.0, 0.0, 1.0)
    """
    # Scenic heading → ROS yaw conversion
    # Scenic: north=0, counter-clockwise positive
    # ROS: east=0, counter-clockwise positive
    yaw = heading + math.pi / 2
    
    # Normalize yaw to [-π, π]
    yaw = math.atan2(math.sin(yaw), math.cos(yaw))
    
    # Quaternion conversion (Z-axis rotation)
    qx = 0.0
    qy = 0.0
    qz = math.sin(yaw / 2)
    qw = math.cos(yaw / 2)
    
    return (qx, qy, qz, qw)


def quaternion_to_heading(qx: float, qy: float, qz: float, qw: float) -> float:
    """Convert ROS quaternion to Scenic heading.
    
    Args:
        qx, qy, qz, qw: Quaternion components.
    
    Returns:
        Scenic heading (radians). North(+Y)=0, counter-clockwise positive.
    
    Note:
        Only Z-axis rotation (yaw) is extracted. Roll/pitch are ignored.
    """
    # Quaternion → yaw (Z-axis rotation angle)
    siny_cosp = 2 * (qw * qz + qx * qy)
    cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    
    # ROS yaw → Scenic heading conversion
    heading = yaw - math.pi / 2
    
    # Normalize heading to [0, 2π)
    heading = heading % (2 * math.pi)
    
    return heading
