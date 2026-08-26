"""Coordinate and geometry utilities for ScenarioSimulator.

Provides utilities for:
- Heading/yaw angle conversions between Scenic and ROS
- Quaternion conversions
- Geometry operations for lane projection
"""

import math
from typing import Tuple

import numpy as np

from scenic.core.geometry import normalizeAngle
from scenic.core.vectors import Vector


def to_scenic_heading_angle(yaw: float) -> float:
    """Convert ROS yaw angle to Scenic heading.
    
    ROS convention: East(+X)=0, counter-clockwise positive.
    Scenic convention: North(+Y)=0, clockwise positive.
    
    Args:
        yaw: ROS yaw angle in radians.
    
    Returns:
        Scenic heading angle in radians, normalized to [-π, π].
    """
    return normalizeAngle(yaw - math.pi / 2)


def to_ros_heading_angle(heading: float) -> float:
    """Convert Scenic heading to ROS yaw angle.
    
    Scenic convention: North(+Y)=0, clockwise positive.
    ROS convention: East(+X)=0, counter-clockwise positive.
    
    Args:
        heading: Scenic heading in radians.
    
    Returns:
        ROS yaw angle in radians, normalized to [-π, π].
    """
    return normalizeAngle(heading + math.pi / 2)


def quaternion_to_euler(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    """Convert quaternion to Euler angles (roll, pitch, yaw).
    
    Args:
        qx, qy, qz, qw: Quaternion components.
    
    Returns:
        Tuple of (roll, pitch, yaw) in radians.
    """
    # Roll (x-axis rotation)
    sinr_cosp = 2 * (qw * qx + qy * qz)
    cosr_cosp = 1 - 2 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    
    # Pitch (y-axis rotation)
    sinp = 2 * (qw * qy - qz * qx)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)
    
    # Yaw (z-axis rotation)
    siny_cosp = 2 * (qw * qz + qx * qy)
    cosy_cosp = 1 - 2 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    
    return (roll, pitch, yaw)


def euler_to_quaternion(roll: float, pitch: float, yaw: float) -> Tuple[float, float, float, float]:
    """Convert Euler angles to quaternion.
    
    Args:
        roll: Roll angle in radians (rotation around x-axis).
        pitch: Pitch angle in radians (rotation around y-axis).
        yaw: Yaw angle in radians (rotation around z-axis).
    
    Returns:
        Tuple of (qx, qy, qz, qw).
    """
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    
    return (qx, qy, qz, qw)


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """Convert yaw angle to quaternion (z-axis only rotation).
    
    Args:
        yaw: Yaw angle in radians.
    
    Returns:
        Tuple of (qx, qy, qz, qw).
    """
    return euler_to_quaternion(0, 0, yaw)


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-π, π].
    
    Args:
        angle: Angle in radians.
    
    Returns:
        Normalized angle in [-π, π].
    """
    return math.atan2(math.sin(angle), math.cos(angle))


def normalize_heading(heading: float) -> float:
    """Normalize Scenic heading to [0, 2π).
    
    Args:
        heading: Scenic heading in radians.
    
    Returns:
        Normalized heading in [0, 2π).
    """
    return heading % (2 * math.pi)


# ============================================================
# Geometry utilities for lane operations
# ============================================================

def distance_point_to_segment_2d(px, py, x1, y1, x2, y2):
    """Distance from point to line segment in 2D.
    
    Args:
        px, py: Point coordinates.
        x1, y1: Segment start.
        x2, y2: Segment end.
    
    Returns:
        Tuple of (distance, projection_inside_segment).
    """
    line = np.array([x2 - x1, y2 - y1])
    if np.allclose(line, 0):
        return np.hypot(px - x1, py - y1), True
    
    t = np.dot([px - x1, py - y1], line) / np.dot(line, line)
    projection_inside = 0 <= t <= 1
    t = max(0, min(1, t))
    proj = np.array([x1, y1]) + t * line
    
    return np.linalg.norm([px - proj[0], py - proj[1]]), projection_inside


def project_point_to_line_3d(P, A, B):
    """Project point onto 3D line segment.
    
    When P has z=0, calculation is done in 2D and z is interpolated.
    
    Args:
        P: Point to project (x, y, z).
        A: Segment start (x, y, z).
        B: Segment end (x, y, z).
    
    Returns:
        Tuple of (projected_point, projection_inside_segment).
    """
    p = np.array(P)
    a = np.array(A)
    b = np.array(B)
    
    if len(p) == 3 and p[2] == 0:
        # When elevation of P is 0, calculate in 2D then interpolate
        p2, a2, b2 = p[0:2], a[0:2], b[0:2]
        proj2d, proj_inside = project_point_to_line_3d(p2, a2, b2)
        ab2 = b2 - a2
        norm_ab2 = np.linalg.norm(ab2)
        if norm_ab2 < 1e-9:
            return a, True
        
        if np.dot(proj2d - a2, ab2) < 0:
            t = np.linalg.norm(proj2d - b2) / norm_ab2
            return b + t * (a - b), proj_inside
        else:
            t = np.linalg.norm(proj2d - a2) / norm_ab2
            return a + t * (b - a), proj_inside
    
    ab = b - a
    if np.allclose(ab, 0):
        return a, True
    
    t = np.dot(p - a, ab) / np.dot(ab, ab)
    proj_inside = 0 <= t <= 1
    proj = a + t * ab
    return proj, proj_inside


def find_lane_with_highest_elevation(lanes):
    """Find the lane with highest starting elevation.
    
    Args:
        lanes: List of TrafficLane objects.
    
    Returns:
        Lane with highest elevation.
    """
    max_z = -float('inf')
    result = None
    for lane in lanes:
        if lane.way_points[0][2] > max_z:
            max_z = lane.way_points[0][2]
            result = lane
    return result
