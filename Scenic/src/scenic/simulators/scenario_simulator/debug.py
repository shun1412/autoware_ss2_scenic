#!/usr/bin/env python3
"""Debug utilities for ScenarioSimulator integration.

Provides visualization tools for inspecting road networks and scenarios.

Usage:
    python -m scenic.simulators.scenario_simulator.debug /path/to/map.osm
    
Or in Python:
    from scenic.simulators.scenario_simulator.debug import plot_network
    plot_network(network)
"""

import sys
from typing import List, Optional, Tuple

try:
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MplPolygon
    from matplotlib.collections import PatchCollection
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False


def plot_network(network, show_labels: bool = False, figsize=(20, 20), save_path: Optional[str] = None):
    """Visualize the road network.
    
    Args:
        network: Network object to visualize.
        show_labels: Whether to show lane IDs.
        figsize: Figure size tuple.
        save_path: If provided, save to this path instead of showing.
    
    Returns:
        matplotlib figure and axes.
    """
    if not HAS_MATPLOTLIB:
        raise ImportError("matplotlib is required for visualization")
    
    from scenic.simulators.scenario_simulator.traffic_lane import TurnDirection
    
    fig, ax = plt.subplots(figsize=figsize)
    
    patches = []
    colors = []
    
    for lane in network.traffic_lanes:
        # Get 2D polygon coordinates
        poly_coords = lane.left_coords + lane.right_coords[::-1]
        poly_2d = [(x, y) for (x, y, _) in poly_coords]
        
        if len(poly_2d) >= 3:
            patch = MplPolygon(poly_2d, closed=True)
            patches.append(patch)
            
            # Color by turn direction
            if lane.turn_direction == TurnDirection.LEFT:
                colors.append('lightblue')
            elif lane.turn_direction == TurnDirection.RIGHT:
                colors.append('lightgreen')
            elif lane.turn_direction == TurnDirection.STRAIGHT:
                colors.append('lightyellow')
            else:
                colors.append('lightgray')
    
    # Add patches
    collection = PatchCollection(patches, alpha=0.6, edgecolor='black', linewidth=0.5)
    collection.set_facecolor(colors)
    ax.add_collection(collection)
    
    # Plot center lines
    for lane in network.traffic_lanes:
        waypoints = lane.get_2d_waypoints()
        if len(waypoints) >= 2:
            xs, ys = zip(*waypoints)
            ax.plot(xs, ys, 'b-', linewidth=0.5, alpha=0.5)
            
            if show_labels:
                mid_idx = len(waypoints) // 2
                ax.annotate(str(lane.id), waypoints[mid_idx], fontsize=6)
    
    ax.set_aspect('equal')
    ax.autoscale()
    ax.set_xlabel('X (meters)')
    ax.set_ylabel('Y (meters)')
    ax.set_title(f'Road Network ({len(network.traffic_lanes)} lanes)')
    ax.grid(True, alpha=0.3)
    
    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"Saved to {save_path}")
    
    return fig, ax


def plot_lanes(lanes, point1=None, point2=None, figsize=(20, 20), save_path: Optional[str] = None):
    """Visualize specific lanes.
    
    Args:
        lanes: List of TrafficLane objects.
        point1: Optional point to highlight (x, y).
        point2: Optional second point to highlight (x, y).
        figsize: Figure size.
        save_path: If provided, save to this path.
    
    Returns:
        matplotlib figure and axes.
    """
    if not HAS_MATPLOTLIB:
        raise ImportError("matplotlib is required for visualization")
    
    fig, ax = plt.subplots(figsize=figsize)
    
    for lane in lanes:
        # Plot center line
        center_x, center_y = zip(*[(x, y) for x, y, _ in lane.way_points])
        ax.plot(center_x, center_y, 'g-', linewidth=2)
        ax.scatter(center_x, center_y, c='green', s=10)
    
    if point1:
        ax.plot(point1[0], point1[1], 'rx', markersize=10, label='Point 1')
    if point2:
        ax.plot(point2[0], point2[1], 'bo', markersize=10, label='Point 2')
    
    ax.set_title(f"Traffic Lanes ({len(lanes)} lanes)")
    ax.set_xlabel("X (meters)")
    ax.set_ylabel("Y (meters)")
    ax.axis('equal')
    ax.grid(True)
    
    if point1 or point2:
        ax.legend()
    
    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"Saved to {save_path}")
    
    return fig, ax


def plot_region(region, figsize=(20, 20), save_path: Optional[str] = None):
    """Visualize a Scenic PolygonalRegion.
    
    Args:
        region: PolygonalRegion to visualize.
        figsize: Figure size.
        save_path: If provided, save to this path.
    
    Returns:
        matplotlib figure and axes.
    """
    if not HAS_MATPLOTLIB:
        raise ImportError("matplotlib is required for visualization")
    
    fig, ax = plt.subplots(figsize=figsize)
    
    # Get polygon from region
    if hasattr(region, 'polygons'):
        for polygon in region.polygons:
            x, y = polygon.exterior.xy
            ax.fill(x, y, alpha=0.5, edgecolor='black', linewidth=0.5)
    elif hasattr(region, 'polygon'):
        x, y = region.polygon.exterior.xy
        ax.fill(x, y, alpha=0.5, edgecolor='black', linewidth=0.5)
    
    ax.set_aspect('equal')
    ax.autoscale()
    ax.set_xlabel('X (meters)')
    ax.set_ylabel('Y (meters)')
    ax.set_title('Road Region')
    ax.grid(True, alpha=0.3)
    
    if save_path:
        fig.savefig(save_path, dpi=150, bbox_inches='tight')
        print(f"Saved to {save_path}")
    
    return fig, ax


def print_network_stats(network):
    """Print statistics about the network.
    
    Args:
        network: Network object.
    """
    print("=" * 50)
    print("Network Statistics")
    print("=" * 50)
    print(f"Total lanes: {len(network.traffic_lanes)}")
    print(f"Vehicle lanes: {len(network.extract_vehicle_lanes())}")
    print(f"Non-intersection lanes: {len(network.extract_non_intersection_lanes())}")
    print(f"Intersection lanes: {len(network.extract_intersection_lanes())}")
    
    # Coordinate bounds
    all_x = []
    all_y = []
    for lane in network.traffic_lanes:
        for wp in lane.way_points:
            all_x.append(wp[0])
            all_y.append(wp[1])
    
    if all_x and all_y:
        print(f"\nBounding box:")
        print(f"  X: {min(all_x):.2f} to {max(all_x):.2f}")
        print(f"  Y: {min(all_y):.2f} to {max(all_y):.2f}")
    print("=" * 50)


def main():
    """Command-line entry point."""
    import argparse
    
    parser = argparse.ArgumentParser(description="Visualize Lanelet2/OSM road network")
    parser.add_argument("map_path", help="Path to .osm map file")
    parser.add_argument("-o", "--output", help="Save image to file instead of showing")
    parser.add_argument("-l", "--labels", action="store_true", help="Show lane IDs")
    parser.add_argument("-s", "--stats", action="store_true", help="Print network statistics")
    args = parser.parse_args()
    
    # Import here to avoid circular imports
    from scenic.simulators.scenario_simulator.network import load_map
    
    print(f"Loading map: {args.map_path}")
    network = load_map(args.map_path)
    print(f"Loaded {len(network.traffic_lanes)} lanes")
    
    if args.stats:
        print_network_stats(network)
    
    fig, ax = plot_network(network, show_labels=args.labels, save_path=args.output)
    
    if not args.output:
        plt.show()


if __name__ == "__main__":
    main()
