#!/usr/bin/env python3
"""
Generate Trajectory Visualization Map
Creates PNG/SVG map showing drone path with:
- Red line: drone trajectory
- Color gradient: path progression (green→red)
- Grid: floor plan
- Statistics: distance, time, etc.
"""

import csv
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches
from pathlib import Path
from datetime import datetime
import argparse
import sys


def read_trajectory_csv(csv_file):
    """Read trajectory from CSV file"""
    positions = []
    timestamps = []
    orientations = []

    try:
        with open(csv_file, 'r') as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    x = float(row['pose_x'])
                    y = float(row['pose_y'])
                    z = float(row['pose_z'])
                    t = float(row['time_secs'])

                    positions.append([x, y, z])
                    timestamps.append(t)

                    qx = float(row['orientation_x'])
                    qy = float(row['orientation_y'])
                    qz = float(row['orientation_z'])
                    qw = float(row['orientation_w'])
                    orientations.append([qx, qy, qz, qw])

                except (ValueError, KeyError) as e:
                    print(f'Warning: Error parsing row: {e}')
                    continue

    except FileNotFoundError:
        print(f'Error: CSV file not found: {csv_file}')
        return None, None, None

    if not positions:
        print('Error: No valid trajectory data found')
        return None, None, None

    return np.array(positions), np.array(timestamps), np.array(orientations)


def generate_2d_map(positions, timestamps, output_file, title='Drone Trajectory Map'):
    """Generate 2D top-down view of trajectory"""
    if positions is None or len(positions) == 0:
        print('Error: No positions to plot')
        return False

    fig, ax = plt.subplots(figsize=(14, 10))

    # Extract X, Y coordinates
    x = positions[:, 0]
    y = positions[:, 1]

    # Plot trajectory with color gradient (green → red)
    n_points = len(x)
    for i in range(n_points - 1):
        t = i / n_points  # Progress along trajectory (0 to 1)

        # Color: green → yellow → red
        if t < 0.5:
            r = t * 2  # 0 → 1
            g = 1.0
            b = 0
        else:
            r = 1.0
            g = 1.0 - (t - 0.5) * 2  # 1 → 0
            b = 0

        ax.plot(x[i:i+2], y[i:i+2], color=(r, g, b), linewidth=3, alpha=0.8)

    # Plot start and end points
    ax.plot(x[0], y[0], 'go', markersize=15, label='Start', zorder=5)
    ax.plot(x[-1], y[-1], 'r*', markersize=20, label='End', zorder=5)

    # Add arrow to show direction
    if len(x) > 1:
        for i in range(0, n_points - 1, max(1, n_points // 10)):
            dx = x[i+1] - x[i]
            dy = y[i+1] - y[i]
            ax.arrow(x[i], y[i], dx*0.3, dy*0.3, head_width=0.1, head_length=0.1,
                    fc='gray', ec='gray', alpha=0.5)

    # Add warehouse reference elements
    # Left shelf
    ax.add_patch(patches.Rectangle((-14, -1.5), 13, 3, linewidth=2, edgecolor='blue', facecolor='lightblue', alpha=0.3))
    ax.text(-7.5, 0, 'Shelf L', fontsize=10, ha='center', va='center', color='blue')

    # Right shelf
    ax.add_patch(patches.Rectangle((-14, -3), 13, 1.5, linewidth=2, edgecolor='purple', facecolor='plum', alpha=0.3))
    ax.text(-7.5, -2.25, 'Shelf R', fontsize=10, ha='center', va='center', color='purple')

    # Corridor entrance
    ax.axvline(x=-1, color='green', linestyle='--', linewidth=2, alpha=0.5, label='Corridor Entrance')

    # Dock area (assumed)
    ax.add_patch(patches.Rectangle((-10, -2.5), 1, 5, linewidth=2, edgecolor='orange', facecolor='yellow', alpha=0.3))
    ax.text(-9.5, 0, 'Dock', fontsize=9, ha='center', va='center', color='orange')

    # Grid
    ax.grid(True, alpha=0.3, linestyle='--')
    ax.set_xlabel('X (meters)', fontsize=12, fontweight='bold')
    ax.set_ylabel('Y (meters)', fontsize=12, fontweight='bold')
    ax.set_title(title, fontsize=14, fontweight='bold')
    ax.legend(loc='upper right', fontsize=10)
    ax.set_aspect('equal')

    # Calculate statistics
    distances = np.sqrt(np.sum(np.diff(positions[:, :2], axis=0)**2, axis=1))
    total_distance = np.sum(distances)
    start = positions[0, :2]
    end = positions[-1, :2]
    straight_distance = np.linalg.norm(end - start)

    # Duration
    if len(timestamps) > 1:
        duration = timestamps[-1] - timestamps[0]
        duration_str = f'{int(duration)}.{int((duration % 1) * 100)}s'
    else:
        duration_str = 'N/A'

    # Add statistics box
    stats_text = (
        f'Statistics:\n'
        f'Points: {n_points}\n'
        f'Total Distance: {total_distance:.2f}m\n'
        f'Straight Distance: {straight_distance:.2f}m\n'
        f'Duration: {duration_str}\n'
        f'Avg Speed: {total_distance / (timestamps[-1] - timestamps[0]) if len(timestamps) > 1 else 0:.2f}m/s'
    )

    ax.text(0.02, 0.98, stats_text, transform=ax.transAxes,
           fontsize=10, verticalalignment='top',
           bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.8))

    plt.tight_layout()
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f'✓ Saved trajectory map: {output_file}')
    plt.close()

    return True


def generate_3d_map(positions, timestamps, output_file, title='3D Drone Trajectory'):
    """Generate 3D visualization of trajectory"""
    try:
        from mpl_toolkits.mplot3d import Axes3D
    except ImportError:
        print('Warning: 3D plotting not available')
        return False

    if positions is None or len(positions) == 0:
        print('Error: No positions to plot')
        return False

    fig = plt.figure(figsize=(14, 10))
    ax = fig.add_subplot(111, projection='3d')

    x = positions[:, 0]
    y = positions[:, 1]
    z = positions[:, 2]

    # Plot trajectory with color gradient
    n_points = len(x)
    for i in range(n_points - 1):
        t = i / n_points
        if t < 0.5:
            r = t * 2
            g = 1.0
            b = 0
        else:
            r = 1.0
            g = 1.0 - (t - 0.5) * 2
            b = 0

        ax.plot(x[i:i+2], y[i:i+2], z[i:i+2], color=(r, g, b), linewidth=2, alpha=0.8)

    # Plot start and end
    ax.scatter(x[0], y[0], z[0], c='green', s=200, marker='o', label='Start', zorder=5)
    ax.scatter(x[-1], y[-1], z[-1], c='red', s=200, marker='*', label='End', zorder=5)

    ax.set_xlabel('X (m)', fontsize=11, fontweight='bold')
    ax.set_ylabel('Y (m)', fontsize=11, fontweight='bold')
    ax.set_zlabel('Z (m)', fontsize=11, fontweight='bold')
    ax.set_title(title, fontsize=12, fontweight='bold')
    ax.legend()

    plt.tight_layout()
    plt.savefig(output_file, dpi=150, bbox_inches='tight')
    print(f'✓ Saved 3D trajectory map: {output_file}')
    plt.close()

    return True


def generate_statistics(positions, timestamps, output_file):
    """Generate detailed statistics report"""
    if positions is None or len(positions) == 0:
        return False

    distances = np.sqrt(np.sum(np.diff(positions[:, :2], axis=0)**2, axis=1))
    total_distance = np.sum(distances)
    avg_distance = np.mean(distances)
    max_distance_step = np.max(distances)

    start = positions[0]
    end = positions[-1]
    straight_distance = np.linalg.norm(end - start)

    duration = timestamps[-1] - timestamps[0] if len(timestamps) > 1 else 0
    avg_speed = total_distance / duration if duration > 0 else 0

    z_values = positions[:, 2]
    avg_altitude = np.mean(z_values)
    max_altitude = np.max(z_values)
    min_altitude = np.min(z_values)

    stats = f"""
╔════════════════════════════════════════════════════════╗
║           DRONE TRAJECTORY STATISTICS REPORT            ║
╠════════════════════════════════════════════════════════╣
║ Start Position:    ({start[0]:.3f}, {start[1]:.3f}, {start[2]:.3f})
║ End Position:      ({end[0]:.3f}, {end[1]:.3f}, {end[2]:.3f})
║ Total Points:      {len(positions)}
║
║ Distance Metrics:
║   Total Distance:  {total_distance:.3f} m
║   Straight Line:   {straight_distance:.3f} m
║   Ratio (Total/Str): {total_distance/straight_distance if straight_distance > 0 else 0:.3f}
║   Avg Step:        {avg_distance:.6f} m
║   Max Step:        {max_distance_step:.6f} m
║
║ Time Metrics:
║   Duration:        {duration:.2f} s
║   Average Speed:   {avg_speed:.4f} m/s
║
║ Altitude Metrics:
║   Average Alt:     {avg_altitude:.3f} m
║   Max Altitude:    {max_altitude:.3f} m
║   Min Altitude:    {min_altitude:.3f} m
║   Altitude Range:  {max_altitude - min_altitude:.3f} m
║
║ Generated: {datetime.now().isoformat()}
╚════════════════════════════════════════════════════════╝
"""

    print(stats)

    with open(output_file, 'w') as f:
        f.write(stats)

    print(f'✓ Saved statistics: {output_file}')
    return True


def main():
    parser = argparse.ArgumentParser(
        description='Generate trajectory visualization maps'
    )
    parser.add_argument(
        '--csv', type=str, required=True,
        help='Path to trajectory.csv file'
    )
    parser.add_argument(
        '--output-dir', type=str, default=None,
        help='Output directory (default: same as CSV dir)'
    )
    parser.add_argument(
        '--title', type=str, default='Drone Trajectory Map',
        help='Map title'
    )
    parser.add_argument(
        '--skip-3d', action='store_true',
        help='Skip 3D visualization'
    )

    args = parser.parse_args()

    csv_file = Path(args.csv)
    if not csv_file.exists():
        print(f'Error: CSV file not found: {csv_file}')
        return 1

    output_dir = Path(args.output_dir) if args.output_dir else csv_file.parent
    output_dir.mkdir(parents=True, exist_ok=True)

    print(f'📊 Generating trajectory maps from: {csv_file}')
    print(f'📁 Output directory: {output_dir}')

    # Read trajectory
    positions, timestamps, orientations = read_trajectory_csv(str(csv_file))
    if positions is None:
        return 1

    # Generate 2D map
    map_2d_file = output_dir / 'trajectory_2d_map.png'
    if not generate_2d_map(positions, timestamps, str(map_2d_file), title=args.title):
        print('Warning: Failed to generate 2D map')

    # Generate 3D map
    if not args.skip_3d:
        map_3d_file = output_dir / 'trajectory_3d_map.png'
        if not generate_3d_map(positions, timestamps, str(map_3d_file), title=f'{args.title} (3D)'):
            print('Warning: Failed to generate 3D map')

    # Generate statistics
    stats_file = output_dir / 'trajectory_statistics.txt'
    if not generate_statistics(positions, timestamps, str(stats_file)):
        print('Warning: Failed to generate statistics')

    print(f'\n✅ All visualizations generated successfully!')
    print(f'   2D Map:      {output_dir / "trajectory_2d_map.png"}')
    print(f'   Statistics:  {output_dir / "trajectory_statistics.txt"}')

    return 0


if __name__ == '__main__':
    sys.exit(main())
