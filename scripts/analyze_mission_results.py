#!/usr/bin/env python3
"""
Analyze Mission Results
Comprehensive analysis of trajectory, point clouds, and KPI data
"""

import csv
import json
import numpy as np
from pathlib import Path
from datetime import datetime
import argparse
import sys


def analyze_trajectory(csv_file):
    """Analyze trajectory CSV data"""
    print("\n" + "="*60)
    print("TRAJECTORY ANALYSIS")
    print("="*60)

    positions = []
    times = []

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
                    times.append(t)
                except (ValueError, KeyError):
                    continue

    except FileNotFoundError:
        print(f'Error: CSV not found: {csv_file}')
        return None

    if not positions:
        print('Error: No positions found')
        return None

    positions = np.array(positions)
    times = np.array(times)

    # Calculate metrics
    distances = np.sqrt(np.sum(np.diff(positions[:, :2], axis=0)**2, axis=1))
    total_distance = np.sum(distances)

    start = positions[0, :2]
    end = positions[-1, :2]
    straight_distance = np.linalg.norm(end - start)

    duration = times[-1] - times[0]
    avg_speed = total_distance / duration if duration > 0 else 0

    z_values = positions[:, 2]

    # Print results
    print(f"\n📊 Basic Statistics:")
    print(f"   Total Points:        {len(positions)}")
    print(f"   Duration:            {duration:.2f} seconds")
    print(f"   Start Position:      ({start[0]:.3f}, {start[1]:.3f})")
    print(f"   End Position:        ({end[0]:.3f}, {end[1]:.3f})")

    print(f"\n📏 Distance Metrics:")
    print(f"   Total Distance:      {total_distance:.3f} m")
    print(f"   Straight Distance:   {straight_distance:.3f} m")
    print(f"   Efficiency Ratio:    {straight_distance/total_distance if total_distance > 0 else 0:.3f}")
    print(f"   Avg Speed:           {avg_speed:.4f} m/s")

    print(f"\n📈 Altitude Metrics:")
    print(f"   Average Altitude:    {np.mean(z_values):.3f} m")
    print(f"   Max Altitude:        {np.max(z_values):.3f} m")
    print(f"   Min Altitude:        {np.min(z_values):.3f} m")
    print(f"   Alt Range:           {np.max(z_values) - np.min(z_values):.3f} m")

    print(f"\n⚡ Acceleration/Deceleration:")
    speeds = distances / np.diff(times)
    print(f"   Max Speed:           {np.max(speeds):.4f} m/s")
    print(f"   Min Speed:           {np.min(speeds):.4f} m/s")
    print(f"   Avg Speed:           {np.mean(speeds):.4f} m/s")

    return {
        'total_points': len(positions),
        'duration': duration,
        'total_distance': total_distance,
        'straight_distance': straight_distance,
        'avg_speed': avg_speed,
        'max_altitude': float(np.max(z_values)),
        'avg_altitude': float(np.mean(z_values))
    }


def analyze_pointcloud_files(directory):
    """Analyze point cloud PLY files"""
    print("\n" + "="*60)
    print("POINT CLOUD ANALYSIS")
    print("="*60)

    directory = Path(directory)

    for ply_file in directory.glob('pointcloud*.ply'):
        print(f"\n📁 File: {ply_file.name}")

        # Count vertices
        vertex_count = 0
        try:
            with open(ply_file, 'r') as f:
                for line in f:
                    if line.startswith('element vertex'):
                        vertex_count = int(line.split()[-1])
                        break

            file_size = ply_file.stat().st_size / (1024 * 1024)  # MB
            print(f"   Vertices:            {vertex_count}")
            print(f"   File Size:           {file_size:.2f} MB")
            print(f"   Avg Point Size:      {file_size * 1024 / vertex_count if vertex_count > 0 else 0:.2f} KB/point")

        except Exception as e:
            print(f"   Error reading file: {e}")


def analyze_kpi_data(kpi_csv=None):
    """Analyze KPI CSV if available"""
    if not kpi_csv or not Path(kpi_csv).exists():
        return

    print("\n" + "="*60)
    print("KPI DATA ANALYSIS")
    print("="*60)

    try:
        with open(kpi_csv, 'r') as f:
            reader = csv.DictReader(f)
            rows = list(reader)

        print(f"\n✓ Loaded {len(rows)} KPI records")

        # Look for mission summary
        mission_stats = {}
        for row in rows:
            if 'MISSION' in str(row.get('barcode_value', '')):
                mission_stats = row
                break

        if mission_stats:
            print(f"\n📊 Mission Summary:")
            for key, value in mission_stats.items():
                if value and key != 'barcode_value':
                    print(f"   {key}: {value}")

    except Exception as e:
        print(f"Error reading KPI file: {e}")


def generate_report(output_dir, trajectory_csv=None, kpi_csv=None):
    """Generate comprehensive analysis report"""
    output_dir = Path(output_dir)

    # Analyze trajectory
    traj_stats = None
    if trajectory_csv:
        traj_stats = analyze_trajectory(trajectory_csv)

    # Analyze point clouds
    analyze_pointcloud_files(output_dir)

    # Analyze KPI
    analyze_kpi_data(kpi_csv)

    # Save report
    report_file = output_dir / 'mission_analysis_report.txt'
    print("\n" + "="*60)
    print(f"📄 Saving report: {report_file}")
    print("="*60)

    with open(report_file, 'w') as f:
        f.write("DRONE MISSION ANALYSIS REPORT\n")
        f.write(f"Generated: {datetime.now().isoformat()}\n\n")

        if traj_stats:
            f.write("TRAJECTORY STATISTICS:\n")
            for key, value in traj_stats.items():
                f.write(f"  {key}: {value}\n")

    print(f"✓ Report saved: {report_file}\n")


def main():
    parser = argparse.ArgumentParser(
        description='Analyze drone mission results'
    )
    parser.add_argument(
        '--output-dir', type=str, required=True,
        help='Mission output directory'
    )
    parser.add_argument(
        '--trajectory-csv', type=str, default=None,
        help='Path to trajectory CSV (default: output-dir/trajectory.csv)'
    )
    parser.add_argument(
        '--kpi-csv', type=str, default=None,
        help='Path to KPI CSV'
    )

    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    if not output_dir.exists():
        print(f'Error: Directory not found: {output_dir}')
        return 1

    # Find trajectory CSV if not provided
    traj_csv = args.trajectory_csv or (output_dir / 'trajectory.csv')
    kpi_csv = args.kpi_csv or (output_dir / 'kpi_record.csv')

    print(f"\n🚁 ANALYZING MISSION RESULTS")
    print(f"   Directory: {output_dir}\n")

    generate_report(output_dir, traj_csv, kpi_csv)

    return 0


if __name__ == '__main__':
    sys.exit(main())
