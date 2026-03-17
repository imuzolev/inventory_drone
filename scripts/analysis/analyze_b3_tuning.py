#!/usr/bin/env python3
"""
Analyze B.3 tuning rosbag: compute lateral_error RMS, plot error(t).

Usage:
    python3 scripts/analysis/analyze_b3_tuning.py rosbags/b3_tuning_final/

Reads topics:
    /drone/control/rack_follower/lateral_error  (std_msgs/msg/Float32)
    /drone/control/rack_follower/wall_distance  (std_msgs/msg/Float32)
    /drone/control/rack_follower/cmd_vel        (geometry_msgs/msg/Twist)
"""

import argparse
import math
import sqlite3
import struct
import sys
from pathlib import Path

try:
    import matplotlib.pyplot as plt
    HAS_MATPLOTLIB = True
except ImportError:
    HAS_MATPLOTLIB = False


RMS_THRESHOLD = 0.10  # metres — B.3 acceptance criterion


def read_float32_topic(db_path: Path, topic_name: str) -> list[tuple[float, float]]:
    """Read std_msgs/msg/Float32 messages from rosbag2 sqlite3.

    Returns list of (timestamp_sec, value).
    """
    conn = sqlite3.connect(str(db_path))
    cur = conn.cursor()

    cur.execute("SELECT id FROM topics WHERE name = ?", (topic_name,))
    row = cur.fetchone()
    if row is None:
        conn.close()
        return []
    topic_id = row[0]

    cur.execute(
        "SELECT timestamp, data FROM messages WHERE topic_id = ? ORDER BY timestamp",
        (topic_id,),
    )

    results: list[tuple[float, float]] = []
    for ts_ns, blob in cur.fetchall():
        ts_sec = ts_ns * 1e-9
        try:
            # CDR-serialized Float32: 4-byte header + 4-byte float
            value = struct.unpack_from("<f", blob, 4)[0]
            results.append((ts_sec, value))
        except struct.error:
            continue

    conn.close()
    return results


def find_db3(bag_dir: Path) -> Path:
    """Find the .db3 file inside a rosbag2 directory."""
    db3_files = list(bag_dir.glob("*.db3"))
    if not db3_files:
        candidates = list(bag_dir.parent.glob("*.db3"))
        if candidates:
            return candidates[0]
        raise FileNotFoundError(f"No .db3 files found in {bag_dir}")
    return db3_files[0]


def main() -> None:
    parser = argparse.ArgumentParser(description="Analyze B.3 PD tuning rosbag")
    parser.add_argument("bag_path", help="Path to rosbag2 directory or .db3 file")
    parser.add_argument("--plot", action="store_true", default=True,
                        help="Show matplotlib plots (default: True)")
    parser.add_argument("--no-plot", action="store_true",
                        help="Disable plots")
    parser.add_argument("--save-plot", type=str, default=None,
                        help="Save plot to file instead of showing")
    args = parser.parse_args()

    bag_path = Path(args.bag_path)
    if bag_path.suffix == ".db3":
        db_path = bag_path
    elif bag_path.is_dir():
        db_path = find_db3(bag_path)
    else:
        print(f"ERROR: {bag_path} is not a directory or .db3 file", file=sys.stderr)
        sys.exit(1)

    print(f"Reading rosbag: {db_path}")

    lateral_errors = read_float32_topic(
        db_path, "/drone/control/rack_follower/lateral_error"
    )
    wall_distances = read_float32_topic(
        db_path, "/drone/control/rack_follower/wall_distance"
    )

    if not lateral_errors:
        print("ERROR: No lateral_error messages found in rosbag", file=sys.stderr)
        sys.exit(1)

    # --- Compute metrics ---
    finite_lateral_errors = [(t, v) for t, v in lateral_errors if math.isfinite(v)]
    invalid_error_count = len(lateral_errors) - len(finite_lateral_errors)
    if not finite_lateral_errors:
        print("ERROR: lateral_error topic contains no finite samples", file=sys.stderr)
        sys.exit(1)

    errors = [v for _, v in finite_lateral_errors]
    n = len(errors)
    rms = math.sqrt(sum(e * e for e in errors) / n)
    max_abs = max(abs(e) for e in errors)
    mean_err = sum(errors) / n

    print(f"\n{'='*50}")
    print(f"  LATERAL ERROR ANALYSIS (finite n={n} samples)")
    print(f"{'='*50}")
    print(f"  RMS error:       {rms:.4f} m")
    print(f"  Max |error|:     {max_abs:.4f} m")
    print(f"  Mean error:      {mean_err:.4f} m")
    print(f"  Invalid samples: {invalid_error_count}")
    print(f"  Threshold:       {RMS_THRESHOLD:.2f} m")
    print(f"  Result:          {'PASS' if rms < RMS_THRESHOLD else 'FAIL'}")
    print(f"{'='*50}")

    if wall_distances:
        finite_wall_distances = [v for _, v in wall_distances if math.isfinite(v)]
        invalid_wall_count = len(wall_distances) - len(finite_wall_distances)
        if finite_wall_distances:
            print(f"\n  Wall distance — mean: {sum(finite_wall_distances)/len(finite_wall_distances):.3f} m, "
                  f"min: {min(finite_wall_distances):.3f} m, max: {max(finite_wall_distances):.3f} m, "
                  f"invalid: {invalid_wall_count}")
        else:
            print(f"\n  Wall distance — no finite samples, invalid: {invalid_wall_count}")

    # --- Plot ---
    if HAS_MATPLOTLIB and not args.no_plot:
        t0 = finite_lateral_errors[0][0]
        t_err = [t - t0 for t, _ in finite_lateral_errors]
        v_err = [v for _, v in finite_lateral_errors]

        fig, axes = plt.subplots(2, 1, figsize=(12, 7), sharex=True)

        axes[0].plot(t_err, v_err, "b-", linewidth=0.8, label="lateral_error")
        axes[0].axhline(0, color="gray", linestyle="--", linewidth=0.5)
        axes[0].axhline(RMS_THRESHOLD, color="r", linestyle=":", label=f"threshold ±{RMS_THRESHOLD}m")
        axes[0].axhline(-RMS_THRESHOLD, color="r", linestyle=":")
        axes[0].set_ylabel("Lateral error (m)")
        axes[0].set_title(f"B.3 PD Tuning — RMS={rms:.4f}m ({'PASS' if rms < RMS_THRESHOLD else 'FAIL'})")
        axes[0].legend()
        axes[0].grid(True, alpha=0.3)

        if wall_distances:
            finite_wall_series = [(t, v) for t, v in wall_distances if math.isfinite(v)]
            if finite_wall_series:
                t_wall = [t - t0 for t, _ in finite_wall_series]
                v_wall = [v for _, v in finite_wall_series]
                axes[1].plot(t_wall, v_wall, "g-", linewidth=0.8, label="wall_distance")
                axes[1].axhline(0.8, color="orange", linestyle="--", label="target (0.8m)")
                axes[1].set_ylabel("Wall distance (m)")
                axes[1].legend()
                axes[1].grid(True, alpha=0.3)

        axes[-1].set_xlabel("Time (s)")
        plt.tight_layout()

        if args.save_plot:
            plt.savefig(args.save_plot, dpi=150)
            print(f"\nPlot saved to {args.save_plot}")
        else:
            plt.show()
    elif not HAS_MATPLOTLIB:
        print("\nNote: install matplotlib for plots (pip install matplotlib)")


if __name__ == "__main__":
    main()
