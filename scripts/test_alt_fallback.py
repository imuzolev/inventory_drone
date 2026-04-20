#!/usr/bin/env python3
"""Offline test for alternative-frontier fallback in explore_mission.

Builds a synthetic occupancy grid with a walled-off corner, then runs the
same plan_progressive() calls the mission's alt-iteration loop makes for a
ranked list of frontier candidates. Verifies that:
  1. The unreachable (walled-off) top-ranked frontier returns None.
  2. The next-best reachable frontier gets a valid path.

Run: python3 scripts/test_alt_fallback.py
"""
from __future__ import annotations

import sys
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))


# plan_progressive imports from the mission module, which in turn imports
# rclpy / px4_msgs / tf2 just to define the ExploreMission class.  For a
# pure-Python offline test we only need the planner helpers, so stub the ROS
# bits so the import succeeds in any environment.
def _install_stubs() -> None:
    for name in [
        "rclpy", "rclpy.qos", "rclpy.time",
        "tf2_ros", "tf2_geometry_msgs", "tf2_geometry_msgs.tf2_geometry_msgs",
        "geometry_msgs", "geometry_msgs.msg",
        "nav_msgs", "nav_msgs.msg",
        "sensor_msgs", "sensor_msgs.msg",
        "std_msgs", "std_msgs.msg",
        "offboard_takeoff_via_twist_mux",
    ]:
        sys.modules.setdefault(name, types.ModuleType(name))

    rclpy = sys.modules["rclpy"]
    rclpy.qos = sys.modules["rclpy.qos"]
    for cls in ("DurabilityPolicy", "HistoryPolicy", "QoSProfile",
                "ReliabilityPolicy"):
        setattr(rclpy.qos, cls, type(cls, (), {}))
    rclpy.time = sys.modules["rclpy.time"]
    rclpy.time.Time = type("Time", (), {})

    tf2_gm = sys.modules["tf2_geometry_msgs"]
    tf2_gm.do_transform_pose_stamped = lambda *a, **kw: None
    sys.modules["tf2_geometry_msgs.tf2_geometry_msgs"].do_transform_pose_stamped = \
        lambda *a, **kw: None

    for mod, cls in (
        ("geometry_msgs.msg", "PoseStamped"),
        ("nav_msgs.msg", "OccupancyGrid"),
        ("sensor_msgs.msg", "LaserScan"),
        ("std_msgs.msg", "Bool"),
    ):
        setattr(sys.modules[mod], cls, type(cls, (), {}))

    ottm = sys.modules["offboard_takeoff_via_twist_mux"]
    ottm.OffboardTakeoff = type("OffboardTakeoff", (), {"__init__": lambda *a, **kw: None})


_install_stubs()

from explore_mission import plan_progressive, INFLATE_DESCENT  # noqa: E402


class _GridInfo:
    """Tiny stand-in for OccupancyGrid.info."""
    def __init__(self, res: float, ox: float, oy: float, w: int, h: int) -> None:
        self.resolution = res
        self.width = w
        self.height = h
        self.origin = types.SimpleNamespace(
            position=types.SimpleNamespace(x=ox, y=oy, z=0.0),
            orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )


def build_map() -> tuple[np.ndarray, _GridInfo]:
    """10×10m room at 0.1m resolution, one solid wall sealing SE quadrant.

    Wall: vertical segment x=2m, y from -5 to +1 (leaves 1m gap at top).
    Then horizontal extension y=1m, x from 2 to 5 — forms an L that fully
    encloses the corner (x>=2, y<=1).
    """
    res = 0.1
    ox, oy = -5.0, -5.0
    w = h = 100
    arr = np.zeros((h, w), dtype=np.int8)

    # Border walls (occupied)
    arr[0, :] = 100
    arr[-1, :] = 100
    arr[:, 0] = 100
    arr[:, -1] = 100

    # Vertical wall at x=2 from bottom border to top border (3 cells thick so
    # diagonal corner-cutting in A* can't slip through). Fully encloses the
    # east half from the drone's position.
    wx = int((2.0 - ox) / res)
    for gy in range(0, h):
        for dx in (-1, 0, 1):
            arr[gy, wx + dx] = 100

    # Mark entire SE quadrant (x>=2, y<=0) as unknown except the boundary
    # cells — so a frontier-like target lives there.
    for gy in range(0, int((0.0 - oy) / res)):
        for gx in range(wx + 1, w - 1):
            arr[gy, gx] = -1  # unknown

    return arr, _GridInfo(res, ox, oy, w, h)


def main() -> int:
    arr, info = build_map()

    # Drone at origin
    start = (0.0, 0.0)

    # Ranked candidates (score descending). All plausible frontier picks.
    candidates = [
        ("blocked_top1", (3.5, -3.5)),  # sealed SE quadrant — A* MUST fail
        ("blocked_alt2", (4.0, -2.5)),  # same sealed region — also fails
        ("open_alt3",    (-3.0, 3.0)),  # reachable NW — should succeed
    ]

    print(f"map: {arr.shape}, res={info.resolution}, start={start}")
    print(f"candidates ranked: {[c[0] for c in candidates]}")
    print()

    picked_idx = None
    for i, (name, goal) in enumerate(candidates):
        path, inflate = plan_progressive(
            arr, info, start, goal, unknown_penalty=2.0,
        )
        status = "OK" if path else "FAIL"
        n_pts = len(path) if path else 0
        print(f"  alt {i+1}/{len(candidates)} [{name}] goal={goal} "
              f"-> {status} (path_pts={n_pts}, inflate={inflate})")
        if path and picked_idx is None:
            picked_idx = i
            break

    print()
    if picked_idx is None:
        print("FAIL: no candidate reachable (should not happen in this fixture)")
        return 1

    if picked_idx == 0:
        print("FAIL: expected first two candidates to be unreachable, but the "
              "first one succeeded — the wall isn't sealing the SE quadrant")
        return 1

    print(f"PASS: fallback picked alt {picked_idx+1} "
          f"({candidates[picked_idx][0]}) after {picked_idx} A* failure(s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
