#!/usr/bin/env python3
"""Top-down triptych visualizer for the explore stack.

3 panels with shared pan/zoom (matplotlib sharex/sharey):
  1) Ground Truth: world geometry (from /viz/ground_truth MarkerArray) +
     drone position + current LiDAR rays.
  2) SLAM Map: occupancy grid from /map + drone + current LiDAR rays.
  3) Accumulated Hits: black background, all LiDAR endpoints accumulated
     over time + drone.

Usage:
    python3 scripts/triptych_viz.py
Make sure ROS 2 topics are alive (start_all_explore.sh + explore.launch.py +
gt_world_publisher.py).
"""
from __future__ import annotations

import argparse
import math
import os
import signal
import threading
import time
from collections import deque
from datetime import datetime

import sys
import numpy as np
import matplotlib
# Use Agg (headless) when recording — TkAgg needs a display and fails under setsid.
if "--record" in sys.argv:
    matplotlib.use("Agg")
else:
    matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import LaserScan, PointCloud2
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import MarkerArray, Marker
import tf2_ros
from tf2_ros import TransformException


# ---- shared state -----------------------------------------------------------
class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.gt_boxes: list[tuple[float, float, float, float, float, float]] = []  # (cx,cy,cz,sx,sy,sz)
        self.gt_circles: list[tuple[float, float, float, float]] = []  # (cx,cy,cz,r)
        self.map_grid: np.ndarray | None = None
        self.map_origin: tuple[float, float] = (0.0, 0.0)
        self.map_res: float = 0.05
        self.scan_pts_map: np.ndarray = np.empty((0, 3), dtype=np.float32)
        self.acc_hits: deque = deque(maxlen=200_000)  # (x,y,z)
        self.drone_xyz: tuple[float, float, float] | None = None
        self.trail: deque = deque(maxlen=20_000)  # accumulated drone XYZ path


STATE = State()


# ---- ROS node ---------------------------------------------------------------
class VizNode(Node):
    def __init__(self):
        # Force use_sim_time=True via parameter_overrides BEFORE the TF buffer
        # is built. CLI `-p use_sim_time:=true` is unreliable in rclpy/Humble:
        # the Node silently keeps wall-clock and every TF lookup fails with
        # "extrapolation into the past".
        super().__init__(
            "triptych_viz",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            automatically_declare_parameters_from_overrides=True,
        )
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self._tf_warned = False

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
        )
        # pc2_to_scan publishes /scan as RELIABLE; match it exactly.
        scan_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        # PointCloud2 — 3D lidar for real 3D accumulation
        pc2_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._pc2_dtype = None
        self._pc2_count = 0

        self.create_subscription(MarkerArray, "/viz/ground_truth", self.cb_gt, latched)
        self.create_subscription(OccupancyGrid, "/map", self.cb_map, latched)
        self.create_subscription(LaserScan, "/scan", self.cb_scan, scan_qos)
        self.create_subscription(PointCloud2, "/drone/perception/lidar/raw/points",
                                 self.cb_pc2, pc2_qos)
        self.create_timer(0.1, self.cb_drone_tf)

    def cb_gt(self, msg: MarkerArray):
        boxes, circles = [], []
        for m in msg.markers:
            if m.type == Marker.CUBE:
                cx, cy, cz = m.pose.position.x, m.pose.position.y, m.pose.position.z
                sx, sy, sz = m.scale.x, m.scale.y, m.scale.z
                boxes.append((cx, cy, cz, sx, sy, sz))
            elif m.type == Marker.SPHERE:
                cx, cy, cz = m.pose.position.x, m.pose.position.y, m.pose.position.z
                r = m.scale.x / 2.0
                circles.append((cx, cy, cz, r))
        with STATE.lock:
            STATE.gt_boxes = boxes
            STATE.gt_circles = circles
        self.get_logger().info(f"GT received: {len(boxes)} boxes, {len(circles)} circles")

    def cb_map(self, msg: OccupancyGrid):
        w, h = msg.info.width, msg.info.height
        grid = np.array(msg.data, dtype=np.int8).reshape(h, w)
        with STATE.lock:
            STATE.map_grid = grid
            STATE.map_origin = (msg.info.origin.position.x, msg.info.origin.position.y)
            STATE.map_res = msg.info.resolution

    def cb_scan(self, msg: LaserScan):
        if not hasattr(self, "_scan_count"):
            self._scan_count = 0
        self._scan_count += 1
        if self._scan_count % 20 == 1:
            self.get_logger().info(f"scan #{self._scan_count} frame={msg.header.frame_id} n={len(msg.ranges)}")
        # Remember the latest scan stamp so cb_drone_tf can do TF lookups
        # at a real sim-time stamp instead of relying on rclpy.time.Time()
        # ("latest"), which is broken when the Node fails to honour
        # use_sim_time and stays on wall-clock.
        self._last_scan_stamp = msg.header.stamp
        # Build (x, y) of scan endpoints in scanner frame.
        n = len(msg.ranges)
        if n == 0:
            return
        ranges = np.array(msg.ranges, dtype=np.float32)
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        if not np.any(valid):
            return
        angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
        xs = ranges[valid] * np.cos(angles[valid])
        ys = ranges[valid] * np.sin(angles[valid])

        # Transform to map frame using the scan's own timestamp — TF buffer
        # stores transforms with sim-time stamps, msg.header.stamp is sim-time,
        # so the lookup is timestamp-consistent regardless of node clock.
        try:
            tr = self.tf_buffer.lookup_transform(
                "map", msg.header.frame_id, rclpy.time.Time(),
            )
        except TransformException as e:
            if self._scan_count % 50 == 1:
                self.get_logger().warn(f"scan TF lookup failed (map<-{msg.header.frame_id}): {e}")
            return
        tx = tr.transform.translation.x
        ty = tr.transform.translation.y
        q = tr.transform.rotation
        # yaw from quaternion
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        c, s = math.cos(yaw), math.sin(yaw)
        mx = c * xs - s * ys + tx
        my = s * xs + c * ys + ty
        # 2D LaserScan → use current drone z for all hits.
        with STATE.lock:
            dz = STATE.drone_xyz[2] if STATE.drone_xyz is not None else 1.0
        mz = np.full_like(mx, dz, dtype=np.float32)
        pts = np.column_stack((mx, my, mz))
        with STATE.lock:
            STATE.scan_pts_map = pts
        if self._scan_count % 50 == 1:
            self.get_logger().info(
                f"scan_pts={pts.shape[0]} tf_ok"
            )

    def cb_pc2(self, msg: PointCloud2):
        """Accumulate real 3D points from PointCloud2 for panel 3."""
        self._pc2_count += 1
        # Parse structured dtype (cached)
        offsets = {f.name: f.offset for f in msg.fields}
        if "x" not in offsets or "y" not in offsets or "z" not in offsets:
            return
        sig = (offsets["x"], offsets["y"], offsets["z"], msg.point_step)
        if self._pc2_dtype is None or getattr(self, "_pc2_sig", None) != sig:
            self._pc2_dtype = np.dtype({
                "names": ["x", "y", "z"],
                "formats": [np.float32, np.float32, np.float32],
                "offsets": [offsets["x"], offsets["y"], offsets["z"]],
                "itemsize": msg.point_step,
            })
            self._pc2_sig = sig

        n = msg.width * msg.height
        if n == 0:
            return
        arr = np.frombuffer(msg.data, dtype=self._pc2_dtype, count=n)
        lx, ly, lz = arr["x"], arr["y"], arr["z"]
        valid = np.isfinite(lx) & np.isfinite(ly) & np.isfinite(lz)
        lx, ly, lz = lx[valid], ly[valid], lz[valid]
        if lx.size == 0:
            return

        # Downsample to keep rate manageable (~every 3rd point)
        if lx.size > 500:
            idx = np.random.choice(lx.size, 500, replace=False)
            lx, ly, lz = lx[idx], ly[idx], lz[idx]

        # Transform sensor frame → map
        try:
            tr = self.tf_buffer.lookup_transform(
                "map", msg.header.frame_id, rclpy.time.Time(),
            )
        except TransformException:
            return
        tx = tr.transform.translation.x
        ty = tr.transform.translation.y
        tz = tr.transform.translation.z
        q = tr.transform.rotation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        # Full rotation (yaw only for speed — pitch/roll ~0 in flight)
        cy, sy = math.cos(yaw), math.sin(yaw)
        mx = cy * lx - sy * ly + tx
        my = sy * lx + cy * ly + ty
        mz = lz + tz  # sensor z offset

        pts3d = np.column_stack((mx, my, mz))
        with STATE.lock:
            STATE.acc_hits.extend(map(tuple, pts3d))
            n_acc = len(STATE.acc_hits)
        if self._pc2_count % 50 == 1:
            self.get_logger().info(f"pc2 acc_hits={n_acc} batch={pts3d.shape[0]}")

    def cb_drone_tf(self):
        # Wait until at least one scan was processed (TF buffer is populated).
        if getattr(self, "_last_scan_stamp", None) is None:
            return
        try:
            # rclpy.time.Time() == 0 means "latest available". cb_scan uses
            # the same convention and works; passing the cached scan stamp
            # produced "extrapolation into the future" (~1s) because the
            # scan timestamp regularly outran the TF buffer.
            tr = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time(),
            )
            with STATE.lock:
                xyz = (tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z)
                STATE.drone_xyz = xyz
                if not STATE.trail or (xyz[0]-STATE.trail[-1][0])**2 + (xyz[1]-STATE.trail[-1][1])**2 > 1e-4:
                    STATE.trail.append(xyz)
            if not hasattr(self, "_drone_logged"):
                self.get_logger().info(f"drone TF ok: {STATE.drone_xyz}")
                self._drone_logged = True
        except TransformException as e:
            if not hasattr(self, "_drone_warn_count"):
                self._drone_warn_count = 0
            self._drone_warn_count += 1
            if self._drone_warn_count % 50 == 1:
                self.get_logger().warn(f"drone TF lookup failed: {e}")


# ---- matplotlib UI ----------------------------------------------------------
XLIM = (-7, 7)
YLIM = (-7, 7)
ZLIM = (0, 4)

def setup_axes3d(ax, title, bg):
    ax.set_facecolor(bg)
    ax.set_xlim(*XLIM)
    ax.set_ylim(*YLIM)
    ax.set_zlim(*ZLIM)
    ax.set_title(title, color="white", fontsize=11)
    ax.tick_params(colors="white", labelsize=7)
    ax.view_init(elev=35, azim=-60)
    try:
        ax.set_box_aspect((1, 1, 0.45))
    except Exception:
        pass
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.label.set_color("white")
        axis.set_pane_color((0.08, 0.08, 0.08, 1.0))
        axis._axinfo["grid"]["color"] = (0.25, 0.25, 0.25, 0.3)
        axis._axinfo["grid"]["linewidth"] = 0.3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", action="store_true",
                    help="Save MP4 of the session to recordings/triptych_<ts>.mp4")
    ap.add_argument("--fps", type=int, default=10)
    args, _ = ap.parse_known_args()

    rclpy.init()
    node = VizNode()
    ros_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    ros_thread.start()

    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401
    fig = plt.figure(figsize=(16, 6))
    fig.patch.set_facecolor("#101010")
    try:
        fig.canvas.manager.set_window_title("Drone Explore Triptych 3D")
    except Exception:
        pass

    ax1 = fig.add_subplot(1, 3, 1, projection="3d")
    ax2 = fig.add_subplot(1, 3, 2, projection="3d")
    ax3 = fig.add_subplot(1, 3, 3, projection="3d")
    axes = [ax1, ax2, ax3]
    setup_axes3d(ax1, "1. Ground Truth (3D)", "#181818")
    setup_axes3d(ax2, "2. SLAM Map (3D)", "#404040")
    setup_axes3d(ax3, "3. Accumulated LiDAR Hits (3D)", "#000000")

    # mutable artist holders
    dyn = {
        "gt_artists": [],
        "map_scatter": None,
        "scan1": None,
        "scan2": None,
        "acc": None,
    }
    # Trail and drone as Line3D
    drone_lines = [a.plot([], [], [], "o", color="#00ff33",
                          markeredgecolor="#000000", markeredgewidth=0.8,
                          ms=8)[0] for a in axes]
    trail_lines = [a.plot([], [], [], "-", color="#ff1a1a", lw=1.4)[0] for a in axes]
    start_lines = [a.plot([], [], [], "o", color="#000000", ms=5,
                          markeredgecolor="#ffffff", markeredgewidth=0.5)[0] for a in axes]

    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    def draw_box_faces(ax, cx, cy, cz, sx, sy, sz, color, alpha=0.35):
        """Draw a 3D box as 6 translucent faces using Poly3DCollection."""
        x0, x1 = cx - sx / 2, cx + sx / 2
        y0, y1 = cy - sy / 2, cy + sy / 2
        z0, z1 = cz - sz / 2, cz + sz / 2
        verts = [
            [(x0,y0,z0),(x1,y0,z0),(x1,y1,z0),(x0,y1,z0)],  # bottom
            [(x0,y0,z1),(x1,y0,z1),(x1,y1,z1),(x0,y1,z1)],  # top
            [(x0,y0,z0),(x1,y0,z0),(x1,y0,z1),(x0,y0,z1)],  # front
            [(x0,y1,z0),(x1,y1,z0),(x1,y1,z1),(x0,y1,z1)],  # back
            [(x0,y0,z0),(x0,y1,z0),(x0,y1,z1),(x0,y0,z1)],  # left
            [(x1,y0,z0),(x1,y1,z0),(x1,y1,z1),(x1,y0,z1)],  # right
        ]
        pc = Poly3DCollection(verts, alpha=alpha, facecolor=color,
                              edgecolor="#1a1a1a", linewidth=0.4)
        ax.add_collection3d(pc)

    def draw_sphere(ax, cx, cy, cz, r, color="#d83030", alpha=0.6):
        u = np.linspace(0, 2 * np.pi, 20)
        v = np.linspace(0, np.pi, 12)
        x = cx + r * np.outer(np.cos(u), np.sin(v))
        y = cy + r * np.outer(np.sin(u), np.sin(v))
        z = cz + r * np.outer(np.ones_like(u), np.cos(v))
        ax.plot_surface(x, y, z, color=color, alpha=alpha, linewidth=0)

    _gt_drawn = {"v": False}

    def redraw(_frame):
        with STATE.lock:
            boxes = list(STATE.gt_boxes)
            circles = list(STATE.gt_circles)
            grid = None if STATE.map_grid is None else STATE.map_grid.copy()
            origin = STATE.map_origin
            res = STATE.map_res
            scan = STATE.scan_pts_map.copy()
            acc = np.array(STATE.acc_hits, dtype=np.float32) if STATE.acc_hits else np.empty((0, 3))
            drone = STATE.drone_xyz
            trail = np.array(STATE.trail, dtype=np.float32) if STATE.trail else np.empty((0, 3))

        # GT geometry — static, draw once when first received.
        if (boxes or circles) and not _gt_drawn["v"]:
            for cx, cy, cz, sx, sy, sz in boxes:
                # Floor: flat thin box → draw as faint surface
                if sz < 0.15:
                    xs = np.array([cx - sx/2, cx + sx/2])
                    ys = np.array([cy - sy/2, cy + sy/2])
                    X, Y = np.meshgrid(xs, ys)
                    Z = np.full_like(X, cz)
                    ax1.plot_surface(X, Y, Z, color="#2a2a2a", alpha=0.4, linewidth=0)
                else:
                    # Walls — translucent faces
                    draw_box_faces(ax1, cx, cy, cz, sx, sy, sz,
                                   color="#cdb88a", alpha=0.3)
            for cx, cy, cz, rr in circles:
                draw_sphere(ax1, cx, cy, cz, rr)
            _gt_drawn["v"] = True

        # SLAM map — render as scatter slice at z=0 (downsampled).
        if grid is not None:
            h, w = grid.shape
            step = max(1, min(h, w) // 100)
            sub = grid[::step, ::step]
            ys_idx, xs_idx = np.where(sub != -1)
            if xs_idx.size:
                xw = origin[0] + (xs_idx * step + 0.5) * res
                yw = origin[1] + (ys_idx * step + 0.5) * res
                vals = sub[ys_idx, xs_idx]
                n = len(vals)
                colors = np.zeros((n, 4), dtype=np.float32)
                occ = vals > 0
                free = vals == 0
                colors[occ] = [0.1, 0.1, 0.1, 1.0]
                colors[free] = [0.85, 0.85, 0.85, 0.6]
                unk = ~occ & ~free
                colors[unk] = [0.5, 0.5, 0.5, 0.3]
                if dyn["map_scatter"] is not None:
                    try:
                        dyn["map_scatter"].remove()
                    except Exception:
                        pass
                dyn["map_scatter"] = ax2.scatter(
                    xw, yw, np.zeros_like(xw), c=colors, s=3, marker="s",
                    depthshade=False)

        # Current scan on panels 1 & 2
        for key, ax in (("scan1", ax1), ("scan2", ax2)):
            if dyn[key] is not None:
                try:
                    dyn[key].remove()
                except Exception:
                    pass
                dyn[key] = None
            if scan.size:
                dyn[key] = ax.scatter(scan[:, 0], scan[:, 1], scan[:, 2],
                                      c="#30ff30", s=2, depthshade=False)

        # Accumulated hits on panel 3
        if dyn["acc"] is not None:
            try:
                dyn["acc"].remove()
            except Exception:
                pass
            dyn["acc"] = None
        if acc.size:
            # Subsample for performance — 3D scatter with 200k pts is too slow.
            MAX_ACC = 8000
            if acc.shape[0] > MAX_ACC:
                idx = np.linspace(0, acc.shape[0] - 1, MAX_ACC, dtype=int)
                acc = acc[idx]
            dyn["acc"] = ax3.scatter(acc[:, 0], acc[:, 1], acc[:, 2],
                                     c="#30ff30", s=1, alpha=0.5, depthshade=False)

        # Drone marker
        if drone is not None:
            for dl in drone_lines:
                dl.set_data_3d([drone[0]], [drone[1]], [drone[2]])

        # Trail
        if trail.shape[0] >= 2:
            for tl in trail_lines:
                tl.set_data_3d(trail[:, 0], trail[:, 1], trail[:, 2])
        if trail.shape[0] >= 1:
            x0, y0, z0 = float(trail[0, 0]), float(trail[0, 1]), float(trail[0, 2])
            for sl in start_lines:
                sl.set_data_3d([x0], [y0], [z0])

        return []

    from matplotlib.animation import FuncAnimation, FFMpegWriter
    _anim = FuncAnimation(fig, redraw, interval=1000 // max(args.fps, 1),
                          blit=False, cache_frame_data=False)

    writer = None
    if args.record:
        rec_dir = os.path.join(
            os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
            "recordings",
        )
        os.makedirs(rec_dir, exist_ok=True)
        out_path = os.path.join(
            rec_dir, f"triptych_{datetime.now().strftime('%Y%m%d_%H%M%S')}.mp4"
        )
        # +frag_keyframe+empty_moov: fragmented MP4 — playable even if writer
        # is killed mid-recording (no trailing moov atom required).
        writer = FFMpegWriter(
            fps=args.fps, codec="libx264", bitrate=2400,
            extra_args=["-pix_fmt", "yuv420p",
                        "-movflags", "+frag_keyframe+empty_moov+default_base_moof"],
        )
        writer.setup(fig, out_path, dpi=100)
        print(f"[triptych] recording to {out_path}", flush=True)

        _writer_done = {"v": False}
        def _finish_writer(*_):
            if _writer_done["v"]:
                return
            _writer_done["v"] = True
            try:
                writer.finish()
                print(f"[triptych] finalized {out_path}", flush=True)
            except Exception as e:
                print(f"[triptych] writer.finish failed: {e}", flush=True)
        signal.signal(signal.SIGTERM, lambda *a: (_finish_writer(), os._exit(0)))
        signal.signal(signal.SIGINT,  lambda *a: (_finish_writer(), os._exit(0)))
        import atexit
        atexit.register(_finish_writer)

        # Drive matplotlib + writer manually so frames are grabbed reliably
        # without depending on backend timer/event-loop quirks.
        plt.tight_layout()
        if matplotlib.get_backend().lower() != "agg":
            plt.show(block=False)
        _frame_n = 0
        try:
            while rclpy.ok():
                try:
                    redraw(0)
                    fig.canvas.draw()
                    fig.canvas.flush_events()
                    writer.grab_frame()
                    _frame_n += 1
                    if _frame_n <= 3 or _frame_n % 50 == 0:
                        print(f"[triptych] frame {_frame_n} grabbed", flush=True)
                except KeyboardInterrupt:
                    raise
                except Exception as e:
                    if _frame_n == 0:
                        print(f"[triptych] ERROR in render loop: {e}", flush=True)
                        import traceback; traceback.print_exc()
                        break
                    # After first frame, skip errors silently
                time.sleep(1.0 / max(args.fps, 1))
        except KeyboardInterrupt:
            pass
        finally:
            try:
                writer.finish()
                print(f"[triptych] saved {out_path}", flush=True)
            except Exception as e:
                print(f"[triptych] writer.finish failed: {e}", flush=True)
            rclpy.shutdown()
        return

    plt.tight_layout()
    try:
        plt.show()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
