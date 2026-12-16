"""Isolated Windows UE 5.2 / SimpleFlight acceptance run. No physical FC or WSL."""

import argparse
import csv
import json
import math
import socket
import subprocess
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import aisles_scene as layout
import cv2
import numpy as np
import ue5_bridge as bridge
import zxingcpp
from aisles_map import (
    RADIUS,
    VERTICAL,
    Grid,
    Stop,
    anchors,
    clearance,
    scan_pose,
    transform,
    xyz,
)
from aisles_scene import BASE, FLOOR, VEHICLE, pairs

ROOT = layout.scene.REPO_ROOT
PORT = layout.CONFIG["ApiServerPort"]
OUT = ROOT / "sim/out/aisles"
EXPECTED = {
    "pallet": "blocked",
    "beam": "blocked",
    "transfer": "blocked",
    "sensor": "lidar",
    "position": "position",
    "ambiguous": "ambiguous",
}


def launch(args, out):
    project = ROOT / "ue5/Blocks/Blocks.uproject"
    with socket.socket() as test:
        test.bind(("127.0.0.1", PORT))
    settings = getattr(args, "settings", layout.SETTINGS)
    if args.case == "repeat" or getattr(args, "shifted", False):
        # Test fixture only. Do not pass the displaced spawn to the estimator.
        config = json.loads(settings.read_text())
        config["Vehicles"][VEHICLE]["X"] += 0.10
        config["Vehicles"][VEHICLE]["Y"] -= 0.10
        settings = out / "restart.json"
        settings.write_text(json.dumps(config, indent=2))
    extra = []
    if getattr(args, "industrial", False):
        import industrial

        plan = industrial.prepare(
            out, json.loads(settings.read_text()), args.case, args.swap, args.scale_test
        )
        extra = [
            f"-Warehouse={plan}",
            "-ExecCmds=r.AntiAliasingMethod 1,r.DepthOfFieldQuality 0,r.ScreenPercentage 100,r.Tonemapper.Sharpen 0.6",
        ]
    return subprocess.Popen(
        [
            args.editor,
            str(project),
            "factory",
            "-game",
            *extra,
            f"-settings={settings}",
            "-RenderOffscreen",
            "-ResX=480" if extra else "-ResX=960",
            "-ResY=270" if extra else "-ResY=540",
            "-nosplash",
            "-unattended",
            "-NoSound",
            f"-abslog={out / 'ue.log'}",
        ],
        cwd=project.parent,
        creationflags=subprocess.CREATE_NO_WINDOW,
    )


def connect(a, proc):
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline and proc.poll() is None:
        try:
            with socket.create_connection(("127.0.0.1", PORT), 0.5):
                break
        except OSError:
            time.sleep(0.5)
    else:
        raise RuntimeError("UE startup failed")
    c = a.MultirotorClient(port=PORT, timeout_value=45)
    if not c.ping() or VEHICLE not in c.listVehicles():
        raise RuntimeError("Survey missing")
    return c


def decode(frame):
    # Use the brightest channel under coloured factory lighting.
    gray = np.maximum.reduce(cv2.split(frame))
    return {
        r.text
        for r in zxingcpp.read_barcodes(gray, formats=zxingcpp.BarcodeFormat.QRCode)
        if r.valid
    }


def obstacle_gap(points, case):
    x, y, h, size = layout.OBSTACLES[case]
    d = np.maximum(0, np.abs(points - [x, y, FLOOR - h]) - np.array(size) / 2)
    radial = np.maximum(0, np.linalg.norm(d[:, :2], axis=1) - RADIUS)
    return float(np.hypot(radial, np.maximum(0, d[:, 2] - VERTICAL)).min())


def limited(v, cap):
    return v * min(1.0, cap / max(1e-8, np.linalg.norm(v)))


class Flight:
    def __init__(self, a, c, args, out):
        self.a, self.c, self.args, self.out = a, c, args, out
        self.grid = Grid.load(args.map) if args.map else Grid()
        self.origin = BASE.copy()
        self.history = deque(maxlen=18)
        self.stamp = 0
        self.last_update = time.monotonic()
        self.contact = 0
        self.airborne = False
        self.hits = {}
        self.done = []
        self.phase = "start"
        self.row = self.tier = 0
        self.last_frame = 0
        self.frames = 0
        self.track = []
        self.detector = bridge.ArucoDetector()
        self.report = {
            "stack": "UE 5.2 / Cosys-AirSim SimpleFlight",
            "date": datetime.now().strftime("%d.%m.%Y"),
            "scenario": args.case,
            "requested": args.rows,
            "source_map": str(args.map) if args.map else None,
            "contacts": [],
            "ground": [],
            "aruco": 0,
            "minimum_gap_m": None,
            "completed": self.done,
        }
        self.fault = False

    def state(self):
        st = self.c.getMultirotorState(VEHICLE)
        k = st.kinematics_estimated
        self.now = st.timestamp * 1e-9
        position = self.origin + xyz(k.position)
        if self.args.case == "position" and self.fault and self.phase != "brake":
            position[0] = np.nan
        if not np.isfinite(position).all():
            raise Stop("position")
        self.pos = position
        self.vel = xyz(k.linear_velocity)
        q = np.r_[xyz(k.orientation), k.orientation.w_val]
        if (
            not np.isfinite(np.r_[self.pos, self.vel, q]).all()
            or abs(np.linalg.norm(q) - 1) > 0.01
        ):
            raise Stop("position")
        if self.history:
            t, prev, _ = self.history[-1]
            if self.now == t and time.monotonic() - self.last_update > 0.30:
                raise Stop("position")
            if (
                self.now - t > 0.55
                or self.now < t
                or np.linalg.norm(self.pos - prev) > 3 * (self.now - t) + 0.1
            ):
                raise Stop("position")
        if not self.history or self.now > self.history[-1][0]:
            self.last_update = time.monotonic()
        self.history.append((self.now, self.pos, q))
        self.roll, self.pitch, self.yaw = self.a.utils.quaternion_to_euler_angles(
            k.orientation
        )
        self.height = FLOOR - self.pos[2]
        col = self.c.simGetCollisionInfo(VEHICLE)
        if col.time_stamp and col.time_stamp != self.contact:
            self.contact = col.time_stamp
            event = [self.phase, col.object_name, col.time_stamp]
            at_pad = (
                np.linalg.norm(self.origin[:2] + xyz(col.position)[:2] - BASE[:2])
                < 0.20
                and FLOOR - self.origin[2] - col.position.z_val < 0.30
                and col.normal.z_val < -0.9
            )
            if at_pad and (
                not self.airborne
                or (self.phase == "land" and col.object_name.startswith("aisle_pad"))
            ):
                self.report["ground"].append(event)
            else:
                self.report["contacts"].append(event)
                raise Stop("collision")
        if self.height > 0.4:
            self.airborne = True
        return st

    def lidar(self):
        d = self.c.getLidarData("SurveyLidar", VEHICLE)
        ts = d.time_stamp * 1e-9
        if self.args.case == "sensor" and self.fault:
            ts = self.stamp
        if ts > self.now:
            self.state()
        if not -0.1 <= self.now - ts <= 0.30 or ts < self.stamp:
            raise Stop("lidar")
        if ts == self.stamp:
            return False
        self.stamp = ts
        p, q = scan_pose(self.history, ts)
        self.points = transform(d.point_cloud, p, q)
        if len(self.points) < 500 or not np.any(self.points[:, 2] < FLOOR - 0.14):
            raise Stop("lidar")
        self.scan_origin = p
        return True

    def localize(self):
        self.state()
        self.lidar()
        if self.args.map:
            candidates = anchors()
            if self.args.case == "ambiguous":
                # Fault injection: a second identical copy of the measured launch area.
                shift = np.array([0.0, -22.5, 0.0])
                duplicate = Grid()
                duplicate.update(self.scan_origin + shift, self.points + shift)
                self.grid.data = np.maximum(self.grid.data, duplicate.data)
                candidates.append(BASE + shift)
            score, origin = self.grid.locate(self.points - BASE, candidates)
            self.report["match"] = score
            self.report["estimated_origin"] = origin.tolist()
            self.origin = origin
            self.history.clear()
            self.state()
            truth = xyz(self.c.simGetObjectPose(VEHICLE).position)
            self.report["localization_error_m"] = float(
                np.linalg.norm(self.pos - truth)
            )
            if np.linalg.norm(origin - BASE) > 0.35:
                raise Stop("wrong_start")
        self.stamp = 0
        self.lidar()
        self.grid.update(self.scan_origin, self.points)

    def send(self, cmd, rate):
        self.c.moveByVelocityAsync(
            *map(float, cmd),
            0.32,
            yaw_mode=self.a.YawMode(True, float(rate)),
            vehicle_name=VEHICLE,
        )

    def record(self, gap, phase=None):
        self.track.append(
            [
                self.now,
                phase or self.phase,
                self.row,
                self.tier,
                *self.pos,
                *self.vel,
                self.yaw,
                gap,
                self.now - self.stamp,
            ]
        )
        if gap is not None and math.isfinite(gap):
            old = self.report["minimum_gap_m"]
            self.report["minimum_gap_m"] = gap if old is None else min(gap, old)

    def protect(self, cmd):
        try:
            fresh = self.lidar()
        except Stop as exc:
            if str(exc) != "lidar" or self.now - self.stamp < 0.30:
                raise
            # A missed revolution cancels translation. Require two fresh rotations
            # before resuming the leg. A persistent outage terminates the flight.
            self.send(np.zeros(3), 0)
            self.report.setdefault("lidar_holds", []).append(self.now)
            self.record(None, "hold")
            deadline = self.now + 0.50
            received = 0
            while self.now < deadline:
                time.sleep(0.035)
                self.state()
                self.record(None, "hold")
                self.send(limited(-1.5 * self.vel, 0.95), 0)
                try:
                    received += int(self.lidar())
                except Stop as retry:
                    if str(retry) != "lidar":
                        raise
                    received = 0
                if received >= 2:
                    cmd[:] = 0
                    fresh = True
                    break
            else:
                raise
        gap, blocked = clearance(self.points, self.pos, self.vel, cmd)
        # During turns distant returns are smeared by the rolling scan. The live guard
        # still sees every hit. Only integrate close scans with stable attitude.
        if fresh and len(self.history) >= 4:
            q = self.history[-1][2]
            stable = all(
                abs(np.dot(q, rot)) > 0.9999
                for t, _, rot in self.history
                if self.now - t < 0.25
            )
            if stable:
                close = np.linalg.norm(self.points - self.scan_origin, axis=1) < 3.5
                self.grid.update(self.scan_origin, self.points[close])
        _, known = clearance(self.grid.nearby(self.pos), self.pos, self.vel, cmd, 0.13)
        self.record(gap)
        if blocked or known:
            self.report["blocked_by"] = [blocked, known]
            raise Stop("blocked")
        if self.phase not in ("takeoff", "land") and self.height < 0.55:
            raise Stop("floor")

    def capture(self, names):
        requests = [
            self.a.ImageRequest(n, self.a.ImageType.Scene, False, False) for n in names
        ]
        frames = self.c.simGetImages(requests, VEHICLE)
        if len(frames) != len(names):
            raise Stop("camera")
        self.frames += 1
        for f in frames:
            im = bridge.decode_airsim_bgr(f.image_data_uint8, f.width, f.height)
            if im is None:
                raise Stop("camera")
            yield im

    def read(self):
        sides = "LR" if self.tier % 2 else "RL"
        for side, im in zip(sides, self.capture(["cam_left", "cam_right"])):
            valid = {code for pair in pairs(self.row, side, self.tier) for code in pair}
            codes = (decode(im) & valid) - self.hits.keys()
            if codes:
                name = f"{self.row}{side}{self.tier}_{self.frames}.png"
                cv2.imencode(".png", im, [cv2.IMWRITE_PNG_COMPRESSION, 1])[1].tofile(
                    self.out / name
                )
                for code in codes:
                    self.hits[code] = name
        self.last_frame = self.now

    def inject(self):
        case = self.args.case
        if self.fault:
            return
        if (
            (
                case in ("sensor", "position")
                and self.phase == "transfer"
                and self.vel[1] < -0.45
            )
            or (case == "pallet" and self.phase == "entry")
            or (case == "beam" and self.phase == "scan" and self.pos[0] > -1.6)
            or (case == "transfer" and self.phase == "descend")
        ):
            self.fault = True
            self.report["injected_at"] = self.pos.tolist()
            self.report["injected_time"] = self.now
            if case in layout.OBSTACLES:
                if getattr(self.args, "industrial", False):
                    (self.out / "rack.txt.go").touch()
                    return
                layout.cube(
                    self.c,
                    self.a,
                    case,
                    *layout.OBSTACLES[case],
                    material=layout.scene.MAT_YELLOW,
                )

    def leg(self, target, yaw):
        dest = np.array([*target[:2], FLOOR - target[2]])
        start = self.now
        while True:
            self.state()
            self.inject()
            if self.now - start > 12 + np.linalg.norm(dest - self.pos) * 2 + 25 * (
                self.phase == "return"
            ):
                raise Stop("timeout")
            diff = dest - self.pos
            angle = (yaw - math.degrees(self.yaw) + 180) % 360 - 180
            self.rate = float(np.clip(2.8 * angle, -105, 105))
            cmd = limited(
                2.35 * diff - 1.45 * self.vel, 0.90 if self.phase == "scan" else 1.10
            )
            cmd[2] = np.clip(1.9 * diff[2] - 0.16 * self.vel[2], -0.80, 0.8)
            self.protect(cmd)
            self.send(cmd, self.rate)
            if (
                self.phase == "scan"
                and self.now - self.last_frame
                > (0.15 if getattr(self.args, "industrial", False) else 0.24)
                and abs(angle) < 10
            ):
                self.read()
            if (
                np.linalg.norm(diff) < 0.105
                and abs(angle) < 5
                and np.linalg.norm(self.vel) < 0.18
            ):
                return
            time.sleep(0.035)

    def finish_tier(self, yaw):
        for col in range(6) if yaw == 180 else reversed(range(6)):
            need = {
                code
                for side in "LR"
                for code in list(pairs(self.row, side, self.tier))[col]
            }
            if getattr(self.args, "industrial", False):
                need = {code for code in need if code.startswith("C")}
            if need <= self.hits.keys():
                continue
            self.report.setdefault("revisits", []).append(
                sorted(need - self.hits.keys())
            )
            self.leg(
                (
                    layout.START + layout.BAY * col,
                    layout.ROWS[self.row - 1],
                    layout.HEIGHTS[self.tier - 1],
                ),
                yaw,
            )
            for _ in range(4):
                if need <= self.hits.keys():
                    break
                self.read()
                self.state()
                self.protect(np.zeros(3))
                self.send(np.zeros(3), 0)
            if not need <= self.hits.keys():
                self.report["missing"] = sorted(need - self.hits.keys())
                raise Stop("inventory")
        self.done.append([self.row, self.tier])

    def land(self):
        self.phase = "align"
        start = self.now
        aligned = 0
        stable_since = None
        goal = None
        while self.now - start < 16:
            self.state()
            if self.phase == "align":
                im = next(self.capture(["cam_down"]))
                det = self.detector.detect(im)
                if det.found:
                    self.report["aruco"] += 1
                    det = bridge.compensate_aruco_tilt(
                        det,
                        self.roll,
                        self.pitch,
                        self.height
                        - (0.052 if getattr(self.args, "industrial", False) else 0.08),
                    )
                    err = np.array([det.err_fwd_m, det.err_right_m])
                    goal = self.pos[:2] + err
                    aligned = (
                        aligned + 1
                        if np.linalg.norm(err) < 0.05
                        and np.linalg.norm(self.vel) < 0.09
                        else 0
                    )
                    if aligned >= 3:
                        cv2.imencode(".png", im)[1].tofile(self.out / "aruco.png")
                        self.phase = "land"
                else:
                    aligned = 0
                    goal = self.pos[:2]
            on_pad = any(
                e[0] == "land" and e[1].startswith("aisle_pad")
                for e in self.report["ground"]
            )
            # A swept mesh resting on the pad can report contact on every UE tick.
            # Require continuous near-zero velocity after contact instead of silence.
            if on_pad and np.linalg.norm(self.vel) < 0.03:
                if stable_since is None:
                    stable_since = self.now
            else:
                stable_since = None
            settled = (
                (stable_since is not None and self.now - stable_since > 0.45)
                if getattr(self.args, "industrial", False)
                else self.now - self.contact * 1e-9 > 0.45
            )
            if (
                on_pad
                and self.height < 0.30
                and np.linalg.norm(self.vel) < 0.03
                and settled
            ):
                self.state()
                truth = xyz(self.c.simGetObjectPose(VEHICLE).position)
                self.report["return_error_m"] = float(
                    np.linalg.norm(truth[:2] - BASE[:2])
                )
                self.report["landing_height_m"] = self.height
                self.report["ue_pad_height_m"] = float(FLOOR - truth[2])
                if (
                    getattr(self.args, "industrial", False)
                    and not 0.05 < FLOOR - truth[2] < 0.11
                ):
                    raise Stop("pad_height")
                self.report["settled_speed_m_s"] = float(np.linalg.norm(self.vel))
                return
            cmd = np.r_[
                limited(2.3 * (goal - self.pos[:2]) - 1.4 * self.vel[:2], 0.30),
                (0.42 if self.height > 0.55 else 0.20) if self.phase == "land" else 0.0,
            ]
            if on_pad and getattr(self.args, "industrial", False):
                # Stop the velocity integrator on the first new pad contact.
                cmd[:] = 0
            self.rate = 0.0
            self.protect(cmd)
            self.send(cmd, 0)
            time.sleep(0.045)
        raise Stop("landing")

    def run(self):
        self.localize()
        self.c.enableApiControl(True, VEHICLE)
        if not self.c.armDisarm(True, VEHICLE):
            raise Stop("arm")
        for leg in layout.route(self.args.rows):
            self.phase, self.row, self.tier, target, yaw = leg
            print(self.phase, self.row, self.tier, len(self.hits), flush=True)
            self.leg(target, yaw)
            if self.phase == "scan" and getattr(self.args, "swap", False):
                self.finish_tier(yaw)
                self.phase = "return"
                self.leg((layout.LANE, layout.ROWS[0], layout.HEIGHTS[0]), 0)
                self.leg((layout.LANE, layout.HOME, layout.TRANSIT), 0)
                break
            if self.phase == "scan":
                self.finish_tier(yaw)
        self.land()

    def brake(self):
        if not self.airborne:
            return
        self.phase = "brake"
        self.send(np.zeros(3), 0)
        start = self.pos.copy()
        for _ in range(42):
            time.sleep(0.05)
            self.state()
            self.send(limited(-1.5 * self.vel, 0.95), 0)
            if self.args.case != "sensor":
                self.lidar()
                gap, _ = clearance(self.points, self.pos, self.vel, np.zeros(3))
            else:
                gap = None
            self.record(gap)
        self.report["stop_speed_m_s"] = float(np.linalg.norm(self.vel))
        self.report["brake_travel_m"] = float(np.linalg.norm(self.pos - start))
        if self.fault:
            self.report["travel_after_injection_m"] = float(
                np.linalg.norm(self.pos - self.report["injected_at"])
            )

    def save(self, result):
        with (self.out / "track.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "time",
                    "phase",
                    "row",
                    "tier",
                    "x",
                    "y",
                    "z",
                    "vx",
                    "vy",
                    "vz",
                    "yaw",
                    "gap",
                    "age",
                ]
            )
            w.writerows(self.track)
        total = 0
        with (self.out / "inventory.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(
                [
                    "row",
                    "side",
                    "tier",
                    "cell",
                    "box",
                    "cell_frame",
                    "box_frame",
                    "status",
                ]
            )
            for row in range(1, self.args.rows + 1):
                for side in "LR":
                    for tier in range(1, 5):
                        if getattr(self.args, "swap", False) and (row, tier) != (1, 1):
                            continue
                        for cell, box in pairs(row, side, tier):
                            expected = box
                            if getattr(self.args, "industrial", False):
                                box = self.observed.get(cell, "")
                            ok = (
                                cell in self.hits
                                and box in self.hits
                                and box == expected
                            )
                            total += ok
                            w.writerow(
                                [
                                    row,
                                    side,
                                    tier,
                                    cell,
                                    box,
                                    self.hits.get(cell),
                                    self.hits.get(box),
                                    "OK"
                                    if ok
                                    else (
                                        "MISMATCH"
                                        if box and box != expected
                                        else "MISSING"
                                    ),
                                ]
                            )
        self.grid.save(self.out / "map.npz")
        passed = (
            result == EXPECTED.get(self.args.case, "landed")
            and not self.report["contacts"]
        )
        if getattr(self.args, "swap", False):
            passed &= (
                len(self.done) == 1
                and total == 10
                and len(self.report["mismatches"]) == 2
                and self.report.get("return_error_m", 1) < 0.12
            )
        elif self.args.case in ("clean", "repeat"):
            passed &= (
                len(self.done) == 4 * self.args.rows
                and total == self.report.get("expected_pairs", 48 * self.args.rows)
                and self.report.get("return_error_m", 1) < 0.12
            )
        elif self.args.case == "ambiguous":
            passed &= not self.airborne
        else:
            passed &= (
                self.fault
                and self.report.get("stop_speed_m_s", 1) < 0.1
                and (self.report.get("minimum_gap_m") or 0) > 0.05
            )
        if self.args.case in layout.OBSTACLES:
            passed &= (
                self.report.get("stop_phase")
                == {"pallet": "scan", "beam": "turn", "transfer": "transfer"}[
                    self.args.case
                ]
            )
        if self.args.map and self.args.case != "ambiguous":
            passed &= self.report.get("localization_error_m", 1) < 0.08
        if self.args.case in layout.OBSTACLES and self.fault:
            # Independent check against the injected solid, never used to steer.
            points = np.array(
                [r[4:7] for r in self.track if r[0] >= self.report["injected_time"]]
            )
            if len(points):
                gap = obstacle_gap(points, self.args.case)
                self.report["obstacle_gap_m"] = gap
                passed &= 0.05 < gap < 1.6
            else:
                passed = False
        if self.track:
            self.report["flight_s"] = self.track[-1][0] - self.track[0][0]
            self.report["path_m"] = float(
                np.linalg.norm(
                    np.diff([r[4:7] for r in self.track], axis=0), axis=1
                ).sum()
            )
        self.report.update(
            result=result,
            passed=bool(passed),
            phase=self.phase,
            qr=len(self.hits),
            pairs=total,
            rows=len(self.done) // 4,
            tiers=len(self.done),
        )
        print(self.report, flush=True)
        (self.out / "report.json").write_text(json.dumps(self.report, indent=2))
        return 0 if passed else 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--case", choices=["clean", "repeat", *EXPECTED], default="clean"
    )
    parser.add_argument("--rows", type=int, choices=(1, 2, 5), default=5)
    parser.add_argument("--map", type=Path)
    parser.add_argument(
        "--editor",
        default=r"C:\Program Files\Epic Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe",
    )
    args = parser.parse_args()
    if args.case in ("repeat", "ambiguous") and not args.map:
        parser.error("--map required")
    if args.case == "transfer" and args.rows == 1:
        parser.error("transfer needs at least two rows")
    out = OUT / (datetime.now().strftime("%d-%m-%Y_%H%M%S_%f") + "_" + args.case)
    if args.rows == 2:
        from record_demo import main as record

        argv = [
            str(out),
            "--case",
            args.case,
            "--editor",
            args.editor,
            "--rows",
            "2",
            "--speed",
            "0.29",
        ]
        if args.map:
            argv.extend(["--map", str(args.map)])
        print(out, flush=True)
        return record(argv)
    out.mkdir(parents=True)
    print(out, flush=True)
    layout.scene._patch_msgpack_limits()
    import cosysairsim as a

    proc = launch(args, out)
    try:
        c = connect(a, proc)
        layout.spawn(c, a, out)
        time.sleep(0.5)
        flight = Flight(a, c, args, out)
        result = "error"
        try:
            flight.run()
            result = "landed"
        except Stop as exc:
            result = str(exc)
            flight.report["stop_phase"] = flight.phase
            flight.brake()
        finally:
            status = flight.save(result)
        return status
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=15)


if __name__ == "__main__":
    raise SystemExit(main())
