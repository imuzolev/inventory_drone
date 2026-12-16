"""Capture the isolated factory mission. All times are from the UE simulator."""

import argparse
import json
import shutil
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np
import run_aisles as run
from aisles_scene import VEHICLE

CAMERAS = ("cam_left", "cam_right", "cam_down", "cam_external")


def configure(out, speed, case="clean", industrial=False):
    cfg = json.loads(run.layout.SETTINGS.read_text())
    cfg["ClockSpeed"] = speed
    cams = cfg["Vehicles"][VEHICLE]["Cameras"]
    # Keep the boom shorter than the clearance to racks, even during yaw.
    cams["cam_external"] = dict(
        cams["cam_left"],
        X=-1.14,
        Y=0,
        Z=-0.57,
        Pitch=-25,
        Yaw=0,
        CaptureSettings=[dict(cams["cam_left"]["CaptureSettings"][0], FOV_Degrees=94)],
    )
    if case == "beam":
        # The overhead fixture must stay visible above the rotor plane.
        cams["cam_external"].update(X=-1.60, Z=-0.48, Pitch=-6)
        cams["cam_external"]["CaptureSettings"][0]["FOV_Degrees"] = 102
    if industrial:
        import industrial as wh

        cfg["Vehicles"][VEHICLE].update(X=wh.LANE, Y=wh.HOME)
        for key, sign in (("cam_left", -1), ("cam_right", 1)):
            cams[key].update(Y=sign * 0.147, Z=0.025)
            cams[key]["CaptureSettings"][0].update(
                Width=1280,
                Height=720,
                FOV_Degrees=51,
                AutoExposureSpeedUp=40,
                AutoExposureSpeedDown=40,
                AutoExposureCompensation=-0.14,
            )
        cams["cam_down"]["Z"] = 0.052
        ext = cams["cam_external"]
        ext.update(X=-1.42, Z=-0.52, Pitch=-10)
        ext["CaptureSettings"][0].update(FOV_Degrees=84)
        if case == "beam":
            ext.update(Pitch=-5, Z=-0.45)
            ext["CaptureSettings"][0].update(FOV_Degrees=95)
        for key, x, y, z, pitch, yaw, fov in [
            ("survey", -6.6, -13.95, 9.95, -46, 0, 111),
            ("top", -1.2, -13.95, 11.25, -90, 0, 116),
            ("scale", -7.89, -7.45, 0.47, -7, 0, 79),
        ]:
            cams[key] = dict(
                ext,
                X=x - wh.LANE,
                Y=y - wh.HOME,
                Z=-z + 0.075,
                Pitch=pitch,
                Yaw=yaw,
                CaptureSettings=[
                    dict(
                        ext["CaptureSettings"][0],
                        Width=1920,
                        Height=1080,
                        FOV_Degrees=fov,
                    )
                ],
            )
    path = out / "cameras.json"
    path.write_text(json.dumps(cfg, indent=2))
    return path


def save_image(out, seq, name, frame):
    image = run.bridge.decode_airsim_bgr(
        frame.image_data_uint8, frame.width, frame.height
    )
    if image is None:
        raise RuntimeError(name)
    cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 96])[1].tofile(
        out / name / f"{seq:06}.jpg"
    )
    return image


class Cameras(threading.Thread):
    def __init__(self, a, out):
        super().__init__()
        self.a, self.out = a, out
        self.end = threading.Event()
        self.latest = None
        self.error = None
        for name in CAMERAS:
            (out / name).mkdir()

    def run(self):
        try:
            a = self.a
            client = a.MultirotorClient(port=run.PORT, timeout_value=10)
            requests = [
                a.ImageRequest(n, a.ImageType.Scene, False, False) for n in CAMERAS
            ]
            with (
                ThreadPoolExecutor(4) as pool,
                (self.out / "frames.csv").open("w") as log,
            ):
                log.write("seq," + ",".join(CAMERAS) + "\n")
                seq = 0
                while not self.end.is_set():
                    frames = client.simGetImages(requests, VEHICLE)
                    stamps = [f.time_stamp for f in frames]
                    if len(stamps) != 4 or min(stamps) <= 0:
                        raise RuntimeError("Missing camera timestamp")
                    jobs = [
                        pool.submit(save_image, self.out, seq, n, f)
                        for n, f in zip(CAMERAS, frames)
                    ]
                    images = [j.result() for j in jobs]
                    self.latest = seq, stamps[0] * 1e-9, dict(zip(CAMERAS, images))
                    log.write(",".join(map(str, [seq, *stamps])) + "\n")
                    if seq % 100 == 0:
                        log.flush()
                    seq += 1
        except Exception as exc:  # noqa: BLE001 - relay RPC and codec failures to the flight thread
            self.error = exc

    def wait_frame(self, after=-1):
        deadline = time.monotonic() + 10
        while self.latest is None or self.latest[0] <= after:
            if self.error:
                raise self.error
            if time.monotonic() > deadline:
                raise RuntimeError("Capture stalled")
            time.sleep(0.003)
        return self.latest


class RecordedFlight(run.Flight):
    def __init__(self, a, c, args, out, cams):
        super().__init__(a, c, args, out)
        self.cams = cams
        self.seq = -1
        self.scans = []
        self.states = []
        self.commands = []
        self.reads = []
        self.observed = {}
        self.measurements = []
        self.goal = None
        (out / "scans").mkdir()
        update = self.grid.update

        def log_update(origin, points):
            update(origin, points)
            self.scans[-1]["integrated"] = (
                "full" if len(points) == len(self.points) else "close"
            )
            self.scans[-1]["update_time"] = self.now

        self.grid.update = log_update

    def lidar(self):
        if not super().lidar():
            return False
        i = len(self.scans)
        np.save(self.out / "scans" / f"{i:05}.npy", self.points)
        self.scans.append(
            {
                "time": self.stamp,
                "received": self.now,
                "phase": self.phase,
                "origin": self.scan_origin.tolist(),
                "q": run.scan_pose(self.history, self.stamp)[1].tolist(),
                "count": len(self.points),
            }
        )
        return True

    def state(self):
        st = super().state()
        self.states.append(
            [
                self.now,
                self.phase,
                self.row,
                self.tier,
                *self.pos,
                *self.vel,
                *self.history[-1][2],
                self.goal,
            ]
        )
        return st

    def leg(self, target, yaw):
        self.goal = [*target[:2], run.FLOOR - target[2]]
        return super().leg(target, yaw)

    def send(self, cmd, rate):
        super().send(cmd, rate)
        self.commands.append([self.now, self.phase, *cmd, rate])

    def protect(self, cmd):
        try:
            super().protect(cmd)
        except run.Stop as exc:
            if str(exc) == "blocked":
                self.report["blocking_command"] = cmd.tolist()
                self.report["blocked_time"] = self.now
            raise

    def capture(self, names):
        self.seq, self.frame_time, images = self.cams.wait_frame(self.seq)
        self.frames += 1
        return (images[n] for n in names)

    def read(self):
        if getattr(self.args, "industrial", False):
            return self.read_labels()
        previous = set(self.hits)
        super().read()
        self.reads.append(
            [self.seq, self.frame_time, sorted(self.hits.keys() - previous)]
        )

    def read_labels(self):
        from demo_frames import boxes
        from industrial import associate

        codes, confirmed = [], []
        sides = "LR" if self.tier % 2 else "RL"
        for camera, (side, im) in enumerate(zip(sides, self.capture(CAMERAS[:2]))):
            found = boxes(im)
            valid = dict(run.pairs(self.row, side, self.tier))
            for cell, box in associate(found):
                if cell not in valid or cell in self.observed:
                    continue
                name = f"{self.row}{side}{self.tier}_{self.seq}.png"
                cv2.imencode(".png", im, [cv2.IMWRITE_PNG_COMPRESSION, 1])[1].tofile(
                    self.out / name
                )
                self.hits[cell] = self.hits[box] = name
                self.observed[cell] = box
                codes.extend((cell, box))
                if valid[cell] == box:
                    confirmed.append(cell)
                self.measurements.append(
                    {
                        "seq": self.seq,
                        "camera": CAMERAS[camera],
                        "time": self.frame_time,
                        "cell": cell,
                        "box": box,
                        "expected": valid[cell],
                        "image": name,
                        "speed": float(np.linalg.norm(self.vel)),
                        "corners": {c: found[c] for c in (cell, box)},
                    }
                )
        self.reads.append([self.seq, self.frame_time, codes, confirmed])
        self.last_frame = self.now

    def save(self, result):
        if getattr(self.args, "industrial", False):
            self.report["layout"] = "industrial"
            self.report["expected_pairs"] = (
                12
                if self.args.swap
                else self.args.rows * 2 * len(run.layout.HEIGHTS) * 6
            )
            self.report["control_swap"] = self.args.swap
            self.report["mismatches"] = [
                m for m in self.measurements if m["box"] != m["expected"]
            ]
            (self.out / "measurements.json").write_text(
                json.dumps(self.measurements, indent=2)
            )

        self.report["matches"] = getattr(self.grid, "matches", [])
        for name, data in {
            "scans": self.scans,
            "states": self.states,
            "commands": self.commands,
            "reads": self.reads,
        }.items():
            (self.out / (name + ".json")).write_text(json.dumps(data))
        return super().save(result)


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    parser.add_argument(
        "--case", choices=["clean", "repeat", *run.EXPECTED], default="clean"
    )
    parser.add_argument("--map", type=Path)
    parser.add_argument("--shifted", action="store_true")
    parser.add_argument("--speed", type=float, default=0.36)
    parser.add_argument("--rows", type=int, choices=[1, 2, 5], default=5)
    parser.add_argument(
        "--editor",
        default=r"C:\Program Files\Epic Games\UE_5.2\Engine\Binaries\Win64\UnrealEditor.exe",
    )
    parser.add_argument("--swap", action="store_true")
    parser.add_argument("--scale-test", action="store_true")
    args = parser.parse_args(argv)
    if (args.swap or args.scale_test) and (args.rows != 2 or args.case != "clean"):
        parser.error("Use --rows 2 --case clean with the industrial control fixtures")
    args.industrial = args.rows == 2
    if args.industrial:
        run.layout.industrial_layout()
    out = args.out.resolve()
    out.mkdir(parents=True)
    if shutil.disk_usage(out).free < 8 * 1024**3:
        raise RuntimeError("Insufficient space")
    args.settings = configure(out, args.speed, args.case, args.industrial)
    if args.scale_test:
        cfg = json.loads(args.settings.read_text())
        cfg["Vehicles"][VEHICLE]["Y"] = run.layout.ROWS[0]
        args.settings.write_text(json.dumps(cfg, indent=2))
    run.layout.scene._patch_msgpack_limits()
    import cosysairsim as a

    proc = run.launch(args, out)
    try:
        c = run.connect(a, proc)
        if args.industrial:
            for _ in range(250):
                if (out / "rack.txt.ready").exists():
                    break
                time.sleep(0.1)
            else:
                raise RuntimeError("Build the warehouse module before launch")
        run.layout.spawn(c, a, out, args.industrial)
        if args.industrial and (args.scale_test or args.swap):
            names = ["scale"] if args.scale_test else ["survey", "top"]
            for _ in range(12):
                views = c.simGetImages(
                    [a.ImageRequest(n, a.ImageType.Scene, False, False) for n in names],
                    VEHICLE,
                )
                time.sleep(0.045)
            for name, f in zip(names, views):
                view = run.bridge.decode_airsim_bgr(
                    f.image_data_uint8, f.width, f.height
                )
                cv2.imencode(".jpg", view, [1, 98])[1].tofile(out / (name + ".jpg"))
            if args.scale_test:
                return 0
        cams = Cameras(a, out)
        cams.start()
        try:
            cams.wait_frame(12)
            flight = RecordedFlight(a, c, args, out, cams)
            result = "error"
            try:
                flight.run()
                result = "landed"
            except run.Stop as exc:
                result = str(exc)
                flight.report["stop_phase"] = flight.phase
                flight.brake()
            finally:
                status = flight.save(result)
            time.sleep(1.0 / args.speed if args.case != "ambiguous" else 3 / args.speed)
        finally:
            cams.end.set()
            cams.join()
        if cams.error:
            raise cams.error
        return status
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=15)


if __name__ == "__main__":
    raise SystemExit(main())
