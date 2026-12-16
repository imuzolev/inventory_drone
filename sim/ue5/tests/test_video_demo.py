"""Offline recorder tests. No RPC, simulator, or video encoder required."""

import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import aisles_map as am
from aisles_scene import BASE, SETTINGS, panel
from demo_frames import boxes
from demo_review import packet_timing
from record_demo import CAMERAS, RecordedFlight, configure
from render_demo import (
    Mapping,
    blocked_points,
    counts,
    nearest,
    project,
    projector,
    quad,
    trial_folder,
)


def test_camera_copy_and_fov(tmp_path):
    original = SETTINGS.read_bytes()
    settings = json.loads(configure(tmp_path, 0.36).read_text())
    assert original == SETTINGS.read_bytes()
    cams = settings["Vehicles"]["Survey"]["Cameras"]
    assert tuple(cams) == CAMERAS
    assert cams["cam_left"]["CaptureSettings"][0]["FOV_Degrees"] == 68
    assert cams["cam_external"]["X"] < 0
    assert cams["cam_external"]["Pitch"] < 0
    wide = json.loads(configure(tmp_path, 0.36, "beam").read_text())
    external = wide["Vehicles"]["Survey"]["Cameras"]["cam_external"]
    assert external["CaptureSettings"][0]["FOV_Degrees"] == 102
    assert (external["X"], external["Pitch"]) == (-1.6, -6)


def test_beam_take_selection(tmp_path):
    assert trial_folder(tmp_path, "beam") == tmp_path / "beam"
    (tmp_path / "beam_wide").mkdir()
    assert trial_folder(tmp_path, "beam") == tmp_path / "beam_wide"
    assert trial_folder(tmp_path, "transfer") == tmp_path / "transfer"


def test_packet_timing_accepts_reordered_pts_and_checks_both_clocks():
    packets = [{"pts": p, "dts": d} for p, d in [(0, -400), (976, 0), (400, 576)]]
    pts, stats = packet_timing(packets, 3)
    assert pts.tolist() == [0, 400, 976]
    assert stats["min_dts_step_ticks"] == stats["min_pts_step_ticks"] == 400
    with pytest.raises(ValueError):
        packet_timing(packets, 4)
    for key in ("pts", "dts"):
        bad = [*packets[:2], {**packets[-1], key: packets[1][key]}]
        with pytest.raises(ValueError):
            packet_timing(bad, 3)


def test_frame_fanout():
    batch = {key: object() for key in CAMERAS}
    flight = RecordedFlight.__new__(RecordedFlight)
    flight.seq = -1
    flight.frames = 0
    flight.cams = SimpleNamespace(wait_frame=lambda after: (after + 1, 20.0, batch))
    assert tuple(flight.capture(CAMERAS)) == tuple(batch.values())
    assert flight.seq == 0
    assert next(flight.capture(["cam_down"])) is batch["cam_down"]
    assert flight.seq == 1 and flight.frame_time == 20.0


def test_sim_time_nearest_and_counts():
    times = np.array([1.0, 1.25, 1.375, 1.5])
    assert [nearest(times, t) for t in (0, 1.125, 1.23, 1.33, 2)] == [0, 0, 1, 2, 3]
    assert counts(
        [
            (1, 1.0, ["C1L11", "C1L11"]),
            (2, 2.0, ["B1L11", "C1R11"]),
            (3, 3.0, ["B1R11"]),
        ]
    ) == [(1.0, 1, 0), (2.0, 3, 1), (3.0, 4, 2)]


def test_corner_and_quadrant_order():
    found = boxes(panel(2, "R", 3))
    assert len(found) == 12 and len(found["B2R13"]) == 4
    tiles = [np.full((9, 16, 3), v, np.uint8) for v in [10, 20, 30, 40]]
    image = quad(np.zeros((78, 1920, 3), np.uint8), tiles)
    assert image.shape == (1080, 1920, 3)
    assert [image[y, x, 0] for y in (209, 700) for x in (350, 1300)] == [10, 20, 30, 40]


def test_projection_and_obstacle_filter():
    p = np.array([0.0, 0.0, -1.0])
    m = projector(p, 0.6, 9)
    uv = project([p, p + [0, 0, -1]], m)
    assert np.allclose(uv[0], [742, 566], atol=1)
    assert uv[1, 1] < uv[0, 1]
    obs = np.array([[0.9, 0, -1], [0.0, 0.0, 0.45], [3.0, 5.0, -1.0]])
    vec = np.array([0.9, 0, 0])
    zero = vec * 0
    assert am.clearance(obs, p, vec, zero)[1]
    assert np.array_equal(blocked_points(obs, p, vec, zero), obs[:1])
    assert not len(blocked_points(obs, p, -vec, zero))


def test_history_is_causal_and_exact(tmp_path):
    (tmp_path / "scans").mkdir()
    r = SimpleNamespace(folder=tmp_path, report={"source_map": None}, scans=[])
    pts = np.array([BASE + [0, 1, -1], BASE + [4, 0, -1]])
    for i, mode in enumerate(("close", None, "full")):
        np.save(tmp_path / "scans" / f"{i:05}.npy", pts)
        scan = {"time": i + 1, "received": i + 1.1, "origin": BASE.tolist()}
        if mode:
            scan["integrated"] = mode
        r.scans.append(scan)
    m = Mapping(r)
    m.advance(1.05)
    assert not m.grid.data.any()
    m.advance(1.1)
    assert m.stats[0] == 1
    m.advance(2.2)
    assert m.n == 2 and m.stats[0] == 1
    m.advance(3.2)
    expected = am.Grid()
    expected.update(BASE, pts[:1])
    expected.update(BASE, pts)
    assert np.array_equal(m.grid.data, expected.data)
    assert len(m.accumulated) == 2


def test_replay_rejects_repeated_timestamps(tmp_path):
    from render_demo import Replay

    for name, value in {
        "report": {"scenario": "clean"},
        "scans": [],
        "states": [[1, "start", 0, 0, 0, 0, 0]],
        "commands": [],
        "reads": [],
    }.items():
        (tmp_path / (name + ".json")).write_text(json.dumps(value))
    (tmp_path / "track.csv").write_text("time,gap\n")
    (tmp_path / "frames.csv").write_text(
        "seq,a,b,c,d\n0,100,100,100,100\n1,200,100,200,200\n"
    )
    with pytest.raises(ValueError, match="Non-monotonic"):
        Replay(tmp_path)


def test_braking_title_starts_at_command_before_next_state(tmp_path):
    from render_demo import Replay

    state = [1, "turn", 1, 2, 0, 0, -1, 0.17, 0, 0, 0, 0, 0, 1, None]
    for name, value in {
        "report": {"scenario": "beam", "result": "blocked", "blocked_time": 1.1},
        "scans": [],
        "states": [state, [1.13, "brake", *state[2:]]],
        "commands": [[1.1, "brake", 0, 0, 0, 0]],
        "reads": [],
    }.items():
        (tmp_path / (name + ".json")).write_text(json.dumps(value))
    (tmp_path / "track.csv").write_text("time,gap\n")
    (tmp_path / "frames.csv").write_text(
        "seq,a,b,c,d\n"
        + "".join(f"{i}" + f",{i * 100000000}" * 4 + "\n" for i in range(8, 14))
    )
    replay = Replay(tmp_path)
    assert replay.at(1.09).title == "Разворот"
    assert replay.at(1.1).title == "Торможение"
    assert replay.at(1.12).phase == "brake"
