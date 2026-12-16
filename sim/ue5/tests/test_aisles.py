"""Offline checks for the isolated SimpleFlight mission."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from types import SimpleNamespace

import aisles_scene as layout
from aisles_map import (
    FREE,
    HIT,
    UNKNOWN,
    Grid,
    Stop,
    clearance,
    indices,
    scan_pose,
    transform,
)
from run_aisles import Flight, decode, obstacle_gap


def test_route_and_labels():
    plan = list(layout.route(5))
    assert plan[0][3][:2] == plan[-1][3][:2] == tuple(layout.BASE[:2])
    assert layout.LANE < layout.CENTER - layout.WIDTH / 2
    scans = [(r, t, pos, yaw) for name, r, t, pos, yaw in plan if name == "scan"]
    assert [(r, t) for r, t, _, _ in scans] == [
        (r, t) for r in range(1, 6) for t in range(1, 5)
    ]
    assert len({pos[1] for _, _, pos, _ in scans}) == 5
    assert len({pos[2] for _, _, pos, _ in scans}) == 4
    assert [a for *_, a in scans] == [0, 180] * 10
    assert sum(leg[0] == "scan" for leg in layout.route(1)) == 4
    codes = set()
    for r, t, _, _ in scans:
        for side in "LR":
            expected = {c for pair in layout.pairs(r, side, t) for c in pair}
            assert not codes & expected
            codes.update(expected)
    assert len(codes) == 480
    for side in "LR":
        assert decode(layout.panel(3, side, 4)) == {
            c for pair in layout.pairs(3, side, 4) for c in pair
        }


def test_sensor_frame_and_pose():
    q = np.array([0, 0, 1, 1]) / np.sqrt(2)
    p = np.array([2.0, 3.0, 1.0])
    np.testing.assert_allclose(
        transform([0, 0, 0, 1, 0, 0, np.nan, 2, 3], p, q), [[2, 4, 1]]
    )
    with pytest.raises(Stop, match="lidar"):
        transform([0, 0, 0], p, q)
    pos, rot = scan_pose([(0, p, q), (0.1, p + 1, -q)], 0.1)
    np.testing.assert_allclose(pos, p + 0.5)
    np.testing.assert_allclose(rot, q)


def test_occupancy(tmp_path):
    g = Grid()
    p = np.array([0.0, -10.0, -1.0])
    g.update(p, np.array([p + [2, 0, 0]]))
    g.update(p, np.array([p + [3, 0, 0]]))
    path = tmp_path / "map.npz"
    g.save(path)
    data = Grid.load(path).data
    assert data[tuple(indices(p + [1, 0, 0]))] == FREE
    assert data[tuple(indices(p + [2, 0, 0]))] == HIT
    assert data[tuple(indices(p + [4, 0, 0]))] == UNKNOWN


def test_relocalization_displaced_and_ambiguous():
    pts = np.random.default_rng(42).uniform([-1, -1, -3], [2, 1, -1], (300, 3))
    g = Grid()
    base = layout.BASE
    other = base + [0, -9, 0]
    offset = base + [0.2, -0.1, 0]
    g.update(offset, pts + offset)
    score, match = g.locate(pts, [base, other])
    assert score > 0.99
    np.testing.assert_allclose(match, offset)
    g.update(other, pts + other)
    with pytest.raises(Stop, match="ambiguous"):
        g.locate(pts, [base, other])
    with pytest.raises(Stop, match="unlocalized"):
        g.locate(pts[:20], [base])


@pytest.mark.parametrize(
    "axis", [np.array(v) for v in [(1, 0, 0), (0, -1, 0), (0, 0, 1), (0, 0, -1)]]
)
def test_sweep(axis):
    p = np.array([0.0, -10.0, -3.0])
    surface = np.array([p + 1.1 * axis])
    zero = np.zeros(3)
    assert not clearance(surface, p, zero, zero)[1]
    assert clearance(surface, p, axis, zero)[1]
    assert clearance(surface, p, zero, axis)[1]
    assert not clearance(surface, p, -axis, -axis)[1]


def test_stale_scan_cancels_motion(monkeypatch, tmp_path):
    import run_aisles as runner

    clock = [1.50]
    samples = iter([1.0] * 30)

    def lidar(*args):
        return SimpleNamespace(time_stamp=next(samples) * 1e9)

    f = Flight(
        None,
        SimpleNamespace(getLidarData=lidar),
        SimpleNamespace(map=None, case="clean", rows=1),
        tmp_path,
    )
    f.pos = layout.BASE.copy()
    f.vel = np.array([1.0, 0.0, 0.0])
    f.now, f.stamp, f.yaw = clock[0], 1.0, 0.0
    sent = []

    def tick():
        clock[0] += 0.05
        f.now = clock[0]

    f.state = tick
    f.send = lambda cmd, rate: sent.append(cmd)
    monkeypatch.setattr(runner.time, "sleep", lambda _: None)
    with pytest.raises(Stop, match="lidar"):
        f.protect(np.array([1.0, 0.0, 0.0]))
    assert len(sent) > 1
    assert all(cmd[0] <= 0 for cmd in sent)
    assert f.track[0][1] == "hold"


def test_contact_must_be_new_and_on_pad(tmp_path):
    def vec(x, y, z):
        return SimpleNamespace(x_val=x, y_val=y, z_val=z, w_val=1.0)

    pos = vec(0, 0, 0.055)
    col = SimpleNamespace(
        position=pos, object_name="aisle_pad", time_stamp=1, normal=vec(0, 0, -1)
    )
    state = SimpleNamespace(
        timestamp=1000000000,
        kinematics_estimated=SimpleNamespace(
            position=pos, linear_velocity=vec(0, 0, 0), orientation=vec(0, 0, 0)
        ),
    )
    c = SimpleNamespace(
        simGetCollisionInfo=lambda _: col, getMultirotorState=lambda _: state
    )
    a = SimpleNamespace(
        utils=SimpleNamespace(quaternion_to_euler_angles=lambda _: (0, 0, 0))
    )
    f = Flight(a, c, SimpleNamespace(map=None, case="clean", rows=1), tmp_path)
    f.state()
    f.airborne = True
    f.phase = "return"
    f.state()
    assert len(f.report["ground"]) == 1
    col.time_stamp = 2
    with pytest.raises(Stop, match="collision"):
        f.state()
    f.phase = "land"
    col.time_stamp = 3
    f.state()
    assert len(f.report["ground"]) == 2
    col.object_name = "rack"
    col.time_stamp = 4
    with pytest.raises(Stop, match="collision"):
        f.state()
    state.kinematics_estimated.position = vec(np.nan, 0, 0)
    with pytest.raises(Stop, match="position"):
        f.state()


def test_obstacle_gap_at_beam():
    x, y, h, size = layout.OBSTACLES["beam"]
    assert obstacle_gap(np.array([[x, y, layout.FLOOR - h]]), "beam") == 0.0
    assert obstacle_gap(
        np.array([[x, y, layout.FLOOR - h + size[2] / 2 + 0.44]]), "beam"
    ) == pytest.approx(0.2)
