"""Offline acceptance of the two-aisle survey, separate from the legacy five."""

import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import industrial as wh
from demo_frames import boxes
from record_demo import configure
from render_demo import counts


def test_central_back_to_back():
    faces = list(wh.faces())
    assert len(faces) == 4
    b, a, d, c = faces
    assert a[3] - b[3] == pytest.approx(3.50)
    assert c[3] - d[3] == pytest.approx(3.50)
    assert b[3] - c[3] - 2 * wh.DEPTH == pytest.approx(0.12)
    assert b[:2] == (1, "L") and c[:2] == (2, "R")
    assert wh.PALLET[0] + 0.084 < wh.BAY
    assert wh.LANE + 1.42 < wh.START - wh.BAY / 2


def test_mechanical_fit_and_stickers(tmp_path):
    parts = [line.split() for line in wh.geometry(tmp_path)]
    labels = {v[1][:-4]: v for v in parts if v[1].endswith(".png") and len(v[1]) > 5}
    assert len(labels) == 192
    assert all(v[2] == "0" for v in labels.values())
    cartons = []
    pallets = []
    for part in parts:
        pos = np.asarray(part[3:6], float)
        size = np.asarray(part[6:9], float)
        if abs(float(part[9])) == 90:
            size = size[[1, 0, 2]]
        if "SM_box_" in part[0]:
            cartons.append((pos, size))
        elif "wooden_pallet" in part[0]:
            pallets.append((pos, size))
    assert len(pallets) == 96
    bodies = np.asarray(cartons + pallets)
    centre, dims = bodies[:, 0], bodies[:, 1]
    overlap = (dims[:, None] + dims[None, :]) / 2 - abs(
        centre[:, None] - centre[None, :]
    )
    assert np.count_nonzero((overlap > 1e-6).all(axis=2)) == len(bodies)
    for code, part in labels.items():
        xyz = np.asarray(part[3:6], float)
        assert list(boxes(wh.label(code))) == [code]
        if code.startswith("C"):
            assert xyz[2] == pytest.approx(wh.HEIGHTS[int(code[-1]) - 1] - 0.27)
            assert float(part[8]) < 0.21
        else:
            assert any(
                abs(abs(p[1] - xyz[1]) - s[1] / 2) < 0.002
                and abs(p[0] - xyz[0]) + 0.205 / 2 < s[0] / 2
                and abs(p[2] - xyz[2]) + 0.16 / 2 < s[2] / 2
                for p, s in cartons
            )


def test_swapped_boxes_and_unrelated_reads(tmp_path):
    def positions(swap):
        return {
            v[1]: v[3:6]
            for v in map(str.split, wh.geometry(tmp_path, swap))
            if v[1].endswith(".png")
        }

    orig, exchange = positions(False), positions(True)
    assert {k for k in orig if orig[k] != exchange[k]} == {"B1L21.png", "B1L31.png"}
    for i, j in [(2, 3), (3, 2)]:
        assert float(exchange[f"B1L{i}1.png"][0]) == pytest.approx(
            float(orig[f"B1L{i}1.png"][0]) + (j - i) * wh.BAY
        )
    square = np.array([[0, 0], [80, 0], [80, 80], [0, 80]])
    scene = {
        "C1L21": square + [0, 300],
        "C1L31": square + [900, 300],
        "B1L31": square,
        "B1L21": square + [890, 0],
    }
    assert set(wh.associate(scene)) == {("C1L21", "B1L31"), ("C1L31", "B1L21")}
    assert not wh.associate({"C1L21": square, "B1L21": square + [0, 300]})
    assert not wh.associate({"C1L21": square + [0, 300], "B1L21": square + [400, 0]})
    assert not wh.associate(
        {"C1L21": square + [0, 300], "B1L21": square, "Bother": square + [100, 0]}
    )
    assert counts([(1, 2, list(scene), []), (2, 3, ["C1L41", "B1L41"], ["C1L41"])]) == [
        (2, 4, 0),
        (3, 6, 1),
    ]


def test_camera_centres(tmp_path):
    import json

    cams = json.loads(configure(tmp_path, 0.29, industrial=True).read_text())[
        "Vehicles"
    ]["Survey"]["Cameras"]
    assert [cams[n]["Y"] for n in ("cam_left", "cam_right")] == [-0.147, 0.147]
    assert cams["cam_down"]["Z"] < 0.06
    assert abs(cams["cam_external"]["X"]) < wh.HALF


def test_industrial_route_anchors_and_resume_legacy(monkeypatch):
    import aisles_map
    import aisles_scene as layout

    # This mirrors the separate process used for each layout.
    base = layout.BASE.copy()
    obstacles = layout.OBSTACLES.copy()
    with monkeypatch.context() as patch:
        for name in [
            "LANE",
            "HOME",
            "ROWS",
            "HEIGHTS",
            "CENTER",
            "BAY",
            "WIDTH",
            "START",
            "END",
        ]:
            patch.setattr(layout, name, getattr(layout, name))
        try:
            layout.industrial_layout()
            scans = [leg for leg in layout.route(2) if leg[0] == "scan"]
            assert [(r, t, yaw) for _, r, t, _, yaw in scans] == [
                (r, t, 0 if t % 2 else 180) for r in (1, 2) for t in (1, 2, 3, 4)
            ]
            assert {p[1] for p in aisles_map.anchors()[1:]} == set(wh.ROWS)
            assert all(
                aisles_map.inside(aisles_map.indices(p)) for p in aisles_map.anchors()
            )
            assert wh.OBSTACLES["transfer"][1] == pytest.approx(sum(wh.ROWS) / 2)
            assert wh.OBSTACLES["beam"][0] == pytest.approx(scans[0][3][0])
        finally:
            layout.BASE[:] = base
            layout.OBSTACLES.update(obstacles)
    assert len([leg for leg in layout.route(5) if leg[0] == "scan"]) == 20


def test_pallet_has_load_and_no_label_collision(tmp_path):
    parts = [line.split() for line in wh.geometry(tmp_path, fixture="pallet")]
    assert "SM_wooden_pallet" in parts[0][0]
    assert all("SM_box_" in part[0] for part in parts[1:])
    assert all(part[2] == "1" for part in parts)
    assert max(float(v[5]) + float(v[8]) / 2 for v in parts) == pytest.approx(
        wh.OBSTACLES["pallet"][3][2]
    )
