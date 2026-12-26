"""Tests of the endless ground: grid spacing, grid lines and trees."""

import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtGui import QImage, QPainter
from PySide6.QtWidgets import QApplication

from hmc import fpv
from hmc.fpv import GRID_LINES, GRID_MAX_HEIGHT, TREE_RADIUS, grid_lines, grid_spacing, trees_near
from hmc.shared import State
from hmc.view import render

W, H = 800, 600


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def draw(pos, angles=(0.0, 0.0, 0.0)):
    s = State(t=1.0, pos=pos, vel=(0.0, 0.0, 0.0), angles=angles,
              rates=(0.0, 0.0, 0.0), rotors=(1163.7,) * 6, status="running")
    image = QImage(W, H, QImage.Format_RGB32)
    painter = QPainter(image)
    render(painter, s, W, H)
    painter.end()
    return image


@pytest.mark.parametrize("z, spacing", [(1, 10), (10, 10), (30, 10), (31, 50),
                                        (150, 50), (151, 250), (1000, 1250)])
def test_grid_gets_coarser_with_altitude(z, spacing):
    assert grid_spacing(z) == spacing


def test_spacing_never_shrinks_while_climbing():
    heights = [z / 10 for z in range(1, 20000)]
    spacings = [grid_spacing(z) for z in heights]
    assert spacings == sorted(spacings)
    assert all(z / s <= GRID_MAX_HEIGHT for z, s in zip(heights, spacings))


@pytest.mark.parametrize("x, y", [(0.0, 0.0), (12345.6, -98765.4), (-3e6, 2e6)])
def test_grid_is_around_the_vehicle_anywhere(x, y):
    """No edge: wherever the vehicle is, lines run close by in both directions."""
    lines = grid_lines(x, y, 10.0)
    assert len(lines) == 2 * (2 * GRID_LINES + 1)
    along_y = [a[0] for a, b in lines if a[0] == b[0]]
    along_x = [a[1] for a, b in lines if a[1] == b[1]]
    assert min(abs(gx - x) for gx in along_y) <= 5.0
    assert min(abs(gy - y) for gy in along_x) <= 5.0
    assert min(along_y) < x - 250 and max(along_y) > x + 250


def test_trees_stay_where_they_are():
    """Fly 1 km away and back: the same trees are at the same places, even
    when they have to be made again."""
    here = set(trees_near(100.0, 50.0))
    trees_near(1100.0, 50.0)
    assert set(trees_near(100.0, 50.0)) == here
    fpv._trees.clear()
    assert set(trees_near(100.0, 50.0)) == here


def test_trees_are_within_reach_and_not_everywhere():
    trees = trees_near(-500.0, 777.0)
    for tx, ty, height in trees:
        assert (tx + 500) ** 2 + (ty - 777) ** 2 <= TREE_RADIUS ** 2
        assert 4.0 <= height <= 10.0
    cells = 3.14 * TREE_RADIUS ** 2 / fpv.TREE_CELL ** 2
    assert 0.3 * cells < len(trees) < 0.7 * cells


def test_moving_forward_changes_the_picture(app):
    assert draw((0.0, 0.0, 10.0)) != draw((3.0, 0.0, 10.0))


def test_grid_repeats_every_spacing(app, monkeypatch):
    """Without trees and clouds, 10 m further on the picture is the same: the
    motion is smooth and endless."""
    monkeypatch.setattr(fpv, "TREE_CHANCE", 0.0)
    monkeypatch.setattr(fpv, "_trees", {})
    monkeypatch.setattr(fpv, "CLOUD_CHANCE", 0.0)
    monkeypatch.setattr(fpv, "_clouds", {})
    a, b = draw((5.0, 0.0, 10.0)), draw((15.0, 0.0, 10.0))
    points = [(x, y) for x in range(0, W, 7) for y in range(0, H, 7)]
    same = sum(a.pixel(x, y) == b.pixel(x, y) for x, y in points)
    assert same / len(points) > 0.99


@pytest.mark.parametrize("z", [2.0, 10.0, 100.0, 1000.0])
def test_a_frame_with_grid_and_trees_is_quick(app, z):
    draw((0.0, 0.0, z), (0.1, 0.2, 0.3))
    start = time.perf_counter()
    for _ in range(10):
        draw((0.0, 0.0, z), (0.1, 0.2, 0.3))
    per_frame = (time.perf_counter() - start) / 10
    print(f"z = {z:6.0f} m: frame drawn in {per_frame * 1e3:.2f} ms")
    assert per_frame < 0.020


# --- clouds ---

def test_clouds_stay_where_they_are():
    here = sorted(fpv.clouds_near(0.0, 0.0))
    fpv.clouds_near(5000.0, 0.0)
    fpv._clouds.clear()
    assert sorted(fpv.clouds_near(0.0, 0.0)) == here


def test_clouds_are_up_in_the_sky_and_near():
    puffs = fpv.clouds_near(1234.0, -567.0)
    assert len(puffs) > 20
    for px, py, pz, r in puffs:
        assert 70.0 <= pz <= 170.0 and 20.0 <= r <= 35.0
        assert (px - 1234) ** 2 + (py + 567) ** 2 <= (fpv.CLOUD_RADIUS + 60) ** 2


def test_clouds_are_drawn_in_the_sky(app, monkeypatch):
    """Level flight: the sky is above the horizon at y = 407."""
    with_clouds = draw((0.0, 0.0, 10.0))
    monkeypatch.setattr(fpv, "CLOUD_CHANCE", 0.0)
    monkeypatch.setattr(fpv, "_clouds", {})
    without = draw((0.0, 0.0, 10.0))
    sky = [(x, y) for x in range(0, W, 5) for y in range(0, 400, 5)]
    assert sum(with_clouds.pixel(x, y) != without.pixel(x, y) for x, y in sky) > 50
