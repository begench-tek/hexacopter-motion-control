"""Tests of the endless ground: grid spacing, grid lines and trees."""

import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtGui import QImage, QPainter
from PySide6.QtWidgets import QApplication

from hmc import fpv
from hmc.fpv import (
    GRID_LINES, GRID_MAX_HEIGHT, GRID_STEP, TREE_RADIUS, cell_random,
    grid_lines, grid_spacing, minor_alpha, trees_near,
)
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
    spacings = [grid_spacing(z / 10) for z in range(1, 20000)]
    assert spacings == sorted(spacings)
    assert all(z / 10 / s <= GRID_MAX_HEIGHT for z, s in zip(range(1, 20000), spacings))


def test_switching_grid_does_not_make_lines_jump():
    """Just below a switch the minor lines have gone; just above it the
    surviving lines are the new minor lines, at full strength."""
    for switch in (30.0, 150.0, 750.0):
        below, above = grid_spacing(switch), grid_spacing(switch + 1e-6)
        assert above == below * GRID_STEP
        assert minor_alpha(switch, below) == pytest.approx(0.0)
        assert minor_alpha(switch + 1e-6, above) == pytest.approx(1.0)


@pytest.mark.parametrize("x, y", [(0.0, 0.0), (12345.6, -98765.4), (-3e6, 2e6)])
def test_grid_is_around_the_vehicle_anywhere(x, y):
    """No edge: wherever the vehicle is, lines run close by in both directions."""
    lines = grid_lines(x, y, 10.0)
    assert len(lines) == 2 * (2 * GRID_LINES + 1)
    along_y = [a[0] for a, b, _ in lines if a[0] == b[0]]
    along_x = [a[1] for a, b, _ in lines if a[1] == b[1]]
    assert min(abs(gx - x) for gx in along_y) <= 5.0
    assert min(abs(gy - y) for gy in along_x) <= 5.0
    assert min(along_y) < x - 250 and max(along_y) > x + 250


def test_major_lines_are_on_multiples_of_five_spacings():
    for a, b, major in grid_lines(3.0, 7.0, 10.0):
        coordinate = a[0] if a[0] == b[0] else a[1]
        assert major == (round(coordinate / 10.0) % 5 == 0)


def test_cell_random_is_fixed_and_spread():
    values = [cell_random(ix, iy, 0) for ix in range(-30, 30) for iy in range(-30, 30)]
    assert values == [cell_random(ix, iy, 0) for ix in range(-30, 30)
                      for iy in range(-30, 30)]
    assert all(0.0 <= v < 1.0 for v in values)
    assert 0.4 < sum(v < 0.5 for v in values) / len(values) < 0.6


def test_trees_stay_where_they_are():
    """Fly 1 km away and back: the same trees are at the same places."""
    here = set(trees_near(100.0, 50.0))
    trees_near(1100.0, 50.0)
    assert set(trees_near(100.0, 50.0)) == here
    # Seen from a nearby point, the trees in the overlap are the same ones.
    there = set(trees_near(130.0, 50.0))
    overlap = {t for t in here if abs(t[0] - 130.0) ** 2 + (t[1] - 50.0) ** 2
               <= TREE_RADIUS ** 2}
    assert overlap <= there


def test_trees_are_within_reach():
    for tx, ty, height, radius in trees_near(-500.0, 777.0):
        assert (tx + 500) ** 2 + (ty - 777) ** 2 <= TREE_RADIUS ** 2
        assert 4.0 <= height <= 10.0


def test_moving_forward_changes_the_picture(app):
    """Before this commit the ground was plain; now the grid shows motion."""
    assert draw((0.0, 0.0, 10.0)) != draw((3.0, 0.0, 10.0))


def test_grid_repeats_every_five_spacings(app, monkeypatch):
    """Without trees, 50 m further on the picture is the same: the motion is
    smooth and endless. (Major lines are every 5 spacings, so 10 m is not.)"""
    monkeypatch.setattr(fpv, "TREE_CHANCE", 0.0)
    a, b = draw((5.0, 0.0, 10.0)), draw((55.0, 0.0, 10.0))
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
