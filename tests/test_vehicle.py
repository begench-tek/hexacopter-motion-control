"""Tests of the vehicle image: rotor layout against the model, and drawing."""

import math
import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtGui import QColor, QImage, QPainter
from PySide6.QtWidgets import QApplication

from hmc import vehicle
from hmc.model import allocate
from hmc.shared import Params, State
from hmc.vehicle import ARM_ANGLES

P = Params()
HOVER = P.m * P.g
W, H = 800, 600
GREY = QColor("#808080")


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def faster(tau):
    """Rotors (0-based) that a torque speeds up by more than 0.01 %."""
    w = [math.sqrt(v) for v in allocate(HOVER, tau, P)]
    return {i for i in range(6) if w[i] > sum(w) / 6 * 1.0001}


def test_rotor_1_is_in_front():
    assert ARM_ANGLES[0] == 0.0


def test_roll_speeds_up_the_rotors_drawn_on_the_left():
    """Positive roll lowers the right side, so the rotors at +y push harder."""
    left = {i for i, a in enumerate(ARM_ANGLES) if math.sin(a) > 0.1}
    assert faster((0.01, 0.0, 0.0)) == left == {1, 2}


def test_pitch_speeds_up_the_rotors_drawn_at_the_back():
    """Positive pitch lowers the nose, so the rotors at -x push harder."""
    back = {i for i, a in enumerate(ARM_ANGLES) if math.cos(a) < -0.1}
    assert faster((0.0, 0.01, 0.0)) == back == {2, 3, 4}


def state(angles=(0.0, 0.0, 0.0), tau=(0.0, 0.0, 0.0), status="running"):
    rotors = tuple(math.sqrt(v) for v in allocate(HOVER, tau, P))
    return State(t=1.0, pos=(0.0, 0.0, 10.0), vel=(0.0, 0.0, 0.0), angles=angles,
                 rates=(0.0, 0.0, 0.0), rotors=rotors, status=status)


def draw(s):
    image = QImage(W, H, QImage.Format_RGB32)
    image.fill(GREY)
    painter = QPainter(image)
    vehicle.draw(painter, s, W)
    painter.end()
    return image


def test_panel_is_drawn_in_the_top_right_corner(app):
    image = draw(state())
    assert QColor(image.pixel(W - 30, 30)) != GREY
    assert QColor(image.pixel(30, 30)) == GREY
    assert QColor(image.pixel(W - 30, H - 30)) == GREY


def test_attitude_changes_the_picture(app):
    level = draw(state())
    assert draw(state(angles=(0.3, 0.0, 0.0))) != level      # roll
    assert draw(state(angles=(0.0, 0.3, 0.0))) != level      # pitch
    assert draw(state(angles=(0.0, 0.0, 1.0))) != level      # yaw


def test_a_manual_roll_command_changes_the_disc_colours(app):
    """flight_window.ROLL_PITCH_TORQUE changes the rotor speeds by only 0.2 %."""
    assert draw(state(tau=(0.010, 0.0, 0.0))) != draw(state())


@pytest.mark.parametrize("angles, status", [((math.pi, 0.0, 0.0), "running"),
                                            ((0.2, 0.5, 1.0), "crashed"),
                                            ((0.0, 0.0, 0.0), "stopped")])
def test_any_state_draws(app, angles, status):
    draw(state(angles=angles, status=status))


def test_panel_is_quick(app):
    s = state(angles=(0.2, 0.1, 0.5), tau=(0.01, 0.01, 0.0))
    draw(s)
    start = time.perf_counter()
    for _ in range(20):
        draw(s)
    per_frame = (time.perf_counter() - start) / 20
    print(f"vehicle panel drawn in {per_frame * 1e3:.2f} ms")
    assert per_frame < 0.010
