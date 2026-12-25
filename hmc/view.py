"""The flight view: the frame loop T2 and everything drawn in it.

FlightView is created by the flight window (hmc/flight_window.py) with the
simulator's get_state. Every FRAME_MS a timer takes the newest State and asks
Qt to repaint; paintEvent then draws that one snapshot, so all parts of a
frame show the same moment. Keys are handled by the flight window, not here.
"""

from math import hypot

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QWidget

from . import fpv
from .camera import apply, fpv_camera, rotation

FRAME_MS = 50                     # T2 period, R10
NOSE_DISTANCE = 1000.0            # m; far away, so the marker shows a direction
TEXT = QColor("#ffffff")
SHADOW = QColor(0, 0, 0, 160)
CRASH = QColor("#ff5252")


def render(painter, state, width, height):
    """Draw one frame of state on a width x height area.

    Kept outside the widget so that tests can draw into an image.
    """
    painter.setRenderHint(QPainter.Antialiasing)
    camera = fpv_camera(state.pos, state.angles, width, height)
    fpv.draw(painter, camera, width, height)
    draw_nose(painter, camera, state)
    draw_readout(painter, state)
    draw_status(painter, state, width, height)


def draw_nose(painter, camera, state):
    """A small W marker where the nose points.

    The camera is tilted up, so in level flight the marker is below the centre.
    """
    nose = apply(rotation(*state.angles), (NOSE_DISTANCE, 0.0, 0.0))
    p = camera.project(tuple(s + n for s, n in zip(state.pos, nose)))
    if p is None:
        return
    x, y = p
    painter.setPen(QPen(TEXT, 2))
    painter.drawPolyline([QPointF(x - 22, y), QPointF(x - 10, y), QPointF(x - 5, y + 6),
                          QPointF(x, y), QPointF(x + 5, y + 6), QPointF(x + 10, y),
                          QPointF(x + 22, y)])


def _text(painter, x, y, text):
    """White text with a dark shadow, readable on sky and ground."""
    painter.setPen(SHADOW)
    painter.drawText(QPointF(x + 1, y + 1), text)
    painter.setPen(TEXT)
    painter.drawText(QPointF(x, y), text)


def draw_readout(painter, state):
    """Time, altitude, speed and missed deadlines in the top left corner."""
    font = QFont()
    font.setFamilies(["Consolas", "Courier New", "monospace"])
    font.setStyleHint(QFont.Monospace)
    font.setPointSize(10)
    painter.setFont(font)
    speed = hypot(*state.vel)
    lines = [f"t {state.t:7.1f} s",
             f"altitude {state.pos[2]:7.1f} m",
             f"speed {speed:6.1f} m/s",
             f"missed deadlines {state.missed}"]
    for i, line in enumerate(lines):
        _text(painter, 10, 20 + 16 * i, line)


def draw_status(painter, state, width, height):
    """A message in the middle when the vehicle is not flying."""
    if state.status == "running":
        return
    font = QFont()
    font.setPointSize(16)
    font.setBold(True)
    painter.setFont(font)
    if state.status == "crashed":
        painter.fillRect(0, 0, width, height, QColor(120, 0, 0, 70))
        text, color = f"CRASHED\n{state.message}", CRASH
    else:
        text, color = "Stopped. Press Start or Enter.", TEXT
    rect = painter.window().adjusted(20, 0, -20, 0)
    painter.setPen(SHADOW)
    painter.drawText(rect.translated(1, 1), Qt.AlignCenter | Qt.TextWordWrap, text)
    painter.setPen(color)
    painter.drawText(rect, Qt.AlignCenter | Qt.TextWordWrap, text)


class FlightView(QWidget):
    """FPV scene of the flight, refreshed every FRAME_MS (task T2)."""

    def __init__(self, get_state, config, parent=None):
        super().__init__(parent)
        self.get_state = get_state
        self.config = config
        self.state = get_state()
        self.setMinimumSize(640, 480)
        self.setFocusPolicy(Qt.NoFocus)
        # paintEvent covers every pixel, so Qt need not clear the widget first.
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self._timer = QTimer(self)
        self._timer.setTimerType(Qt.PreciseTimer)
        self._timer.timeout.connect(self.tick)
        self._timer.start(FRAME_MS)

    def tick(self):
        """One release of T2: take the newest state and schedule a repaint."""
        self.state = self.get_state()
        self.update()

    def paintEvent(self, event):
        painter = QPainter(self)
        render(painter, self.state, self.width(), self.height())
        painter.end()
