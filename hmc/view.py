"""The flight view: the frame loop T2 and everything shown in it.

    +--------------------------------------+
    | Scene: FPV (hmc/fpv.py),   vehicle   |
    | readout, nose marker       panel     |
    +---------------------------+----------+
    | last 10 positions and     | system   |
    | velocities (R8)           | params   |
    +---------------------------+----------+

FlightView is created by the flight window (hmc/flight_window.py) with the
simulator's get_state. Every FRAME_MS a timer takes the newest State; the
scene draws that one snapshot, so all parts of a frame show the same moment.
Keys are handled by the flight window, not here.
"""

import csv
import time
from collections import deque
from math import cos, hypot, sin
from pathlib import Path

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QAbstractItemView, QGroupBox, QHBoxLayout, QHeaderView, QLabel, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from . import fpv, vehicle
from .camera import apply, fpv_camera, rotation

FRAME_MS = 50                     # T2 period, R10
HISTORY_ROWS = 10                 # R8
FRAME_LOG_LENGTH = 100_000        # frames kept for the log (over 1 h at 50 ms)
STATS_FRAMES = 20                 # frames averaged for the on-screen frame rate
SAMPLE_PERIOD = 0.5               # s of simulated time between table rows
NOSE_DISTANCE = 1000.0            # m; far away, so the markers show a direction
MIN_MARKER_SPEED = 0.3            # m/s; slower, the velocity marker is hidden
VELOCITY = QColor("#00e676")
TEXT = QColor("#ffffff")
SHADOW = QColor(0, 0, 0, 160)
CRASH = QColor("#ff5252")


def render(painter, state, width, height, stats=""):
    """Draw one frame of state on a width x height area.

    stats is a line about T2's own timing, shown under the readout. Kept
    outside the widget so that tests can draw into an image.
    """
    painter.setRenderHint(QPainter.Antialiasing)
    camera = fpv_camera(state.pos, state.angles, width, height)
    fpv.draw(painter, camera, width, height)
    draw_nose(painter, camera, state)
    draw_velocity(painter, camera, state)
    vehicle.draw(painter, state, width)
    draw_readout(painter, state, stats)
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


def draw_velocity(painter, camera, state):
    """A green circle with wings where the vehicle is moving.

    The W marker shows where the nose points, this one where the vehicle goes.
    Both are points far away in their direction, projected like everything else.
    It shows the direction only; how fast is in the readout. Below
    MIN_MARKER_SPEED, or when moving backwards (behind the camera), it is hidden.
    """
    speed = hypot(*state.vel)
    if speed < MIN_MARKER_SPEED:
        return
    ahead = tuple(p + v / speed * NOSE_DISTANCE for p, v in zip(state.pos, state.vel))
    point = camera.project(ahead)
    if point is None:             # moving backwards: the direction is behind the camera
        return
    x, y = point
    painter.setPen(QPen(VELOCITY, 2))
    painter.setBrush(Qt.NoBrush)
    painter.drawEllipse(QPointF(x, y), 7, 7)
    painter.drawLine(QPointF(x - 7, y), QPointF(x - 17, y))
    painter.drawLine(QPointF(x + 7, y), QPointF(x + 17, y))
    painter.drawLine(QPointF(x, y - 7), QPointF(x, y - 13))


def draw_readout(painter, state, stats):
    """Time, altitude, speed, missed deadlines and frame timing, top left."""
    font = QFont()
    font.setFamilies(["Consolas", "Courier New", "monospace"])
    font.setStyleHint(QFont.Monospace)
    font.setPointSize(10)
    painter.setFont(font)
    speed = hypot(*state.vel)
    # Speed along the nose's heading, to its right and up: zero forward and
    # right means the vehicle has stopped, whichever way it has turned.
    vx, vy, vz = state.vel
    psi = state.angles[2]
    forward = vx * cos(psi) + vy * sin(psi)
    right = vx * sin(psi) - vy * cos(psi)
    lines = [f"t {state.t:7.1f} s",
             f"altitude {state.pos[2]:7.1f} m",
             f"speed {speed:6.1f} m/s",
             f"  forward {forward:+5.1f}  right {right:+5.1f}  up {vz:+5.1f}",
             f"missed deadlines {state.missed}",
             stats]
    # White text with a dark shadow, readable on sky and ground.
    for i, line in enumerate(lines):
        y = 20 + 16 * i
        painter.setPen(SHADOW)
        painter.drawText(QPointF(11, y + 1), line)
        painter.setPen(TEXT)
        painter.drawText(QPointF(10, y), line)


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


class Scene(QWidget):
    """The drawing area. Draws self.state with render()."""

    def __init__(self, state):
        super().__init__()
        self.state = state
        self.stats = ""
        self.setMinimumSize(640, 400)
        # paintEvent covers every pixel, so Qt need not clear the widget first.
        self.setAttribute(Qt.WA_OpaquePaintEvent)

    def paintEvent(self, event):
        painter = QPainter(self)
        render(painter, self.state, self.width(), self.height(), self.stats)
        painter.end()


class FlightView(QWidget):
    """Scene, history table and parameters, refreshed every FRAME_MS (task T2)."""

    def __init__(self, get_state, config, parent=None):
        super().__init__(parent)
        self.get_state = get_state
        self.config = config
        self.state = get_state()
        self.history = deque(maxlen=HISTORY_ROWS)   # newest first
        self.frames = deque(maxlen=FRAME_LOG_LENGTH)   # (start, finish) of each frame
        self._last_t = self.state.t
        self._shown_params = None

        self.scene = Scene(self.state)

        # R8: last positions and velocities, one row per SAMPLE_PERIOD.
        self.table = QTableWidget(HISTORY_ROWS, 7)
        self.table.setHorizontalHeaderLabels(
            ["t (s)", "x (m)", "y (m)", "z (m)", "vx (m/s)", "vy (m/s)", "vz (m/s)"])
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.verticalHeader().setVisible(False)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.setVerticalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        # Rows just taller than the text; the table just tall enough for all.
        self.table.verticalHeader().setDefaultSectionSize(
            self.table.fontMetrics().height() + 4)
        row = self.table.verticalHeader().defaultSectionSize()
        self.table.setFixedHeight(self.table.horizontalHeader().sizeHint().height()
                                  + HISTORY_ROWS * row + 2 * self.table.frameWidth())
        history_box = QGroupBox(f"Last {HISTORY_ROWS} positions and velocities, "
                                f"every {SAMPLE_PERIOD:g} s")
        QVBoxLayout(history_box).addWidget(self.table)

        # R9: current system parameters.
        self.params_label = QLabel()
        self.params_label.setTextFormat(Qt.RichText)
        self.params_label.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        params_box = QGroupBox("System parameters")
        QVBoxLayout(params_box).addWidget(self.params_label)

        bottom = QHBoxLayout()
        bottom.addWidget(history_box, 3)
        bottom.addWidget(params_box, 2)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.addWidget(self.scene, 1)
        layout.addLayout(bottom)

        # Keys fly the vehicle, so nothing here may take the keyboard focus.
        for widget in [self, *self.findChildren(QWidget)]:
            widget.setFocusPolicy(Qt.NoFocus)

        self.tick()
        self._timer = QTimer(self)
        self._timer.setTimerType(Qt.PreciseTimer)
        self._timer.timeout.connect(self.tick)
        self._timer.start(FRAME_MS)

    def tick(self):
        """One release of T2: take the newest state and show it.

        The time from start to finish is the frame's whole work, logged for the
        timing analysis while the vehicle flies.
        """
        start = time.perf_counter()
        state = self.get_state()
        self.state = state

        # A new flight starts again at t = 0: forget the old one.
        if state.t < self._last_t:
            self.history.clear()
            self.frames.clear()
        self._last_t = state.t
        if not self.history or state.t >= self.history[0].t + SAMPLE_PERIOD:
            self.history.appendleft(state)
            self._show_history()

        # Parameters change rarely (mass in flight, new start): redraw only then.
        if state.params != self._shown_params:
            self._shown_params = state.params
            self._show_params(state.params)

        self.scene.state = state
        self.scene.stats = self._stats()
        self.scene.repaint()          # draws now, so the time below includes it
        if state.status == "running":
            self.frames.append((start, time.perf_counter()))

    def _stats(self):
        """Frame rate and work per frame over the last STATS_FRAMES frames."""
        recent = list(self.frames)[-STATS_FRAMES:]
        if len(recent) < 2:
            return ""
        period = (recent[-1][0] - recent[0][0]) / (len(recent) - 1)
        work = sum(f - s for s, f in recent) / len(recent)
        return f"frames {1 / period:4.1f}/s, {work * 1e3:4.1f} ms each"

    def save_frame_log(self, path):
        """Write one line per frame of the flight: when it started, the time
        since the frame before (period), and how long its work took."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        rows = list(self.frames)
        with path.open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["start_s", "period_ms", "work_ms", "late"])
            for i, (s, f) in enumerate(rows):
                period = (s - rows[i - 1][0]) * 1e3 if i else 0.0
                writer.writerow([f"{s - rows[0][0]:.6f}", f"{period:.3f}",
                                 f"{(f - s) * 1e3:.3f}", int(f - s > FRAME_MS / 1e3)])

    def _show_history(self):
        self.table.clearContents()
        for row, s in enumerate(self.history):
            for column, value in enumerate((s.t, *s.pos, *s.vel)):
                # + 0.0 turns -0.0 into 0.0, so the table shows no "-0.00".
                item = QTableWidgetItem(f"{round(value, 2) + 0.0:.2f}")
                item.setTextAlignment(Qt.AlignRight | Qt.AlignVCenter)
                self.table.setItem(row, column, item)

    def _show_params(self, p):
        """Vehicle parameters now; values changed since the start are orange."""
        start = self.config.params
        rows = [("Mass m", "m", "kg"), ("Arm length l", "l", "m"), ("Gravity g", "g", "m/s²"),
                ("Lift k", "k", "N s²"), ("Drag b", "b", "N m s²"), ("Ixx", "Ixx", "kg m²"),
                ("Iyy", "Iyy", "kg m²"), ("Izz", "Izz", "kg m²"), ("Rotor Ir", "Ir", "kg m²")]
        lines = []
        for label, name, unit in rows:
            value = getattr(p, name)
            text = f"{label}: {value:.4g} {unit}"
            if value != getattr(start, name):
                text = f"<span style='color:#e65100'><b>{text}</b> " \
                       f"(start {getattr(start, name):.4g})</span>"
            lines.append(text)
        c = self.config
        lines.append(f"Method: {c.method.upper()}")
        lines.append(f"Modelling step: {c.dt_model * 1e3:g} ms, "
                     f"control step: {c.dt_control * 1e3:g} ms")
        self.params_label.setText("<br>".join(lines))
