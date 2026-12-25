"""The first-person scene (R6): sky, ground and horizon.

Draws with QPainter what a Camera from hmc.camera sees. The horizon comes from
the camera, so it is exact for any attitude, upside down included.
"""

from math import hypot

from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QColor, QLinearGradient, QPen, QPolygonF

SKY_HIGH = QColor("#2f6db5")
SKY_LOW = QColor("#a9cdef")       # hazy near the horizon
GROUND_FAR = QColor("#9fb98a")    # hazy near the horizon
GROUND_NEAR = QColor("#3f7a35")
HORIZON = QColor(255, 255, 255, 140)
GRADIENT_LENGTH = 0.6             # of the screen height, horizon to full colour


def draw(painter, camera, width, height):
    """Everything the camera sees, back to front."""
    draw_sky_ground(painter, camera, width, height)


def _gradient(start, direction, length, near, far):
    g = QLinearGradient(start, start + direction * length)
    g.setColorAt(0.0, near)
    g.setColorAt(1.0, far)
    return g


def draw_sky_ground(painter, camera, width, height):
    """Sky over the whole screen, then the ground polygon over it.

    Both colours change along the normal of the horizon, so the gradients turn
    with the horizon when the vehicle rolls.
    """
    a, b, c = camera.horizon()
    norm = hypot(a, b)
    if norm < 1e-9:
        # Looking straight up or down: the horizon is at infinity.
        painter.fillRect(0, 0, width, height, SKY_HIGH if c > 0 else GROUND_NEAR)
        return

    # Unit normal towards the sky, and the point of the horizon nearest to the
    # screen centre, where both gradients start.
    up = QPointF(a / norm, b / norm)
    centre = QPointF(width / 2, height / 2)
    on_line = centre - up * ((a * centre.x() + b * centre.y() + c) / norm)
    length = GRADIENT_LENGTH * height

    painter.fillRect(0, 0, width, height,
                     _gradient(on_line, up, length, SKY_LOW, SKY_HIGH))
    ground = camera.ground_polygon(width, height)
    if ground:
        painter.setPen(Qt.NoPen)
        painter.setBrush(_gradient(on_line, -up, length, GROUND_FAR, GROUND_NEAR))
        painter.drawPolygon(QPolygonF([QPointF(x, y) for x, y in ground]))

    # A thin line along the horizon; QPainter clips it to the screen.
    along = QPointF(-up.y(), up.x()) * (width + height)
    painter.setPen(QPen(HORIZON, 1.5))
    painter.drawLine(on_line - along, on_line + along)
