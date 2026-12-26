"""The vehicle image (R7): the hexacopter in its current state, seen from outside.

A small panel in the top right corner of the flight view. A camera fixed in
the world looks at the vehicle, so roll, pitch and yaw all show. Sizes are in
arm lengths, so the drawing always fits the panel.

    red arm       rotor 1, the front
    disc colour   rotor speed: red faster, blue slower than the average of six
    yellow line   thrust; its length is 1 arm when thrust = weight
"""

from math import cos, degrees, radians, sin

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPen, QPolygonF

from .camera import apply, orbit_camera, rotation

# Rotor i + 1 sits at 60 i deg from body x, counter-clockwise seen from above:
# rotor 1 in front, rotors 2 and 3 on the left (+y), rotor 4 at the back.
# This is the layout behind the torque signs of (31) in hmc/model.py.
ARM_ANGLES = [radians(60 * i) for i in range(6)]
DISC_RADIUS = 0.38                # arm lengths
SPEED_SCALE = 0.005               # 0.5 % faster than the average is fully red

PANEL = QColor(10, 20, 30, 170)
ARM = QColor("#37474f")
FRONT = QColor("#e53935")
DISC = QColor("#b0bec5")
FASTER = QColor("#ff5722")
SLOWER = QColor("#2196f3")
THRUST = QColor("#ffd600")
CRASH = QColor("#ff1744")


def draw(painter, state, view_width):
    """Draw the vehicle panel in the top right corner of the view."""
    # The panel. After translate(), (0, 0) is its top left corner.
    w = max(200.0, min(300.0, 0.3 * view_width))
    h = 0.9 * w
    painter.save()
    painter.translate(view_width - w - 10, 10)
    painter.setClipRect(QRectF(0, 0, w, h))
    painter.setPen(Qt.NoPen)
    painter.setBrush(PANEL)
    painter.drawRoundedRect(QRectF(0, 0, w, h), 6, 6)

    # A camera behind the vehicle on the left, looking 22 deg down at it.
    # The bottom 34 pixels are left for the text.
    camera = orbit_camera((0.0, 0.0, 0.0), w, h - 34, azimuth=radians(35),
                          elevation=radians(22), distance=5.0, fov=radians(42))
    r = rotation(*state.angles)
    crashed = state.status == "crashed"
    centre = camera.project((0.0, 0.0, 0.0))

    # Arms: from the centre to each arm tip, turned with the vehicle by r.
    tips = [apply(r, (cos(a), sin(a), 0.0)) for a in ARM_ANGLES]
    for i, tip in enumerate(tips):
        color = CRASH if crashed else FRONT if i == 0 else ARM
        painter.setPen(QPen(color, 4))
        painter.drawLine(QPointF(*centre), QPointF(*camera.project(tip)))

    # Rotor discs: 20 points on a circle around each arm tip, in the body
    # plane, so a disc looks like a tilted ellipse when the vehicle tilts.
    # The farthest disc is drawn first, so nearer discs cover it.
    average = sum(state.rotors) / 6
    by_depth = sorted(range(6), key=lambda i: camera.to_camera(tips[i])[2],
                      reverse=True)
    painter.setPen(QPen(QColor(0, 0, 0, 120), 1))
    for i in by_depth:
        a = ARM_ANGLES[i]
        points = []
        for k in range(20):
            t = radians(18 * k)
            body = (cos(a) + DISC_RADIUS * cos(t), sin(a) + DISC_RADIUS * sin(t), 0.0)
            points.append(QPointF(*camera.project(apply(r, body))))
        disc = QPolygonF(points)

        # Grey disc, then red or blue painted over it: the more the speed
        # differs from the average, the less transparent the colour.
        painter.setBrush(CRASH if crashed else DISC)
        painter.drawPolygon(disc)
        if not crashed and average > 0:
            change = (state.rotors[i] / average - 1) / SPEED_SCALE
            color = QColor(FASTER if change > 0 else SLOWER)
            color.setAlphaF(min(1.0, abs(change)))
            painter.setBrush(color)
            painter.drawPolygon(disc)

    # Hub.
    painter.setBrush(CRASH if crashed else ARM)
    painter.drawEllipse(QPointF(*centre), 7, 7)

    # Thrust: a line along body z, as long as thrust / weight in arm lengths.
    p = state.params
    thrust = p.k * sum(w * w for w in state.rotors)
    top = camera.project(apply(r, (0.0, 0.0, thrust / (p.m * p.g))))
    painter.setPen(QPen(THRUST, 3))
    painter.drawLine(QPointF(*centre), QPointF(*top))
    painter.drawText(QPointF(top[0] + 5, top[1]), "T")

    # Text: title at the top, attitude and thrust at the bottom.
    font = QFont()
    font.setPointSize(9)
    painter.setFont(font)
    painter.setPen(CRASH if crashed else Qt.white)
    painter.drawText(QRectF(0, 4, w, 16), Qt.AlignCenter,
                     "CRASHED" if crashed else "Vehicle")
    roll, pitch, yaw = (degrees(x) for x in state.angles)
    painter.setPen(Qt.white)
    painter.drawText(QRectF(0, h - 34, w, 32), Qt.AlignCenter,
                     f"roll {roll:.1f}°   pitch {pitch:.1f}°   yaw {yaw:.1f}°\n"
                     f"thrust {thrust:.1f} N")
    painter.restore()
