"""The first-person scene (R6, R11): sky, ground, horizon, grid and trees.

Draws with QPainter what a Camera from hmc.camera sees. The horizon comes from
the camera, so it is exact for any attitude, upside down included.

The world has no edges (R11): the grid and the trees are made around the
current position every frame. Trees come from a hash of their cell, so the
same place always has the same trees, without storing any of them.
"""

from math import ceil, hypot

from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QBrush, QColor, QLinearGradient, QPen, QPolygonF

SKY_HIGH = QColor("#2f6db5")
SKY_LOW = QColor("#a9cdef")       # hazy near the horizon
GROUND_FAR = QColor("#9fb98a")    # hazy near the horizon
GROUND_NEAR = QColor("#3f7a35")
HORIZON = QColor(255, 255, 255, 140)
GRADIENT_LENGTH = 0.6             # of the screen height, horizon to full colour

GRID = QColor(30, 70, 25)
GRID_ALPHA = 150                  # of 255, for the lines on multiples of 5 spacings
GRID_BASE = 10.0                  # m, the finest spacing
GRID_STEP = 5                     # each coarser grid is 5 times wider
GRID_LINES = 30                   # lines on each side of the vehicle
GRID_MAX_HEIGHT = 3.0             # altitude / spacing before the grid gets coarser
GRID_MINOR_FULL = GRID_MAX_HEIGHT / GRID_STEP   # see minor_alpha()

TREE_CELL = 40.0                  # m; at most one tree per cell
TREE_RADIUS = 200.0               # m; no trees drawn further away
TREE_CHANCE = 0.5
TRUNK = QColor("#5d4037")
CANOPY = QColor("#2e6b2a")


def draw(painter, camera, width, height):
    """Everything the camera sees, back to front."""
    frame = horizon_frame(camera, width, height)
    draw_sky_ground(painter, camera, frame, width, height)
    draw_grid(painter, camera, frame)
    draw_trees(painter, camera, width, height)


# --- sky and ground ---

def horizon_frame(camera, width, height):
    """(point, up): the point of the horizon nearest to the screen centre and
    the unit normal of the horizon towards the sky, as QPointF.

    None when the camera looks straight up or down: the horizon is then at
    infinity.
    """
    a, b, c = camera.horizon()
    norm = hypot(a, b)
    if norm < 1e-9:
        return None
    up = QPointF(a / norm, b / norm)
    centre = QPointF(width / 2, height / 2)
    point = centre - up * ((a * centre.x() + b * centre.y() + c) / norm)
    return point, up


def _gradient(start, direction, length, near, far):
    g = QLinearGradient(start, start + direction * length)
    g.setColorAt(0.0, near)
    g.setColorAt(1.0, far)
    return g


def draw_sky_ground(painter, camera, frame, width, height):
    """Sky over the whole screen, then the ground polygon over it.

    Both colours change along the normal of the horizon, so the gradients turn
    with the horizon when the vehicle rolls.
    """
    if frame is None:
        looks_up = camera.forward[2] > 0
        painter.fillRect(0, 0, width, height, SKY_HIGH if looks_up else GROUND_NEAR)
        return
    point, up = frame
    length = GRADIENT_LENGTH * height

    painter.fillRect(0, 0, width, height,
                     _gradient(point, up, length, SKY_LOW, SKY_HIGH))
    ground = camera.ground_polygon(width, height)
    if ground:
        painter.setPen(Qt.NoPen)
        painter.setBrush(_gradient(point, -up, length, GROUND_FAR, GROUND_NEAR))
        painter.drawPolygon(QPolygonF([QPointF(x, y) for x, y in ground]))

    # A thin line along the horizon; QPainter clips it to the screen.
    along = QPointF(-up.y(), up.x()) * (width + height)
    painter.setPen(QPen(HORIZON, 1.5))
    painter.drawLine(point - along, point + along)


# --- grid ---

def grid_spacing(z):
    """Smallest spacing, GRID_BASE times a power of GRID_STEP, that keeps
    z / spacing <= GRID_MAX_HEIGHT. Higher up the lines would crowd together.
    """
    spacing = GRID_BASE
    while z > GRID_MAX_HEIGHT * spacing:
        spacing *= GRID_STEP
    return spacing


def minor_alpha(z, spacing):
    """Strength 0..1 of the lines that are not on multiples of 5 spacings.

    They fade out while climbing towards the next coarser grid. At the switch
    (z = GRID_MAX_HEIGHT spacing) the old minor lines have gone and the old
    major lines become the new minor lines at full strength, so nothing jumps.
    """
    r = z / spacing
    if r <= GRID_MINOR_FULL:
        return 1.0
    return max(0.0, (GRID_MAX_HEIGHT - r) / (GRID_MAX_HEIGHT - GRID_MINOR_FULL))


def grid_lines(x, y, spacing):
    """Ground lines (start, end, major) around the point (x, y).

    2 GRID_LINES + 1 lines in each direction, centred on the grid line nearest
    to the vehicle, so the grid goes with it and never ends. Lines on multiples
    of GRID_STEP spacings are major.
    """
    reach = GRID_LINES * spacing
    ix, iy = round(x / spacing), round(y / spacing)
    lines = []
    for k in range(-GRID_LINES, GRID_LINES + 1):
        gx = (ix + k) * spacing
        lines.append(((gx, y - reach, 0.0), (gx, y + reach, 0.0),
                      (ix + k) % GRID_STEP == 0))
        gy = (iy + k) * spacing
        lines.append(((x - reach, gy, 0.0), (x + reach, gy, 0.0),
                      (iy + k) % GRID_STEP == 0))
    return lines


def _fading_pen(camera, frame, z, reach, alpha):
    """Pen that fades out towards the horizon, so the grid has no visible edge.

    A ground point at distance D appears about focal z / D below the horizon,
    so the far third of the grid is a band just under the horizon.
    """
    color = QColor(GRID)
    color.setAlpha(round(alpha))
    if frame is None or z <= 0:
        return QPen(color, 1.2)
    point, up = frame
    far = camera.focal * z / reach
    near = 3 * far
    gradient = QLinearGradient(point - up * far, point - up * near)
    clear = QColor(color)
    clear.setAlpha(0)
    gradient.setColorAt(0.0, clear)
    gradient.setColorAt(1.0, color)
    return QPen(QBrush(gradient), 1.2)


def draw_grid(painter, camera, frame):
    x, y, z = camera.pos
    spacing = grid_spacing(z)
    reach = GRID_LINES * spacing
    major_pen = _fading_pen(camera, frame, z, reach, GRID_ALPHA)
    fade = minor_alpha(z, spacing)
    minor_pen = _fading_pen(camera, frame, z, reach, GRID_ALPHA * fade)
    major, minor = [], []
    for a, b, is_major in grid_lines(x, y, spacing):
        if not (is_major or fade > 0):
            continue
        ends = camera.project_segment(a, b)
        if ends is not None:
            line = (QPointF(*ends[0]), QPointF(*ends[1]))
            (major if is_major else minor).append(line)
    for pen, lines in ((minor_pen, minor), (major_pen, major)):
        painter.setPen(pen)
        for p, q in lines:
            painter.drawLine(p, q)


# --- trees ---

def cell_random(ix, iy, k):
    """A fixed pseudo-random number in [0, 1) for cell (ix, iy), draw k.

    An integer hash: the same cell gives the same numbers in every frame and
    every run, so the trees stay where they are without being stored.
    """
    h = (ix * 374761393 + iy * 668265263 + k * 1274126177) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1103515245) & 0xFFFFFFFF
    h ^= h >> 16
    return h / 4294967296.0


def trees_near(x, y):
    """Trees (x, y, height, crown radius) within TREE_RADIUS of (x, y)."""
    n = ceil(TREE_RADIUS / TREE_CELL)
    cx, cy = int(x // TREE_CELL), int(y // TREE_CELL)
    trees = []
    for ix in range(cx - n, cx + n + 1):
        for iy in range(cy - n, cy + n + 1):
            if cell_random(ix, iy, 0) >= TREE_CHANCE:
                continue
            tx = (ix + cell_random(ix, iy, 1)) * TREE_CELL
            ty = (iy + cell_random(ix, iy, 2)) * TREE_CELL
            if hypot(tx - x, ty - y) > TREE_RADIUS:
                continue
            height = 4.0 + 6.0 * cell_random(ix, iy, 3)
            trees.append((tx, ty, height, 0.25 * height))
    return trees


def draw_trees(painter, camera, width, height):
    """Trunks and crowns, far ones first, fading out with distance."""
    x, y, _ = camera.pos
    visible = []
    for tx, ty, h, r in trees_near(x, y):
        crown = (tx, ty, 0.75 * h)
        c = camera.to_camera(crown)
        if c[2] < 1.0:
            continue
        sx, sy = camera.project(crown)
        size = camera.focal * r / c[2]
        margin = size + camera.focal * h / c[2]     # crown plus trunk, pixels
        if not (-margin < sx < width + margin and -margin < sy < height + margin):
            continue
        visible.append((c[2], tx, ty, h, sx, sy, size))
    visible.sort(reverse=True)

    painter.setPen(Qt.NoPen)
    for depth, tx, ty, h, sx, sy, size in visible:
        fade = min(1.0, 2.0 * (1.0 - hypot(tx - x, ty - y) / TREE_RADIUS))
        trunk = camera.project_segment((tx, ty, 0.0), (tx, ty, 0.6 * h))
        if trunk is not None:
            color = QColor(TRUNK)
            color.setAlphaF(fade)
            painter.setPen(QPen(color, max(1.0, camera.focal * 0.3 / depth)))
            painter.drawLine(QPointF(*trunk[0]), QPointF(*trunk[1]))
            painter.setPen(Qt.NoPen)
        color = QColor(CANOPY)
        color.setAlphaF(fade)
        painter.setBrush(color)
        painter.drawEllipse(QPointF(sx, sy), size, size)
