"""The first-person scene (R6, R11): sky, clouds, ground, horizon, grid, trees.

Draws with QPainter what a Camera from hmc.camera sees. The horizon comes from
the camera, so it is exact for any attitude, upside down included.

The world has no edges (R11): the grid is made around the current position
every frame, and trees and clouds are made cell by cell as the vehicle comes
near.
"""

import random
from math import ceil, hypot

from PySide6.QtCore import QPointF, Qt
from PySide6.QtGui import QBrush, QColor, QLinearGradient, QPen, QPolygonF

SKY_HIGH = QColor("#2f6db5")
SKY_LOW = QColor("#a9cdef")       # hazy near the horizon
GROUND_FAR = QColor("#9fb98a")    # hazy near the horizon
GROUND_NEAR = QColor("#3f7a35")
HORIZON = QColor(255, 255, 255, 140)
GRADIENT_LENGTH = 0.6             # of the screen height, horizon to full colour

GRID = QColor(30, 70, 25, 150)
GRID_BASE = 10.0                  # m, the finest spacing
GRID_STEP = 5                     # each coarser grid is 5 times wider
GRID_LINES = 30                   # lines on each side of the vehicle
GRID_MAX_HEIGHT = 3.0             # altitude / spacing before the grid gets coarser

TREE_CELL = 40.0                  # m; at most one tree per cell
TREE_RADIUS = 200.0               # m; no trees drawn further away
TREE_CHANCE = 0.5
TRUNK = QColor("#5d4037")
CANOPY = QColor("#2e6b2a")

CLOUD_CELL = 300.0                # m; at most one cloud per cell
CLOUD_RADIUS = 1500.0             # m; no clouds drawn further away
CLOUD_CHANCE = 0.4
CLOUD = QColor(255, 255, 255, 210)

_trees = {}                       # (ix, iy) -> (x, y, height) or None, see trees_near()
_clouds = {}                      # (ix, iy) -> list of puffs or None, see clouds_near()


def draw(painter, camera, width, height):
    """Everything the camera sees, back to front."""
    frame = horizon_frame(camera, width, height)
    draw_sky_ground(painter, camera, frame, width, height)
    draw_clouds(painter, camera)
    draw_grid(painter, camera, frame)
    draw_trees(painter, camera)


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
    """10 m, made 5 times wider until altitude / spacing <= 3.

    Higher up, a fine grid would crowd into a grey smudge.
    """
    spacing = GRID_BASE
    while z > GRID_MAX_HEIGHT * spacing:
        spacing *= GRID_STEP
    return spacing


def grid_lines(x, y, spacing):
    """Ground lines (start, end) around the point (x, y).

    GRID_LINES lines on each side of the grid line nearest to the vehicle, in
    both directions. The lines stay at fixed places in the world, so they slide
    past as the vehicle flies, and the grid goes with it, so it never ends.
    """
    reach = GRID_LINES * spacing
    ix, iy = round(x / spacing), round(y / spacing)
    lines = []
    for k in range(-GRID_LINES, GRID_LINES + 1):
        gx = (ix + k) * spacing
        lines.append(((gx, y - reach, 0.0), (gx, y + reach, 0.0)))
        gy = (iy + k) * spacing
        lines.append(((x - reach, gy, 0.0), (x + reach, gy, 0.0)))
    return lines


def draw_grid(painter, camera, frame):
    x, y, z = camera.pos
    spacing = grid_spacing(z)

    # The grid ends GRID_LINES spacings away. So that this edge is not seen,
    # the pen fades out towards the horizon: a ground point at distance D
    # appears about focal z / D pixels below the horizon, so the end of the
    # grid is `far` pixels below it, and lines are full strength from 3 far.
    pen = QPen(GRID, 1.2)
    if frame is not None and z > 0:
        point, up = frame
        far = camera.focal * z / (GRID_LINES * spacing)
        fade = QLinearGradient(point - up * far, point - up * 3 * far)
        fade.setColorAt(0.0, QColor(GRID.red(), GRID.green(), GRID.blue(), 0))
        fade.setColorAt(1.0, GRID)
        pen = QPen(QBrush(fade), 1.2)
    painter.setPen(pen)

    for a, b in grid_lines(x, y, spacing):
        ends = camera.project_segment(a, b)
        if ends is not None:
            painter.drawLine(QPointF(*ends[0]), QPointF(*ends[1]))


# --- trees ---

def trees_near(x, y):
    """Trees (x, y, height) within TREE_RADIUS of (x, y).

    The ground is cut into TREE_CELL squares with at most one tree each. A
    cell's tree is made from a random generator seeded with the cell's number,
    so the same cell always gets the same tree; it is made once, when the cell
    first comes near, and kept in _trees.
    """
    n = ceil(TREE_RADIUS / TREE_CELL)
    cx, cy = int(x // TREE_CELL), int(y // TREE_CELL)
    trees = []
    for ix in range(cx - n, cx + n + 1):
        for iy in range(cy - n, cy + n + 1):
            if (ix, iy) not in _trees:
                rng = random.Random(f"tree {ix} {iy}")
                tree = None
                if rng.random() < TREE_CHANCE:
                    tree = ((ix + rng.random()) * TREE_CELL,
                            (iy + rng.random()) * TREE_CELL,
                            4.0 + 6.0 * rng.random())
                _trees[(ix, iy)] = tree
            tree = _trees[(ix, iy)]
            if tree is not None and hypot(tree[0] - x, tree[1] - y) <= TREE_RADIUS:
                trees.append(tree)
    return trees


def draw_trees(painter, camera):
    """A trunk and a round crown per tree, far ones first so near ones cover them."""
    x, y, _ = camera.pos
    visible = []
    for tx, ty, h in trees_near(x, y):
        depth = camera.to_camera((tx, ty, 0.75 * h))[2]
        if depth > 1.0:
            visible.append((depth, tx, ty, h))
    visible.sort(reverse=True)

    for depth, tx, ty, h in visible:
        # Trees fade out between half and all of TREE_RADIUS, so none pops up.
        fade = min(1.0, 2.0 * (1.0 - hypot(tx - x, ty - y) / TREE_RADIUS))
        trunk, crown = QColor(TRUNK), QColor(CANOPY)
        trunk.setAlphaF(fade)
        crown.setAlphaF(fade)

        ends = camera.project_segment((tx, ty, 0.0), (tx, ty, 0.6 * h))
        if ends is not None:
            painter.setPen(QPen(trunk, max(1.0, camera.focal * 0.3 / depth)))
            painter.drawLine(QPointF(*ends[0]), QPointF(*ends[1]))
        painter.setPen(Qt.NoPen)
        painter.setBrush(crown)
        size = camera.focal * 0.25 * h / depth
        painter.drawEllipse(QPointF(*camera.project((tx, ty, 0.75 * h))), size, size)


# --- clouds ---

def clouds_near(x, y):
    """Cloud puffs (x, y, z, radius) of the clouds within CLOUD_RADIUS of (x, y).

    Made like the trees: the sky is cut into CLOUD_CELL squares with at most one
    cloud each, made once from a generator seeded with the cell's number. A
    cloud is 4 round puffs around a centre 80 to 160 m high.
    """
    n = ceil(CLOUD_RADIUS / CLOUD_CELL)
    cx, cy = int(x // CLOUD_CELL), int(y // CLOUD_CELL)
    puffs = []
    for ix in range(cx - n, cx + n + 1):
        for iy in range(cy - n, cy + n + 1):
            if (ix, iy) not in _clouds:
                rng = random.Random(f"cloud {ix} {iy}")
                cloud = None
                if rng.random() < CLOUD_CHANCE:
                    centre = ((ix + rng.random()) * CLOUD_CELL,
                              (iy + rng.random()) * CLOUD_CELL,
                              80.0 + 80.0 * rng.random())
                    cloud = [(centre[0] + rng.uniform(-40, 40),
                              centre[1] + rng.uniform(-40, 40),
                              centre[2] + rng.uniform(-5, 5),
                              rng.uniform(20, 35)) for _ in range(4)]
                _clouds[(ix, iy)] = cloud
            cloud = _clouds[(ix, iy)]
            if cloud is not None and hypot(cloud[0][0] - x, cloud[0][1] - y) <= CLOUD_RADIUS:
                puffs.extend(cloud)
    return puffs


def draw_clouds(painter, camera):
    """Each puff is a white circle that shrinks with distance; far clouds fade."""
    x, y, _ = camera.pos
    painter.setPen(Qt.NoPen)
    for px, py, pz, r in clouds_near(x, y):
        depth = camera.to_camera((px, py, pz))[2]
        if depth < 1.0:
            continue
        color = QColor(CLOUD)
        fade = 2.0 * (1.0 - hypot(px - x, py - y) / CLOUD_RADIUS)
        color.setAlphaF(CLOUD.alphaF() * max(0.0, min(1.0, fade)))
        painter.setBrush(color)
        size = camera.focal * r / depth
        painter.drawEllipse(QPointF(*camera.project((px, py, pz))), size, size)
