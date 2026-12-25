"""Perspective camera for the flight view and the vehicle image.

Pure math, no Qt, so that it can be tested on its own. Vectors are tuples of
three floats in the inertial frame of the simulator: x, y horizontal, z up.

Screen coordinates are pixels with the origin in the top left corner and y
pointing down, as in Qt.
"""

from math import cos, radians, sin, tan

NEAR = 0.1                    # m; nearer points are not drawn
FPV_FOV = radians(90)         # horizontal field of view of the flight view
FPV_TILT = radians(15)        # camera tilted up, as on real FPV drones


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def rotation(phi, theta, psi):
    """Body to inertial frame, R = Rz(psi) Ry(theta) Rx(phi), as rows.

    The same rotation as the model: its third column is the thrust direction
    in (39)-(41).
    """
    sp, cp = sin(phi), cos(phi)
    st, ct = sin(theta), cos(theta)
    ss, cs = sin(psi), cos(psi)
    return (
        (cs * ct, cs * st * sp - ss * cp, cs * st * cp + ss * sp),
        (ss * ct, ss * st * sp + cs * cp, ss * st * cp - cs * sp),
        (-st, ct * sp, ct * cp),
    )


def apply(r, v):
    """Matrix r times vector v."""
    return (_dot(r[0], v), _dot(r[1], v), _dot(r[2], v))


class Camera:
    """A pinhole camera: a position, three unit axes and a focal length.

    right, up and forward are unit vectors in the inertial frame. A point at
    depth d along forward, r to the right and u up appears at
    (cx + focal r / d, cy - focal u / d).
    """

    def __init__(self, pos, right, up, forward, focal, cx, cy):
        self.pos = pos
        self.right, self.up, self.forward = right, up, forward
        self.focal, self.cx, self.cy = focal, cx, cy

    def to_camera(self, p):
        """Inertial point -> (right, up, depth) relative to the camera."""
        d = _sub(p, self.pos)
        return (_dot(d, self.right), _dot(d, self.up), _dot(d, self.forward))

    def _screen(self, c):
        r, u, d = c
        return (self.cx + self.focal * r / d, self.cy - self.focal * u / d)

    def project(self, p):
        """Screen position of a point, or None if it is behind the camera."""
        c = self.to_camera(p)
        if c[2] < NEAR:
            return None
        return self._screen(c)

    def project_segment(self, a, b):
        """Screen end points of a line, cut where it passes behind the camera.

        Without the cut, a point behind the camera would be projected through
        the centre to the wrong side of the screen. None if all of it is behind.
        """
        ca, cb = self.to_camera(a), self.to_camera(b)
        if ca[2] < NEAR and cb[2] < NEAR:
            return None
        if ca[2] < NEAR or cb[2] < NEAR:
            k = (NEAR - ca[2]) / (cb[2] - ca[2])
            cut = tuple(x + k * (y - x) for x, y in zip(ca, cb))
            if ca[2] < NEAR:
                ca = cut
            else:
                cb = cut
        return self._screen(ca), self._screen(cb)

    def horizon(self):
        """The horizon as (a, b, c): a sx + b sy + c = 0 on the screen.

        a sx + b sy + c is the height (world z) of the ray through the screen
        point, scaled by a positive factor: negative below the horizon, where the
        ray meets the ground. Works for any attitude.
        """
        a = self.right[2]
        b = -self.up[2]
        c = -a * self.cx - b * self.cy + self.forward[2] * self.focal
        return a, b, c

    def ground_polygon(self, width, height):
        """Corners of the part of a width x height screen that shows ground.

        The screen rectangle cut by the horizon: empty, the whole screen, or a
        polygon with 3 to 5 corners.
        """
        a, b, c = self.horizon()
        corners = [(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)]
        polygon = []
        for i, p in enumerate(corners):
            q = corners[(i + 1) % 4]
            gp = a * p[0] + b * p[1] + c
            gq = a * q[0] + b * q[1] + c
            if gp < 0:
                polygon.append(p)
            if (gp < 0) != (gq < 0):
                k = gp / (gp - gq)
                polygon.append((p[0] + k * (q[0] - p[0]), p[1] + k * (q[1] - p[1])))
        return polygon


def fpv_camera(pos, angles, width, height, fov=FPV_FOV, tilt=FPV_TILT):
    """The camera on the vehicle, looking forward and tilted up by tilt.

    pos and angles are State.pos and State.angles. Body axes: x forward,
    y left, z up, so the camera's right is body -y.
    """
    r = rotation(*angles)
    forward = apply(r, (cos(tilt), 0.0, sin(tilt)))
    up = apply(r, (-sin(tilt), 0.0, cos(tilt)))
    right = apply(r, (0.0, -1.0, 0.0))
    focal = width / 2 / tan(fov / 2)
    return Camera(tuple(pos), right, up, forward, focal, width / 2, height / 2)


def orbit_camera(target, width, height, azimuth, elevation, distance, fov):
    """A camera looking at target from distance, fixed in the world.

    azimuth is the horizontal direction the camera looks in, counted from +x
    towards +y; elevation is how far it looks down. Used for the vehicle image.
    """
    ca, sa = cos(azimuth), sin(azimuth)
    ce, se = cos(elevation), sin(elevation)
    forward = (ce * ca, ce * sa, -se)
    up = (se * ca, se * sa, ce)
    right = (sa, -ca, 0.0)
    pos = tuple(t - distance * f for t, f in zip(target, forward))
    focal = width / 2 / tan(fov / 2)
    return Camera(pos, right, up, forward, focal, width / 2, height / 2)
