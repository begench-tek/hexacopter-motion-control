import math

import pytest

from hmc.camera import (
    NEAR, Camera, apply, fpv_camera, orbit_camera, rotation,
)
from hmc.model import allocate, make_derivative
from hmc.shared import Params

P = Params()
W, H = 800, 600
POS = (3.0, -2.0, 10.0)
LEVEL = (0.0, 0.0, 0.0)
FOCAL = W / 2   # 90 deg field of view


def area(polygon):
    """Shoelace formula."""
    n = len(polygon)
    return abs(sum(polygon[i][0] * polygon[(i + 1) % n][1]
                   - polygon[(i + 1) % n][0] * polygon[i][1]
                   for i in range(n))) / 2


def horizon_y(camera, sx):
    """Screen y of the horizon at screen x."""
    a, b, c = camera.horizon()
    return -(a * sx + c) / b


def ahead(distance, angles=LEVEL):
    """A point straight ahead of the vehicle along its body x axis."""
    x = apply(rotation(*angles), (1.0, 0.0, 0.0))
    return tuple(p + distance * d for p, d in zip(POS, x))


@pytest.mark.parametrize("angles", [(0.3, -0.2, 1.0), (-1.2, 0.7, -4.0)])
def test_rotation_is_orthonormal(angles):
    r = rotation(*angles)
    for i in range(3):
        for j in range(3):
            dot = sum(r[k][i] * r[k][j] for k in range(3))
            assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-12)


@pytest.mark.parametrize("angles", [(0.3, -0.2, 1.0), (-0.5, 0.4, 2.5)])
def test_rotation_matches_the_thrust_direction_of_the_model(angles):
    """Third column of R = direction of the acceleration in (39)-(41)."""
    w2 = allocate(P.m * P.g, (0, 0, 0), P)
    s = POS + (0.0, 0.0, 0.0) + angles + (0.0, 0.0, 0.0)
    d = make_derivative(w2, P)(s)
    acc = P.k * sum(w2) / P.m
    thrust_dir = (d[3] / acc, d[4] / acc, (d[5] + P.g) / acc)
    assert apply(rotation(*angles), (0, 0, 1)) == pytest.approx(thrust_dir)


def test_point_ahead_is_in_the_centre():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    assert camera.project(ahead(10)) == pytest.approx((W / 2, H / 2))


def test_point_behind_is_not_drawn():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    assert camera.project(ahead(-10)) is None


def test_left_is_left_and_up_is_up():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    left = camera.project((POS[0] + 10, POS[1] + 1, POS[2]))      # body +y
    above = camera.project((POS[0] + 10, POS[1], POS[2] + 1))
    assert left[0] < W / 2 and left[1] == pytest.approx(H / 2)
    assert above[1] < H / 2 and above[0] == pytest.approx(W / 2)


def test_yaw_90_deg_looks_along_y():
    camera = fpv_camera(POS, (0.0, 0.0, math.pi / 2), W, H, tilt=0.0)
    p = (POS[0], POS[1] + 10, POS[2])
    assert camera.project(p) == pytest.approx((W / 2, H / 2))


def test_level_horizon_goes_through_the_centre():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    assert horizon_y(camera, 0) == pytest.approx(H / 2)
    assert horizon_y(camera, W) == pytest.approx(H / 2)


@pytest.mark.parametrize("theta", [0.1, 0.4, -0.3])
def test_nose_down_moves_the_horizon_up(theta):
    """Positive pitch is nose down, so the horizon rises by focal tan(theta)."""
    camera = fpv_camera(POS, (0.0, theta, 0.0), W, H, tilt=0.0)
    assert horizon_y(camera, W / 2) == pytest.approx(H / 2 - FOCAL * math.tan(theta))


def test_tilt_puts_the_level_horizon_below_the_centre():
    tilt = math.radians(15)
    camera = fpv_camera(POS, LEVEL, W, H, tilt=tilt)
    assert horizon_y(camera, W / 2) == pytest.approx(H / 2 + FOCAL * math.tan(tilt))


def test_tilt_and_pitch_cancel():
    """Nose down by the tilt angle: the camera looks level again."""
    tilt = math.radians(15)
    camera = fpv_camera(POS, (0.0, tilt, 0.0), W, H, tilt=tilt)
    assert horizon_y(camera, W / 2) == pytest.approx(H / 2)


@pytest.mark.parametrize("phi", [0.2, -0.5])
def test_roll_turns_the_horizon_the_other_way(phi):
    """Positive roll, right side down: on the screen the horizon's right end rises.

    Screen y points down, so the slope dy/dx of the horizon is -tan(phi).
    """
    camera = fpv_camera(POS, (phi, 0.0, 0.0), W, H, tilt=0.0)
    slope = (horizon_y(camera, W) - horizon_y(camera, 0)) / W
    assert slope == pytest.approx(-math.tan(phi))
    assert horizon_y(camera, W / 2) == pytest.approx(H / 2)


def test_level_ground_is_the_lower_half():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    polygon = camera.ground_polygon(W, H)
    assert area(polygon) == pytest.approx(W * H / 2)
    assert min(y for _, y in polygon) == pytest.approx(H / 2)


def test_steep_nose_down_shows_only_ground():
    camera = fpv_camera(POS, (0.0, math.radians(80), 0.0), W, H, tilt=0.0)
    assert area(camera.ground_polygon(W, H)) == pytest.approx(W * H)


def test_steep_nose_up_shows_no_ground():
    camera = fpv_camera(POS, (0.0, math.radians(-80), 0.0), W, H, tilt=0.0)
    assert camera.ground_polygon(W, H) == []


def test_rolled_ground_area_is_still_half():
    """Rolled about the view axis, the horizon still passes through the centre."""
    camera = fpv_camera(POS, (0.3, 0.0, 1.0), W, H, tilt=0.0)
    assert area(camera.ground_polygon(W, H)) == pytest.approx(W * H / 2)


def test_ground_points_project_below_the_horizon():
    camera = fpv_camera(POS, (0.2, 0.1, 0.5), W, H)
    a, b, c = camera.horizon()
    for x, y in [(20, 5), (40, -30), (15, 25)]:
        sx, sy = camera.project((POS[0] + x, POS[1] + y, 0.0))
        assert a * sx + b * sy + c < 0


def test_segment_behind_is_cut_not_flipped():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    a = (POS[0] + 10, POS[1] + 1, POS[2])       # ahead, 1 m to the left
    b = (POS[0] - 10, POS[1] + 1, POS[2])       # behind
    (ax, ay), (bx, by) = camera.project_segment(a, b)
    assert (ax, ay) == pytest.approx(camera.project(a))
    # The cut end is at depth NEAR, still 1 m to the left: far to the left.
    assert bx == pytest.approx(W / 2 - FOCAL * 1 / NEAR)
    assert by == pytest.approx(H / 2)


def test_segment_wholly_behind_is_none():
    camera = fpv_camera(POS, LEVEL, W, H, tilt=0.0)
    assert camera.project_segment(ahead(-5), ahead(-10)) is None


def test_segment_in_front_is_unchanged():
    camera = fpv_camera(POS, (0.1, 0.2, 0.3), W, H)
    a, b = ahead(5, (0.1, 0.2, 0.3)), ahead(50, (0.1, 0.2, 0.3))
    assert camera.project_segment(a, b) == (camera.project(a), camera.project(b))


def test_orbit_camera_looks_at_its_target_from_above():
    target = (5.0, 5.0, 2.0)
    camera = orbit_camera(target, 200, 200, azimuth=math.radians(45),
                          elevation=math.radians(30), distance=3.0,
                          fov=math.radians(40))
    assert camera.project(target) == pytest.approx((100, 100))
    assert camera.pos[2] == pytest.approx(2.0 + 3.0 * math.sin(math.radians(30)))
    above = camera.project((5.0, 5.0, 2.5))
    assert above[1] < 100


def test_camera_axes_are_orthonormal():
    for camera in (fpv_camera(POS, (0.4, -0.3, 2.0), W, H),
                   orbit_camera(POS, W, H, 1.0, 0.5, 4.0, 1.0)):
        axes = (camera.right, camera.up, camera.forward)
        for i in range(3):
            for j in range(3):
                dot = sum(a * b for a, b in zip(axes[i], axes[j]))
                assert dot == pytest.approx(1.0 if i == j else 0.0, abs=1e-12)


def test_camera_constructor_keeps_values():
    camera = Camera((0, 0, 0), (0, -1, 0), (0, 0, 1), (1, 0, 0), 100, 50, 40)
    assert camera.project((10, 0, 0)) == (50, 40)
