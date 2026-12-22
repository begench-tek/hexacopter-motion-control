import math
from dataclasses import replace

import pytest

from hmc.integrators import STEPS, euler_step, rk4_step
from hmc.model import allocate, forces_torques, make_derivative
from hmc.shared import Config, Params, validate

P = Params()
HOVER = P.m * P.g
REST = (0.0, 0.0, 10.0) + (0.0,) * 9


def fly(step, w2, s, h, seconds):
    f = make_derivative(w2, P)
    for _ in range(round(seconds / h)):
        s = step(f, s, h)
    return s


def test_hover_speed_matches_hand_calculation():
    w = math.sqrt(allocate(HOVER, (0, 0, 0), P)[0])
    assert w == pytest.approx(1163.65, abs=0.01)


@pytest.mark.parametrize("step", STEPS.values())
def test_hover_stays_in_place(step):
    s = fly(step, allocate(HOVER, (0, 0, 0), P), REST, 0.005, 10)
    assert s == pytest.approx(REST, abs=1e-9)


def test_free_fall():
    s = fly(rk4_step, (0.0,) * 6, REST, 0.005, 1)
    assert s[2] == pytest.approx(10 - 9.81 / 2)
    assert s[5] == pytest.approx(-9.81)


def test_allocation_is_the_inverse_of_31():
    asked = (24.0, 0.10, 0.05, 0.02)
    assert forces_torques(allocate(asked[0], asked[1:], P), P) == pytest.approx(asked)


def test_rotor_speeds_are_never_negative():
    assert min(allocate(1.0, (5.0, 5.0, 5.0), P)) == 0.0


@pytest.mark.parametrize("axis, inertia", [(0, P.Ixx), (1, P.Iyy), (2, P.Izz)])
def test_single_axis_torque_gives_constant_acceleration(axis, inertia):
    tau = [0.0, 0.0, 0.0]
    tau[axis] = 0.001
    s = fly(rk4_step, allocate(HOVER, tau, P), REST, 0.005, 1)
    assert s[9 + axis] == pytest.approx(0.001 / inertia, rel=1e-6)
    assert s[6 + axis] == pytest.approx(0.001 / inertia / 2, rel=1e-6)


@pytest.mark.parametrize("angle, index, sign", [(6, 4, -1), (7, 3, +1)])
def test_tilt_moves_the_right_way(angle, index, sign):
    """Positive roll accelerates towards -y, positive pitch towards +x."""
    s = list(REST)
    s[angle] = 0.1
    s = fly(rk4_step, allocate(HOVER, (0, 0, 0), P), tuple(s), 0.005, 1)
    assert s[index] == pytest.approx(sign * 9.81 * math.sin(0.1), rel=1e-6)


def test_energy_and_momentum_without_torque():
    """No outside torque: rotational energy and |angular momentum| are constant."""
    s = REST[:9] + (0.8, 0.6, 0.5)
    inertia = (P.Ixx, P.Iyy, P.Izz)

    def invariants(s):
        w = s[9:]
        return (sum(i * x * x for i, x in zip(inertia, w)) / 2,
                math.sqrt(sum((i * x) ** 2 for i, x in zip(inertia, w))))

    end = fly(rk4_step, (0.0,) * 6, s, 0.005, 1)
    assert end[9:] != pytest.approx(s[9:], rel=1e-3)
    assert invariants(end) == pytest.approx(invariants(s), rel=1e-9)


@pytest.mark.parametrize("step, order", [(euler_step, 1), (rk4_step, 4)])
def test_error_order(step, order):
    """Halving the step must divide the error by 2^order."""
    s0 = REST[:9] + (0.8, 0.6, 0.5)
    w2 = allocate(HOVER, (0, 0, 0), P)
    exact = fly(rk4_step, w2, s0, 0.0005, 2)
    e1, e2 = (math.dist(fly(step, w2, s0, h, 2)[:3], exact[:3]) for h in (0.05, 0.025))
    assert math.log2(e1 / e2) == pytest.approx(order, abs=0.2)


def test_default_config_is_valid():
    assert validate(Config()) == []


@pytest.mark.parametrize("change, word", [
    ({"params": replace(P, m=0.0)}, "m must"),
    ({"params": replace(P, l=float("nan"))}, "l must"),
    ({"pos0": (0.0, 0.0, 0.0)}, "altitude"),
    ({"vel0": (float("inf"), 0.0, 0.0)}, "velocity"),
    ({"method": "heun"}, "Method"),
    ({"dt_model": 0.0}, "Modelling step"),
    ({"dt_model": 0.015}, "whole multiple"),
    ({"dt_model": 0.04}, "whole multiple"),
])
def test_bad_config_is_reported(change, word):
    errors = validate(replace(Config(), **change))
    assert len(errors) == 1 and word in errors[0]
