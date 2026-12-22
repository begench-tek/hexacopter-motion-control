import math
from dataclasses import replace

import pytest

from hmc.pid import wrap
from hmc.shared import Command, Config, Params
from hmc.simulator import FlightCore

P = Params()
HOVER = P.m * P.g


def fly(core, command, seconds):
    """Apply a command for some time; return the lowest and highest altitude."""
    zs = []
    for _ in range(round(seconds / core.config.dt_control)):
        core.advance()
        core.apply(command)
        zs.append(core.s[2])
    return min(zs), max(zs)


def test_damping_stops_rotation_after_the_key_is_released():
    core = FlightCore(Config(pos0=(0, 0, 100)))
    fly(core, Command(HOVER, tau=(0.018, 0, 0)), 0.5)
    assert core.s[9] > 0.5
    fly(core, Command(HOVER), 3)
    assert abs(core.s[9]) < 1e-3


def test_without_damping_rotation_continues():
    core = FlightCore(Config(pos0=(0, 0, 100)))
    fly(core, Command(HOVER, tau=(0.001, 0, 0), damping=False), 0.5)
    rate = core.s[9]
    fly(core, Command(HOVER, damping=False), 1)
    assert core.s[9] == pytest.approx(rate, rel=0.1) and rate > 0.05


@pytest.mark.parametrize("dt_control", [0.005, 0.02, 0.05])
@pytest.mark.parametrize("method", ["euler", "rk4"])
def test_pid_reaches_setpoint(dt_control, method):
    core = FlightCore(Config(dt_control=dt_control, method=method))
    fly(core, Command(HOVER, auto=True, setpoint=(15, 0.1, -0.1, 0.3)), 30)
    assert core.s[2] == pytest.approx(15, abs=0.05)
    assert core.s[6:9] == pytest.approx((0.1, -0.1, 0.3), abs=0.005)


def test_long_descent_does_not_hit_the_ground():
    core = FlightCore(Config(pos0=(0, 0, 200)))
    lowest, _ = fly(core, Command(HOVER, auto=True, setpoint=(5, 0, 0, 0)), 60)
    assert not core.crash and lowest > 4
    assert core.s[2] == pytest.approx(5, abs=0.05)


def test_integral_term_corrects_a_wrong_mass(monkeypatch):
    """The controller believes the vehicle is 10% lighter than it is."""
    wrong = replace(P, m=0.9 * P.m)
    command = Command(HOVER, auto=True, setpoint=(10, 0, 0, 0))

    pid = FlightCore(Config(), controller_params=wrong)
    fly(pid, command, 60)
    assert pid.s[2] == pytest.approx(10, abs=0.01)

    monkeypatch.setattr("hmc.pid.KI_Z", 0.0)
    pd = FlightCore(Config(), controller_params=wrong)
    fly(pd, command, 60)
    assert pd.s[2] < 9.8


def test_heavier_vehicle_sinks_in_manual_mode():
    core = FlightCore(Config())
    core.params = replace(P, m=3.0)
    fly(core, Command(HOVER), 1)
    assert core.s[5] == pytest.approx(HOVER / 3.0 - P.g, rel=0.01)
    assert core.s[2] == pytest.approx(10 - 0.87, abs=0.01)


def test_auto_recovers_from_a_load_attached_in_flight():
    core = FlightCore(Config())
    command = Command(HOVER, auto=True, setpoint=(10, 0, 0, 0))
    fly(core, command, 2)
    core.params = replace(P, m=3.0)
    lowest, _ = fly(core, command, 60)
    assert 9 < lowest < 9.7
    assert core.s[2] == pytest.approx(10, abs=0.02)


def test_auto_recovers_from_a_bank():
    core = FlightCore(Config(pos0=(0, 0, 50)))
    core.s = core.s[:6] + (math.radians(60), math.radians(-40), 2.0, 1.0, -1.0, 1.0)
    fly(core, Command(HOVER, auto=True, setpoint=(50, 0, 0, 0)), 30)
    assert not core.crash
    assert core.s[6:9] == pytest.approx((0, 0, 0), abs=0.01)


def test_wrap_takes_the_short_way():
    assert wrap(math.radians(350)) == pytest.approx(math.radians(-10))


def test_ground_ends_the_flight():
    core = FlightCore(Config())
    fly(core, Command(0.0), 5)
    assert "ground" in core.crash
    assert core.snapshot("running").status == "crashed"


def test_steep_pitch_ends_the_flight():
    core = FlightCore(Config(pos0=(0, 0, 500)))
    fly(core, Command(HOVER, tau=(0, 0.018, 0)), 5)
    assert "90 degrees" in core.crash


def test_divergence_is_reported():
    core = FlightCore(Config(pos0=(0, 0, 1e6), dt_model=0.5, dt_control=0.5,
                             method="euler"))
    fly(core, Command(HOVER, tau=(50, 0, 50), damping=False), 200)
    assert core.crash


def test_invalid_config_is_refused():
    with pytest.raises(ValueError, match="multiple"):
        FlightCore(Config(dt_model=0.015))
