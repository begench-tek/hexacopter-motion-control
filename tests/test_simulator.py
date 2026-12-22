"""Tests of the T1 thread. Limits are loose, so a busy computer can pass."""

import csv
from dataclasses import replace
import threading
import time

import pytest

from hmc.shared import Command, Config, Params
from hmc.simulator import FlightCore, Simulator

HOVER = Params().m * Params().g


def t1_threads():
    return [t for t in threading.enumerate() if t.name == "T1"]


@pytest.fixture
def sim():
    s = Simulator(Config())
    yield s
    s.stop()


def test_simulated_time_follows_real_time(sim):
    sim.start()
    time.sleep(1.0)
    a, ta = sim.get_state(), time.perf_counter()
    time.sleep(1.0)
    b, tb = sim.get_state(), time.perf_counter()
    assert b.t - a.t == pytest.approx(tb - ta, abs=0.1)
    assert b.status == "running"


def test_command_reaches_the_flight(sim):
    sim.start()
    sim.set_command(Command(1.5 * HOVER))
    time.sleep(0.5)
    assert sim.get_state().vel[2] > 1


def test_mass_change_in_flight_lasts_until_restart(sim):
    sim.start()
    time.sleep(0.2)
    assert sim.get_state().vel[2] == pytest.approx(0, abs=1e-6)
    sim.set_params(replace(Params(), m=3.0))
    time.sleep(0.5)
    state = sim.get_state()
    assert state.params.m == 3.0 and state.vel[2] < -0.3
    sim.start()
    time.sleep(0.2)
    state = sim.get_state()
    assert state.params.m == 2.468 and state.vel[2] == pytest.approx(0, abs=1e-6)


def test_invalid_mass_is_refused_in_flight(sim):
    sim.start()
    with pytest.raises(ValueError, match="m must"):
        sim.set_params(replace(Params(), m=0.0))
    time.sleep(0.1)
    assert sim.get_state().params.m == 2.468


def test_stop_and_restart(sim):
    assert sim.get_state().status == "stopped"
    sim.start()
    sim.set_command(Command(1.5 * HOVER))
    time.sleep(0.3)
    sim.stop()
    stopped = sim.get_state()
    assert stopped.status == "stopped" and stopped.pos[2] > 10
    assert t1_threads() == []
    sim.start()
    time.sleep(0.1)
    assert sim.get_state().pos == pytest.approx((0, 0, 10))   # hovering again
    sim.start()                                               # while running
    assert len(t1_threads()) == 1


def test_crash_ends_the_thread():
    sim = Simulator(Config(pos0=(0, 0, 0.1)))
    sim.start()
    sim.set_command(Command(0.0))
    time.sleep(0.6)
    assert t1_threads() == []
    sim.stop()
    state = sim.get_state()
    assert state.status == "crashed" and "ground" in state.message


def test_unexpected_error_is_shown(sim, monkeypatch):
    monkeypatch.setattr(threading, "excepthook", lambda args: None)
    monkeypatch.setattr(FlightCore, "advance", lambda self: 1 / 0)
    sim.start()
    time.sleep(0.2)
    assert sim.get_state().status == "crashed"
    assert "Internal error" in sim.get_state().message


def test_one_slow_release_is_caught_up(sim, monkeypatch):
    """After a 100 ms overrun, T1 returns to its original schedule."""
    original, calls = FlightCore.advance, []

    def slow_once(self):
        calls.append(0)
        if len(calls) == 5:
            time.sleep(0.1)
        original(self)

    monkeypatch.setattr(FlightCore, "advance", slow_once)
    sim.start()
    time.sleep(1.0)
    sim.stop()
    summary = sim.timing_summary()
    assert summary["missed"] >= 4 and summary["skipped"] == 0
    assert sim.get_state().missed == summary["missed"]
    assert sim.get_state().t == pytest.approx(1.0, abs=0.1)


def test_long_gap_is_skipped(monkeypatch):
    sim = Simulator(Config(dt_control=0.005))
    original, calls = FlightCore.advance, []

    def slow_once(self):
        calls.append(0)
        if len(calls) == 5:
            time.sleep(0.3)
        original(self)

    monkeypatch.setattr(FlightCore, "advance", slow_once)
    sim.start()
    time.sleep(0.6)
    sim.stop()
    assert sim.timing_summary()["skipped"] > 30


def test_timing_log_file(sim, tmp_path):
    sim.start()
    time.sleep(0.3)
    sim.stop()
    path = tmp_path / "logs" / "t1.csv"
    sim.save_timing_log(path)
    rows = list(csv.DictReader(path.open()))
    assert len(rows) == sim.timing_summary()["releases"] > 5
    assert all(float(r["lateness_ms"]) >= 0 for r in rows)
