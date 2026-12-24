"""Tests of the setup screen, the flight window and main.py, without a display."""

import os
import threading
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import Qt
from PySide6.QtWidgets import QApplication

from hmc import flight_window
from hmc.flight_window import FlightWindow, Pilot
from hmc.setup_screen import SetupScreen, config_texts, read_config
from hmc.shared import Config, Params

HOVER = Params().m * Params().g


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def t1_threads():
    return [t for t in threading.enumerate() if t.name == "T1"]


def wait_for(condition, seconds=2.0):
    end = time.perf_counter() + seconds
    while time.perf_counter() < end:
        QApplication.processEvents()
        if condition():
            return True
        time.sleep(0.02)
    return False


# --- setup screen ---

def test_default_texts_give_the_default_config():
    config, errors, bad = read_config(config_texts(Config()), "rk4")
    assert errors == [] and bad == set()
    assert config == Config()


def test_comma_is_a_decimal_point():
    texts = config_texts(Config())
    texts["m"] = "3,5"
    config, errors, _ = read_config(texts, "euler")
    assert errors == [] and config.params.m == 3.5 and config.method == "euler"


@pytest.mark.parametrize("name, text, part", [
    ("m", "abc", "Mass: 'abc' is not a number"),
    ("l", "", "Arm length: enter a value"),
    ("vx", "nan", "Initial vx: 'nan' is not a number"),
    ("m", "-1", "Mass (m) must be a positive number"),
    ("z", "0", "Initial altitude z must be above the ground"),
    ("dt_control", "0.012", "whole multiple"),
    ("dt_model", "1", "Modelling step must be"),
])
def test_wrong_values_are_rejected_with_a_message(name, text, part):
    texts = config_texts(Config())
    texts[name] = text
    config, errors, bad = read_config(texts, "rk4")
    assert config is None
    assert any(part in e for e in errors), errors
    assert name in bad


def test_setup_screen_emits_only_a_valid_config(app):
    screen = SetupScreen()
    received = []
    screen.fly_requested.connect(received.append)
    screen.fields["m"].setText("heavy")
    screen.try_fly()
    assert received == [] and not screen.errors.isHidden()
    assert "Mass" in screen.errors.text()
    screen.fields["m"].setText("3")
    screen.method.setCurrentIndex(screen.method.findData("euler"))
    screen.try_fly()
    assert screen.errors.isHidden()
    assert received[0].params.m == 3.0 and received[0].method == "euler"


def test_restore_defaults(app):
    screen = SetupScreen()
    screen.fields["z"].setText("99")
    screen.defaults_button.click()
    assert screen.config() == (Config(), [])


# --- keys -> command ---

def test_pilot_starts_at_hover():
    command = Pilot(Params()).command()
    assert command.thrust == pytest.approx(HOVER)
    assert command.tau == (0, 0, 0) and not command.auto and command.damping


def test_arrows_and_yaw_keys_give_torques_with_the_right_signs():
    pilot = Pilot(Params())
    for action in ("forward", "right", "yaw_left"):
        pilot.press(action)
    roll, pitch, yaw = pilot.command().tau
    assert roll > 0 and pitch > 0 and yaw > 0
    pilot.release_all()
    for action in ("back", "left", "yaw_right"):
        pilot.press(action)
    roll, pitch, yaw = pilot.command().tau
    assert roll < 0 and pitch < 0 and yaw < 0
    pilot.release("back")
    assert pilot.command().tau[1] == 0


def test_held_w_ramps_thrust_and_space_returns_to_hover():
    pilot = Pilot(Params())
    pilot.press("up")
    assert pilot.tick(1.0)
    assert pilot.thrust == pytest.approx(1.1 * HOVER)
    pilot.release("up")
    assert not pilot.tick(1.0)
    pilot.press("down")
    for _ in range(100):
        pilot.tick(1.0)
    assert pilot.thrust == 0.0
    pilot.hover_thrust()
    assert pilot.command().thrust == pytest.approx(HOVER)


def test_keys_move_the_auto_target():
    pilot = Pilot(Params(), setpoint=(10.0, 0.0, 0.0, 0.0))
    pilot.auto = True
    pilot.press("up")
    pilot.press("yaw_left")
    pilot.tick(2.0)
    pilot.press("forward")
    command = pilot.command()
    z, phi, theta, psi = command.setpoint
    assert command.auto and z == pytest.approx(12.0) and psi == pytest.approx(1.0)
    assert phi == 0 and theta == pytest.approx(flight_window.AUTO_TILT)
    pilot.release("forward")
    assert pilot.command().setpoint[2] == 0


# --- flight window ---

@pytest.fixture
def window(app, tmp_path, monkeypatch):
    monkeypatch.setattr(flight_window, "log_dir", lambda: tmp_path)
    w = FlightWindow(Config())
    yield w
    w.close()
    assert not t1_threads()


def test_start_stop_start_again(window, tmp_path):
    window.start_flight()
    assert wait_for(lambda: window.sim.get_state().t > 0.2)
    window.stop_flight()
    assert window.sim.get_state().status == "stopped" and not t1_threads()
    assert len(list(tmp_path.glob("t1_*.csv"))) == 1
    window.start_flight()
    state = window.sim.get_state()
    assert state.status == "running" and state.t < 0.1
    assert state.pos == pytest.approx((0, 0, 10)) and len(t1_threads()) == 1


def test_w_key_climbs(window):
    window.start_flight()
    window.handle_key(Qt.Key_W, True)
    assert wait_for(lambda: window.sim.get_state().vel[2] > 0.05, 3.0)
    window.handle_key(Qt.Key_W, False)
    window.handle_key(Qt.Key_Space, True)
    assert window.pilot.thrust == pytest.approx(HOVER)


def test_up_arrow_pitches_forward(window):
    window.start_flight()
    window.handle_key(Qt.Key_Up, True)
    assert wait_for(lambda: window.sim.get_state().angles[1] > 0.05)
    window.handle_key(Qt.Key_Up, False)
    assert window.pilot.command().tau == (0, 0, 0)


def test_key_events_reach_the_window(window):
    from PySide6.QtCore import QEvent
    from PySide6.QtGui import QKeyEvent
    window.start_flight()
    press = QKeyEvent(QEvent.KeyPress, Qt.Key_A, Qt.NoModifier)
    # isActiveWindow() is False off screen, so call the filter's work directly
    # through the same path, with the window treated as active.
    window.isActiveWindow = lambda: True
    assert window.eventFilter(window, press)
    assert "yaw_left" in window.pilot.held
    release = QKeyEvent(QEvent.KeyRelease, Qt.Key_A, Qt.NoModifier)
    assert window.eventFilter(window, release)
    assert not window.pilot.held


def test_p_switches_auto_and_holds_the_current_altitude(window):
    window.start_flight()
    window.handle_key(Qt.Key_W, True)
    assert wait_for(lambda: window.sim.get_state().pos[2] > 10.05, 4.0)
    window.handle_key(Qt.Key_W, False)
    window.handle_key(Qt.Key_P, True)
    assert window.pilot.auto and window.auto_radio.isChecked()
    assert window.pilot.setpoint[0] > 10.05
    assert window.target["z"].value() == pytest.approx(window.pilot.setpoint[0], abs=0.01)
    window.handle_key(Qt.Key_P, True)
    assert not window.pilot.auto and window.manual_radio.isChecked()
    assert window.pilot.thrust == pytest.approx(HOVER)


def test_r_switches_damping(window):
    window.handle_key(Qt.Key_R, True)
    assert not window.pilot.damping and not window.damping_box.isChecked()
    assert not window.pilot.command().damping


def test_mass_change_in_flight_makes_it_sink(window):
    window.start_flight()
    window.mass_spin.setValue(3.0)
    window.apply_mass()
    assert wait_for(lambda: window.sim.get_state().vel[2] < -0.3)
    assert window.sim.get_state().params.m == 3.0


def test_auto_target_from_the_fields(window):
    window.target["z"].setValue(11.0)
    window.auto_radio.setChecked(True)
    window.start_flight()
    command = window.pilot.command()
    assert command.auto and command.setpoint[0] == 11.0
    assert wait_for(lambda: window.sim.get_state().pos[2] > 10.3, 4.0)


def test_typed_target_is_applied_only_on_enter(window):
    from PySide6.QtTest import QTest
    window.isActiveWindow = lambda: True      # False off screen
    window.auto_radio.setChecked(True)
    window.start_flight()
    spin = window.target["z"]
    spin.selectAll()
    QTest.keyClicks(spin, "15")
    assert window.pilot.setpoint[0] == 10.0
    QTest.keyClick(spin, Qt.Key_Return)
    assert window.pilot.setpoint[0] == 15.0
    assert window.running()


def test_typed_target_is_applied_by_start(window):
    from PySide6.QtTest import QTest
    window.auto_radio.setChecked(True)
    spin = window.target["z"]
    spin.selectAll()
    QTest.keyClicks(spin, "12")
    window.start_button.click()
    assert window.pilot.command().setpoint[0] == 12.0


def test_crash_is_shown_and_start_works_again(app, tmp_path, monkeypatch):
    monkeypatch.setattr(flight_window, "log_dir", lambda: tmp_path)
    w = FlightWindow(Config(pos0=(0.0, 0.0, 0.3)))
    try:
        w.start_flight()
        w.handle_key(Qt.Key_S, True)
        w.pilot.thrust = 0.0
        w._send()
        assert wait_for(lambda: w.sim.get_state().status == "crashed")
        w._refresh()
        assert "Crashed" in w.status_label.text()
        assert len(list(tmp_path.glob("t1_*.csv"))) == 1
        w.start_flight()
        assert w.sim.get_state().status == "running"
    finally:
        w.close()
    assert not t1_threads()


def test_closing_during_a_flight_stops_t1(app, tmp_path, monkeypatch):
    monkeypatch.setattr(flight_window, "log_dir", lambda: tmp_path)
    w = FlightWindow(Config())
    w.start_flight()
    assert t1_threads()
    w.close()
    assert not t1_threads()


# --- main.py ---

def test_app_goes_to_the_flight_window_and_back(app, monkeypatch, tmp_path):
    import main
    monkeypatch.setattr(flight_window, "log_dir", lambda: tmp_path)
    hmc = main.App()
    hmc.show()
    hmc.setup.fields["m"].setText("2.0")
    hmc.setup.try_fly()
    assert hmc.flight is not None and hmc.flight.config.params.m == 2.0
    assert hmc.setup.isHidden()
    hmc.flight.start_flight()
    hmc.flight.setup_button.click()
    assert hmc.flight is None and not hmc.setup.isHidden()
    assert hmc.setup.fields["m"].text() == "2"
    assert not t1_threads()
    hmc.setup.close()
