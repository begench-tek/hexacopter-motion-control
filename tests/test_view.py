"""Tests of the flight view, drawn into an image without a display."""

import math
import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")

from PySide6.QtCore import Qt
from PySide6.QtGui import QColor, QImage, QPainter
from PySide6.QtWidgets import QApplication, QWidget

from hmc import flight_window
from hmc.flight_window import FlightWindow
from hmc.shared import Config, Params, State
from hmc.view import FRAME_MS, SAMPLE_PERIOD, FlightView, render

W, H = 800, 600


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def state(angles=(0.0, 0.0, 0.0), pos=(0.0, 0.0, 10.0), status="running", **kw):
    return State(t=1.0, pos=pos, vel=(1.0, 0.0, 0.0), angles=angles,
                 rates=(0.0, 0.0, 0.0), rotors=(1163.7,) * 6, status=status, **kw)


def draw(s):
    image = QImage(W, H, QImage.Format_RGB32)
    painter = QPainter(image)
    render(painter, s, W, H)
    painter.end()
    return image


def is_sky(image, x, y):
    c = QColor(image.pixel(x, y))
    return c.blue() > c.green() and c.blue() > c.red()


def is_ground(image, x, y):
    c = QColor(image.pixel(x, y))
    return c.green() > c.blue() and c.green() > c.red()


def test_level_flight_has_sky_above_and_ground_below(app):
    image = draw(state())
    assert is_sky(image, W // 2, 100)
    assert is_ground(image, W // 2, H - 10)


def test_tilted_camera_puts_the_horizon_below_the_centre(app):
    """Tilt 15 deg: the level horizon is at 300 + 400 tan 15 = 407 px."""
    image = draw(state())
    assert is_sky(image, 200, 395)
    assert is_ground(image, 200, 420)


def test_roll_right_raises_the_right_end_of_the_horizon(app):
    image = draw(state(angles=(0.3, 0.0, 0.0)))
    assert is_ground(image, W - 20, 380)
    assert is_sky(image, 20, 380)


def test_steep_nose_up_shows_only_sky(app):
    image = draw(state(angles=(0.0, math.radians(-80), 0.0)))
    assert all(is_sky(image, x, y) for x in (100, 700) for y in (300, 590))


def test_steep_nose_down_shows_only_ground(app):
    image = draw(state(angles=(0.0, math.radians(80), 0.0)))
    assert all(is_ground(image, x, y) for x in (100, 700) for y in (150, 590))


@pytest.mark.parametrize("angles", [(math.pi, 0.0, 0.0), (2.0, 1.2, -3.0)])
def test_upside_down_and_odd_attitudes_draw(app, angles):
    draw(state(angles=angles))


@pytest.mark.parametrize("status, message", [("crashed", "The hexacopter hit the ground."),
                                             ("stopped", "")])
def test_not_flying_draws(app, status, message):
    draw(state(status=status, message=message))


def test_a_frame_is_quick(app):
    """T2 has 50 ms; drawing must leave most of it to T1 and to Qt."""
    s = state(angles=(0.2, 0.1, 0.5))
    draw(s)
    start = time.perf_counter()
    for _ in range(20):
        draw(s)
    per_frame = (time.perf_counter() - start) / 20
    print(f"frame drawn in {per_frame * 1e3:.2f} ms")
    assert per_frame < 0.020


def test_view_takes_a_new_state_every_frame(app):
    calls = []

    def get_state():
        calls.append(time.perf_counter())
        return state(angles=(0.0, 0.0, 0.01 * len(calls)))

    view = FlightView(get_state, Config())
    view.resize(W, H)
    view.show()
    end = time.perf_counter() + 0.5
    while time.perf_counter() < end:
        QApplication.processEvents()
        time.sleep(0.005)
    frames = len(calls) - 1       # one call in the constructor
    view.close()
    assert 0.5 / (FRAME_MS / 1000) - 3 <= frames <= 0.5 / (FRAME_MS / 1000) + 1
    assert view.state.angles[2] > 0


def test_flight_window_uses_the_flight_view(app, tmp_path, monkeypatch):
    monkeypatch.setattr(flight_window, "log_dir", lambda: tmp_path)
    w = FlightWindow(Config())
    try:
        assert isinstance(w.view, FlightView)
    finally:
        w.close()


# --- R8 history table and R9 parameters ---

class FakeSim:
    """get_state() returns whatever the test put in self.state."""

    def __init__(self):
        self.state = state(status="stopped")

    def get_state(self):
        return self.state


def at(t, x=0.0, **kw):
    return State(t=t, pos=(x, 0.0, 10.0), vel=(1.0, -0.001, 0.0), angles=(0.0, 0.0, 0.0),
                 rates=(0.0, 0.0, 0.0), rotors=(1163.7,) * 6, status="running", **kw)


def fly(view, sim, seconds, start=0.0):
    """Feed the view one state per 50 ms frame, as T1 and T2 would."""
    for i in range(round(seconds / 0.05) + 1):
        t = start + i * 0.05
        sim.state = at(t, x=t)
        view.tick()


@pytest.fixture
def view_and_sim(app):
    sim = FakeSim()
    view = FlightView(sim.get_state, Config())
    view._timer.stop()            # the test calls tick() itself
    yield view, sim
    view.close()


def cell(view, row, column):
    item = view.table.item(row, column)
    return None if item is None else item.text()


def test_history_keeps_the_last_ten_samples_newest_first(view_and_sim):
    view, sim = view_and_sim
    fly(view, sim, 8.0)
    times = [s.t for s in view.history]
    assert len(times) == 10
    assert times == sorted(times, reverse=True)
    assert all(a - b >= SAMPLE_PERIOD - 1e-9 for a, b in zip(times, times[1:]))
    assert times[0] > 7.4


def test_table_shows_the_history(view_and_sim):
    view, sim = view_and_sim
    fly(view, sim, 8.0)
    newest = view.history[0]
    assert cell(view, 0, 0) == f"{newest.t:.2f}"
    assert cell(view, 0, 1) == f"{newest.pos[0]:.2f}"
    assert cell(view, 0, 3) == "10.00"
    assert cell(view, 0, 5) == "0.00"           # -0.001 is not shown as -0.00
    assert cell(view, 9, 0) is not None


def test_new_flight_clears_the_history(view_and_sim):
    view, sim = view_and_sim
    fly(view, sim, 8.0)
    sim.state = at(0.0)                         # Start pressed: t back to 0
    view.tick()
    assert [s.t for s in view.history] == [0.0]
    assert cell(view, 1, 0) is None


def test_history_waits_while_stopped(view_and_sim):
    """A stopped flight keeps its last state: no new rows appear."""
    view, sim = view_and_sim
    fly(view, sim, 2.0)
    rows = list(view.history)
    for _ in range(20):
        view.tick()
    assert list(view.history) == rows


def test_parameters_are_shown_and_a_mass_change_is_marked(view_and_sim):
    view, sim = view_and_sim
    text = view.params_label.text()
    assert "Mass m: 2.468 kg" in text and "RK4" in text and "start" not in text
    sim.state = at(1.0, params=Params(m=3.0))
    view.tick()
    text = view.params_label.text()
    assert "Mass m: 3 kg" in text and "(start 2.468)" in text
    assert "Arm length l: 0.225 m" in text


def test_nothing_in_the_view_takes_the_keyboard(view_and_sim):
    view, _ = view_and_sim
    for widget in [view, *view.findChildren(QWidget)]:
        assert widget.focusPolicy() == Qt.NoFocus


def test_table_shows_all_rows_without_scrolling(view_and_sim):
    view, _ = view_and_sim
    view.show()
    QApplication.processEvents()
    assert view.table.viewport().height() >= view.table.verticalHeader().length()


# --- T2 frame timing ---

def test_frames_are_logged_while_flying_only(view_and_sim):
    view, sim = view_and_sim
    sim.state = state(status="stopped")
    for _ in range(5):
        view.tick()
    assert len(view.frames) == 0
    fly(view, sim, 1.0)
    assert len(view.frames) == 21
    assert all(finish >= start for start, finish in view.frames)


def test_new_flight_clears_the_frame_log(view_and_sim):
    view, sim = view_and_sim
    fly(view, sim, 1.0)
    sim.state = at(0.0)
    view.tick()
    assert len(view.frames) == 1


def test_frame_log_file(view_and_sim, tmp_path):
    view, sim = view_and_sim
    fly(view, sim, 1.0)
    path = tmp_path / "t2.csv"
    view.save_frame_log(path)
    lines = path.read_text().splitlines()
    assert lines[0] == "start_s,period_ms,work_ms,late"
    assert len(lines) == 1 + len(view.frames)
    first, second = lines[1].split(","), lines[2].split(",")
    assert float(first[0]) == 0.0 and float(second[0]) > 0.0
    assert float(second[1]) > 0.0 and float(second[2]) >= 0.0


def test_stats_line_shows_frame_rate(view_and_sim):
    view, sim = view_and_sim
    assert view._stats() == ""
    fly(view, sim, 1.0)
    assert view._stats().startswith("frames ") and "ms each" in view._stats()


def test_real_timer_gives_about_20_frames_per_second(app):
    """R10, measured: the T2 timer releases about every 50 ms."""
    sim = FakeSim()
    sim.state = at(1.0)
    view = FlightView(sim.get_state, Config())
    view.resize(W, H)
    view.show()
    end = time.perf_counter() + 1.0
    while time.perf_counter() < end:
        QApplication.processEvents()
        time.sleep(0.002)
    view.close()
    starts = [s for s, _ in view.frames]
    periods = [b - a for a, b in zip(starts, starts[1:])]
    mean = sum(periods) / len(periods)
    print(f"T2: {len(starts)} frames, mean period {mean * 1e3:.1f} ms, "
          f"max {max(periods) * 1e3:.1f} ms, "
          f"work max {max(f - s for s, f in view.frames) * 1e3:.1f} ms")
    assert 0.045 < mean < 0.055


def test_flight_window_saves_the_t2_log_beside_t1(app, tmp_path, monkeypatch):
    monkeypatch.setattr(flight_window, "log_dir", lambda: tmp_path)
    w = FlightWindow(Config())
    w.show()
    try:
        w.start_flight()
        end = time.perf_counter() + 0.5
        while time.perf_counter() < end:
            QApplication.processEvents()
            time.sleep(0.01)
        w.stop_flight()
    finally:
        w.close()
    t1, t2 = list(tmp_path.glob("t1_*.csv")), list(tmp_path.glob("t2_*.csv"))
    assert len(t1) == 1 and len(t2) == 1
    assert t2[0].name == t1[0].name.replace("t1_", "t2_")
    assert len(t2[0].read_text().splitlines()) > 5


# --- velocity marker ---

def moving(vel, angles=(0.0, 0.0, 0.0)):
    return State(t=1.0, pos=(0.0, 0.0, 10.0), vel=vel, angles=angles,
                 rates=(0.0, 0.0, 0.0), rotors=(1163.7,) * 6, status="running")


def marker_centre(vel, angles=(0.0, 0.0, 0.0)):
    """Centre of the pixels that change when the vehicle moves, below the
    readout and left of the vehicle panel."""
    a, b = draw(moving(vel, angles)), draw(moving((0.0, 0.0, 0.0), angles))
    changed = [(x, y) for x in range(0, 540) for y in range(150, H)
               if a.pixel(x, y) != b.pixel(x, y)]
    if not changed:
        return None
    xs, ys = [x for x, _ in changed], [y for _, y in changed]
    return (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2


def test_velocity_marker_shows_straight_ahead_on_the_horizon(app):
    """Level flight along the nose: the direction is horizontal and straight
    ahead, so the marker is at the centre of the horizon (y = 407)."""
    x, y = marker_centre((5.0, 0.0, 0.0))
    assert abs(x - 400) < 2 and abs(y - 404) < 5      # wings and top line: 3 px up


def test_velocity_marker_moves_with_the_motion(app):
    x, _ = marker_centre((10.0, -2.0, 0.0))         # drifting right (-y)
    assert x > 470
    _, y = marker_centre((10.0, 0.0, -2.0))         # sinking
    assert y > 450


def test_velocity_marker_is_hidden_when_slow_or_backwards(app):
    assert marker_centre((0.1, 0.0, 0.0)) is None
    assert marker_centre((-5.0, 0.0, 0.0)) is None
