"""Flight window: Start and Stop, manual and AUTO flight, keyboard, mass change.

Key events arrive in the GUI thread and only change the Command handed to the
simulator (docs/PLAN.md, section 2). T1 reads the newest Command at its next
release, so a key reaches the rotors within one control step.

Keys (also shown in the window):

    W / S        more / less thrust (AUTO: target altitude up / down)
    Space        hover thrust
    Up / Down    pitch forward / back
    Left / Right roll left / right
    A / D        yaw left / right
    P            AUTO on / off
    R            rate damping on / off
    Enter        Start          Esc   Stop
"""

import importlib.util
import math
import sys
import time
from dataclasses import replace
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QEvent, Qt, QTimer, Signal
from PySide6.QtGui import QFont
from PySide6.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QDoubleSpinBox, QFormLayout,
    QGroupBox, QHBoxLayout, QLabel, QMainWindow, QPushButton, QRadioButton,
    QVBoxLayout, QWidget,
)

from .shared import Command, Config, hover_command
from .simulator import Simulator

# Manual mode. With rate damping on, a torque gives a steady rotation rate
# tau / (3.75 I) (docs/SIMULATOR.md): these give about 0.55 rad/s.
ROLL_PITCH_TORQUE = 0.010     # N m
YAW_TORQUE = 0.018            # N m
THRUST_RATE = 0.10            # change per second while W/S is held, x hover
MAX_THRUST_FACTOR = 2.0       # thrust limits, x hover
# AUTO mode: what the keys do to the target.
AUTO_TILT = math.radians(6)   # roll / pitch target while an arrow is held
AUTO_CLIMB_RATE = 1.0         # m/s of target altitude while W/S is held
AUTO_YAW_RATE = 0.5           # rad/s of target yaw while A/D is held
MIN_TARGET_Z = 0.5            # m

HELD_KEYS = {
    Qt.Key_W: "up", Qt.Key_S: "down",
    Qt.Key_Up: "forward", Qt.Key_Down: "back",
    Qt.Key_Left: "left", Qt.Key_Right: "right",
    Qt.Key_A: "yaw_left", Qt.Key_D: "yaw_right",
}
PRESS_KEYS = {
    Qt.Key_Space: "hover", Qt.Key_P: "auto", Qt.Key_R: "damping",
    Qt.Key_Return: "start", Qt.Key_Enter: "start", Qt.Key_Escape: "stop",
}

KEY_HELP = [
    ("W / S", "thrust up / down (AUTO: altitude)"),
    ("Space", "hover thrust"),
    ("Up / Down", "pitch forward / back"),
    ("Left / Right", "roll left / right"),
    ("A / D", "yaw left / right"),
    ("P", "AUTO on / off"),
    ("R", "rate damping on / off"),
    ("Enter / Esc", "Start / Stop"),
]


class Pilot:
    """What the pilot is asking for, kept apart from Qt so it can be tested.

    press() and release() take the action names of HELD_KEYS; tick() lets a
    held W/S/A/D change the thrust or the AUTO target over time.
    """

    def __init__(self, params, setpoint=(10.0, 0.0, 0.0, 0.0)):
        self.hover = hover_command(params).thrust
        self.thrust = self.hover
        self.held = set()
        self.auto = False
        self.damping = True
        self.setpoint = tuple(setpoint)   # z, phi, theta, psi; arrows add tilt

    def reset(self):
        """New flight: hover thrust, no keys held. Mode and target stay."""
        self.thrust = self.hover
        self.held.clear()

    def press(self, action):
        self.held.add(action)

    def release(self, action):
        self.held.discard(action)

    def release_all(self):
        self.held.clear()

    def hover_thrust(self):
        self.thrust = self.hover

    def _axis(self, plus, minus):
        return (plus in self.held) - (minus in self.held)

    def tick(self, dt):
        """Apply held keys for dt seconds. True if the command changed."""
        climb = self._axis("up", "down")
        turn = self._axis("yaw_left", "yaw_right")
        if self.auto:
            if not (climb or turn):
                return False
            z, phi, theta, psi = self.setpoint
            z = max(MIN_TARGET_Z, z + climb * AUTO_CLIMB_RATE * dt)
            psi += turn * AUTO_YAW_RATE * dt
            self.setpoint = (z, phi, theta, psi)
            return True
        if not climb:
            return False
        thrust = self.thrust + climb * THRUST_RATE * self.hover * dt
        self.thrust = max(0.0, min(MAX_THRUST_FACTOR * self.hover, thrust))
        return True

    def command(self):
        roll = self._axis("right", "left")        # positive roll: to the right
        pitch = self._axis("forward", "back")     # positive pitch: forward
        if self.auto:
            z, phi, theta, psi = self.setpoint
            return Command(thrust=self.hover, damping=self.damping, auto=True,
                           setpoint=(z, phi + roll * AUTO_TILT,
                                     theta + pitch * AUTO_TILT, psi))
        tau = (roll * ROLL_PITCH_TORQUE, pitch * ROLL_PITCH_TORQUE,
               self._axis("yaw_left", "yaw_right") * YAW_TORQUE)
        return Command(thrust=self.thrust, tau=tau, damping=self.damping,
                       setpoint=self.setpoint)


def log_dir():
    """logs/ beside the .exe, or in the project folder when run from source."""
    if getattr(sys, "frozen", False):
        return Path(sys.executable).resolve().parent / "logs"
    return Path(__file__).resolve().parent.parent / "logs"


def _make_view(sim, config):
    """Member B's FlightView if hmc/view.py exists, otherwise a text stand-in."""
    if importlib.util.find_spec("hmc.view") is not None:
        from .view import FlightView
        return FlightView(sim.get_state, config)
    return TextView(sim.get_state)


class TextView(QLabel):
    """Plain text state, used only until hmc/view.py is in the repository."""

    def __init__(self, get_state, parent=None):
        super().__init__(parent)
        self.get_state = get_state
        font = QFont()
        font.setFamilies(["Consolas", "Courier New", "monospace"])
        font.setStyleHint(QFont.Monospace)
        font.setPointSize(11)
        self.setFont(font)
        self.setAlignment(Qt.AlignLeft | Qt.AlignTop)
        self.setMinimumSize(420, 320)
        self.setStyleSheet("background: #10202c; color: #e0f0ff; padding: 12px;")
        self._timer = QTimer(self)
        self._timer.timeout.connect(self.refresh)
        self._timer.start(50)
        self.refresh()

    def refresh(self):
        s = self.get_state()
        deg = [math.degrees(a) for a in s.angles]
        self.setText(
            "Text stand-in for the flight view\n(hmc/view.py is not in yet)\n\n"
            f"t        {s.t:8.2f} s     status  {s.status}\n"
            f"position {s.pos[0]:8.2f} {s.pos[1]:8.2f} {s.pos[2]:8.2f} m\n"
            f"velocity {s.vel[0]:8.2f} {s.vel[1]:8.2f} {s.vel[2]:8.2f} m/s\n"
            f"roll {deg[0]:6.1f} pitch {deg[1]:6.1f} yaw {deg[2]:6.1f} deg\n"
            f"mass     {s.params.m:8.3f} kg\n"
            f"missed deadlines {s.missed}")


class FlightWindow(QMainWindow):
    """The flight. setup_requested asks main.py to show the setup screen."""

    setup_requested = Signal()

    def __init__(self, config=None, parent=None):
        super().__init__(parent)
        self.config = config or Config()
        self.setWindowTitle("Hexacopter Motion Control - Flight")
        self.sim = Simulator(self.config)
        self.pilot = Pilot(self.config.params,
                           setpoint=(self.config.pos0[2], 0.0, 0.0, 0.0))
        self._last_tick = time.perf_counter()
        self._crash_shown = False
        self._log_saved = True        # nothing to save before the first flight
        self._closed = False

        self.view = _make_view(self.sim, self.config)
        panel = self._build_panel()
        central = QWidget()
        row = QHBoxLayout(central)
        row.addWidget(self.view, 1)
        row.addWidget(panel)
        self.setCentralWidget(central)
        self.statusBar().showMessage(
            f"Method {self.config.method.upper()}, modelling step "
            f"{self.config.dt_model * 1e3:g} ms, control step "
            f"{self.config.dt_control * 1e3:g} ms. Press Start or Enter.")

        app = QApplication.instance()
        app.installEventFilter(self)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)
        self._timer.start(50)
        self._refresh()

    # --- layout ---

    def _build_panel(self):
        self.start_button = QPushButton("Start")
        self.stop_button = QPushButton("Stop")
        self.start_button.clicked.connect(self.start_flight)
        self.stop_button.clicked.connect(self.stop_flight)
        self.status_label = QLabel()
        self.status_label.setWordWrap(True)
        flight = QGroupBox("Flight")
        box = QVBoxLayout(flight)
        buttons = QHBoxLayout()
        buttons.addWidget(self.start_button)
        buttons.addWidget(self.stop_button)
        box.addLayout(buttons)
        box.addWidget(self.status_label)

        self.manual_radio = QRadioButton("Manual")
        self.auto_radio = QRadioButton("AUTO (holds altitude and angles)")
        self.manual_radio.setChecked(True)
        group = QButtonGroup(self)
        group.addButton(self.manual_radio)
        group.addButton(self.auto_radio)
        self.auto_radio.toggled.connect(self._mode_changed)
        self.damping_box = QCheckBox("Rate damping (manual mode)")
        self.damping_box.setChecked(True)
        self.damping_box.toggled.connect(self._damping_changed)
        self.thrust_label = QLabel()
        mode = QGroupBox("Mode")
        box = QVBoxLayout(mode)
        for widget in (self.manual_radio, self.auto_radio, self.damping_box,
                       self.thrust_label):
            box.addWidget(widget)

        self.target = {}
        target = QGroupBox("AUTO target")
        form = QFormLayout(target)
        for name, label, low, high, value in (
                ("z", "Altitude (m)", MIN_TARGET_Z, 1000.0, self.pilot.setpoint[0]),
                ("phi", "Roll (deg)", -60.0, 60.0, 0.0),
                ("theta", "Pitch (deg)", -60.0, 60.0, 0.0),
                ("psi", "Yaw (deg)", -720.0, 720.0, 0.0)):
            spin = QDoubleSpinBox()
            spin.setRange(low, high)
            spin.setDecimals(2)
            # Typing 15 must not send 1 first: wait for Enter or loss of focus.
            spin.setKeyboardTracking(False)
            spin.setValue(value)
            spin.valueChanged.connect(self._target_edited)
            self.target[name] = spin
            form.addRow(label, spin)

        self.mass_spin = QDoubleSpinBox()
        self.mass_spin.setRange(0.1, 50.0)
        self.mass_spin.setDecimals(3)
        self.mass_spin.setSingleStep(0.1)
        self.mass_spin.setSuffix(" kg")
        self.mass_spin.setValue(self.config.params.m)
        self.mass_button = QPushButton("Apply mass")
        self.mass_button.clicked.connect(self.apply_mass)
        vehicle = QGroupBox("Change in flight")
        box = QHBoxLayout(vehicle)
        box.addWidget(self.mass_spin)
        box.addWidget(self.mass_button)

        keys = QGroupBox("Keys")
        form = QFormLayout(keys)
        for key, meaning in KEY_HELP:
            form.addRow(f"<b>{key}</b>", QLabel(meaning))

        self.setup_button = QPushButton("Back to setup")
        self.setup_button.clicked.connect(self._back_to_setup)

        panel = QWidget()
        panel.setFixedWidth(340)
        layout = QVBoxLayout(panel)
        for widget in (flight, mode, target, vehicle, keys):
            layout.addWidget(widget)
        layout.addStretch()
        layout.addWidget(self.setup_button)
        # Keys fly the vehicle, so no button or box should take them.
        for widget in panel.findChildren(QWidget):
            if not isinstance(widget, QDoubleSpinBox):
                widget.setFocusPolicy(Qt.NoFocus)
        return panel

    # --- flight control ---

    def running(self):
        return self.sim.get_state().status == "running"

    def start_flight(self):
        """New flight from the initial state; any old T1 thread is stopped."""
        self._commit_target()
        self.pilot.reset()
        self._crash_shown = False
        self.sim.start()                  # stops the previous flight first
        self._log_saved = False
        self._send()
        self._refresh()

    def stop_flight(self):
        self.sim.stop()
        self.pilot.release_all()
        self._save_log()
        self._refresh()

    def apply_mass(self):
        """Change the mass now; it lasts until the next Start."""
        if not self.running():
            self.statusBar().showMessage("Start a flight first: a mass change "
                                         "lasts only until the next Start.")
            return
        mass = self.mass_spin.value()
        try:
            self.sim.set_params(replace(self.sim.get_state().params, m=mass))
        except ValueError as error:
            self.statusBar().showMessage(f"Mass not changed: {error}")
            return
        self.statusBar().showMessage(f"Mass is now {mass:g} kg.")

    def set_auto(self, on):
        """Switch AUTO on or off. In flight, AUTO holds where the vehicle is."""
        if on == self.pilot.auto:
            return
        self._commit_target()
        if on and self.running():
            s = self.sim.get_state()
            self.pilot.setpoint = (max(MIN_TARGET_Z, s.pos[2]), 0.0, 0.0,
                                   s.angles[2])
            self._show_target()
        if not on:
            self.pilot.hover_thrust()
        self.pilot.auto = on
        (self.auto_radio if on else self.manual_radio).setChecked(True)
        self._send()
        self._refresh()

    def _send(self):
        self.sim.set_command(self.pilot.command())

    def _mode_changed(self, auto_checked):
        self.set_auto(auto_checked)

    def _damping_changed(self, on):
        self.pilot.damping = on
        self._send()
        self._refresh()

    def _target_edited(self, _value=None):
        t = self.target
        self.pilot.setpoint = (t["z"].value(), math.radians(t["phi"].value()),
                               math.radians(t["theta"].value()),
                               math.radians(t["psi"].value()))
        self._send()

    def _commit_target(self):
        """Apply text still being typed; the key filter keeps Enter from the box."""
        for spin in self.target.values():
            spin.interpretText()

    def _show_target(self):
        z, phi, theta, psi = self.pilot.setpoint
        for name, value in (("z", z), ("phi", math.degrees(phi)),
                            ("theta", math.degrees(theta)),
                            ("psi", math.degrees(psi))):
            spin = self.target[name]
            spin.blockSignals(True)
            spin.setValue(value)
            spin.blockSignals(False)

    # --- keyboard ---

    def eventFilter(self, obj, event):
        kind = event.type()
        if kind in (QEvent.KeyPress, QEvent.KeyRelease) and self.isActiveWindow():
            key = event.key()
            if key in HELD_KEYS or key in PRESS_KEYS:
                if not event.isAutoRepeat():
                    self.handle_key(key, kind == QEvent.KeyPress)
                return True
        return super().eventFilter(obj, event)

    def handle_key(self, key, pressed):
        """One key going down or up. Public so tests can drive it."""
        if key in HELD_KEYS:
            action = HELD_KEYS[key]
            (self.pilot.press if pressed else self.pilot.release)(action)
            self._send()
            return
        if not pressed:
            return
        action = PRESS_KEYS[key]
        if action == "hover":
            self.pilot.hover_thrust()
            self._send()
        elif action == "auto":
            self.set_auto(not self.pilot.auto)
        elif action == "damping":
            self.damping_box.setChecked(not self.damping_box.isChecked())
        elif action == "start":
            if self.running():
                self._commit_target()
            else:
                self.start_flight()
        elif action == "stop":
            self.stop_flight()
        self._refresh()

    def changeEvent(self, event):
        # A key released in another window would never reach us: let go of all.
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.pilot.release_all()
            self._send()
        super().changeEvent(event)

    # --- every 50 ms ---

    def _tick(self):
        now = time.perf_counter()
        dt, self._last_tick = now - self._last_tick, now
        if self.running() and self.pilot.tick(min(dt, 0.2)):
            self._send()
            if self.pilot.auto:
                self._show_target()
        self._refresh()

    def _refresh(self):
        s = self.sim.get_state()
        if s.status == "crashed":
            self.status_label.setText(f"<b style='color:#b00020'>Crashed.</b> "
                                      f"{s.message} Press Start to fly again.")
            if not self._crash_shown:
                self._crash_shown = True
                self.pilot.release_all()
                self._save_log()
        else:
            self.status_label.setText(
                f"<b>{s.status.capitalize()}</b>, t = {s.t:.1f} s, "
                f"missed deadlines {s.missed}")
        running = s.status == "running"
        self.start_button.setText("Restart" if running else "Start")
        self.stop_button.setEnabled(running)
        self.mass_button.setEnabled(running)
        if self.pilot.auto:
            self.thrust_label.setText("Thrust: set by the controller")
        else:
            self.thrust_label.setText(
                f"Thrust {self.pilot.thrust:.2f} N "
                f"({self.pilot.thrust / self.pilot.hover:.0%} of hover)")

    def _save_log(self):
        """Write T1's timing log of the flight just ended, once per flight."""
        if self._log_saved or not self.sim.timing_rows():
            return
        self._log_saved = True
        name = datetime.now().strftime("t1_%Y%m%d_%H%M%S.csv")
        try:
            path = log_dir() / name
            self.sim.save_timing_log(path)
            # T2's frame times beside it (member B's FlightView).
            if hasattr(self.view, "save_frame_log"):
                self.view.save_frame_log(log_dir() / name.replace("t1_", "t2_"))
        except OSError as error:
            self.statusBar().showMessage(f"Timing log not saved: {error}")
            return
        self.statusBar().showMessage(f"Timing log saved: {path}")

    # --- leaving ---

    def _back_to_setup(self):
        self.stop_flight()
        self.setup_requested.emit()

    def closeEvent(self, event):
        self.shutdown()
        super().closeEvent(event)

    def shutdown(self):
        """Stop T1 and the timers. Safe to call more than once."""
        if self._closed:
            return
        self._closed = True
        self._timer.stop()
        QApplication.instance().removeEventFilter(self)
        self.stop_flight()
