"""Setup screen: vehicle, start position and velocity, time steps and method.

The values are checked in two stages. read_config() turns the texts into
numbers and reports any text that is not a number; hmc.shared.validate() then
rejects numbers the simulator cannot use, for example a control step that is
not a whole multiple of the modelling step. Nothing is accepted with an error.
"""

import math

from PySide6.QtCore import Qt, Signal
from PySide6.QtWidgets import (
    QComboBox, QFormLayout, QGridLayout, QGroupBox, QHBoxLayout, QLabel,
    QLineEdit, QPushButton, QVBoxLayout, QWidget,
)

from .shared import METHODS, Config, Params, validate

# name in Params, label, unit
VEHICLE = [
    ("m", "Mass", "kg"),
    ("l", "Arm length", "m"),
]
MORE_PARAMS = [
    ("g", "Gravity", "m/s²"),
    ("k", "Lift constant k", "N s²"),
    ("b", "Drag constant b", "N m s²"),
    ("Ixx", "Inertia Ixx", "kg m²"),
    ("Iyy", "Inertia Iyy", "kg m²"),
    ("Izz", "Inertia Izz", "kg m²"),
    ("Ir", "Rotor inertia Ir", "kg m²"),
]
START = [  # name, label, index in pos0 / vel0
    ("x", "x", 0), ("y", "y", 1), ("z", "z", 2),
    ("vx", "vx", 0), ("vy", "vy", 1), ("vz", "vz", 2),
]
STEPS = [
    ("dt_model", "Modelling step", "s"),
    ("dt_control", "Control step", "s"),
]
METHOD_NAMES = {"euler": "Euler", "rk4": "Runge-Kutta (RK4)"}

LABELS = {name: label for name, label, *_ in VEHICLE + MORE_PARAMS + STEPS}
LABELS.update({name: f"Initial {label}" for name, label, _ in START})

# Which field a message of validate() is about, so it can be marked.
_MESSAGE_FIELDS = [
    ("Initial position", ("x", "y", "z", "vx", "vy", "vz")),
    ("Initial altitude", ("z",)),
    ("Modelling step", ("dt_model", "dt_control")),
    ("Control step", ("dt_control",)),
]


def format_number(value):
    """Short text for a number: 2.468, 0.005, 2.98e-06."""
    return f"{value:.10g}"


def config_texts(config):
    """The texts the setup screen shows for a configuration."""
    texts = {name: format_number(getattr(config.params, name))
             for name, *_ in VEHICLE + MORE_PARAMS}
    for name, _, i in START:
        vector = config.vel0 if name.startswith("v") else config.pos0
        texts[name] = format_number(vector[i])
    texts["dt_model"] = format_number(config.dt_model)
    texts["dt_control"] = format_number(config.dt_control)
    return texts


def parse_number(text):
    """A number typed by the user; a comma works as a decimal point."""
    value = float(text.strip().replace(",", "."))
    if not math.isfinite(value):
        raise ValueError(text)
    return value


def read_config(texts, method):
    """Return (config, errors, bad_fields).

    config is None unless every value is a number and validate() accepts it.
    errors are messages for the user; bad_fields names the fields to mark.
    """
    values, errors, bad = {}, [], set()
    for name in LABELS:
        text = texts.get(name, "")
        try:
            values[name] = parse_number(text)
        except ValueError:
            shown = text.strip()
            errors.append(f"{LABELS[name]}: '{shown}' is not a number"
                          if shown else f"{LABELS[name]}: enter a value")
            bad.add(name)
    if errors:
        return None, errors, bad

    params = Params(**{name: values[name] for name, *_ in VEHICLE + MORE_PARAMS})
    config = Config(
        params=params,
        pos0=(values["x"], values["y"], values["z"]),
        vel0=(values["vx"], values["vy"], values["vz"]),
        dt_model=values["dt_model"],
        dt_control=values["dt_control"],
        method=method,
    )
    for message in validate(config):
        errors.append(_readable(message))
        bad.update(_fields_of(message))
    return (None if errors else config), errors, bad


def _readable(message):
    """'m must be ...' -> 'Mass (m) must be ...'."""
    for name, *_ in VEHICLE + MORE_PARAMS:
        if message.startswith(f"{name} must"):
            return f"{LABELS[name]} ({name}){message[len(name):]}"
    return message


def _fields_of(message):
    for name, *_ in VEHICLE + MORE_PARAMS:
        if message.startswith(f"{name} must"):
            return {name}
    for start, names in _MESSAGE_FIELDS:
        if message.startswith(start):
            return set(names)
    return set()


class SetupScreen(QWidget):
    """The first window. Fly emits fly_requested with a checked Config."""

    fly_requested = Signal(object)

    def __init__(self, config=None, parent=None):
        super().__init__(parent)
        self.setWindowTitle("Hexacopter Motion Control - Setup")
        self.fields = {}

        title = QLabel("Hexacopter flight setup")
        title.setStyleSheet("font-size: 16pt; font-weight: bold;")
        note = QLabel("Defaults are from Singh (2018), Table 2. Units are SI; "
                      "the control step must be a whole multiple of the "
                      "modelling step.")
        note.setWordWrap(True)

        vehicle = QGroupBox("Vehicle")
        form = QFormLayout(vehicle)
        for name, label, unit in VEHICLE:
            form.addRow(f"{label} ({unit})", self._field(name))

        start = QGroupBox("Start")
        grid = QGridLayout(start)
        grid.addWidget(QLabel("Position (m)"), 0, 0)
        grid.addWidget(QLabel("Velocity (m/s)"), 1, 0)
        for name, label, i in START:
            row = 1 if name.startswith("v") else 0
            grid.addWidget(QLabel(label), row, 1 + 2 * i, Qt.AlignRight)
            grid.addWidget(self._field(name), row, 2 + 2 * i)

        steps = QGroupBox("Time steps and method")
        form = QFormLayout(steps)
        for name, label, unit in STEPS:
            form.addRow(f"{label} ({unit})", self._field(name))
        self.method = QComboBox()
        for method in METHODS:
            self.method.addItem(METHOD_NAMES.get(method, method), method)
        form.addRow("Integration method", self.method)

        more = QGroupBox("Other vehicle parameters")
        form = QFormLayout(more)
        for name, label, unit in MORE_PARAMS:
            form.addRow(f"{label} ({unit})", self._field(name))

        self.errors = QLabel()
        self.errors.setWordWrap(True)
        self.errors.setStyleSheet("color: #b00020;")
        self.errors.hide()

        self.defaults_button = QPushButton("Restore defaults")
        self.defaults_button.clicked.connect(lambda: self.set_config(Config()))
        self.fly_button = QPushButton("Fly")
        self.fly_button.setDefault(True)
        self.fly_button.clicked.connect(self.try_fly)
        buttons = QHBoxLayout()
        buttons.addWidget(self.defaults_button)
        buttons.addStretch()
        buttons.addWidget(self.fly_button)

        left = QVBoxLayout()
        left.addWidget(vehicle)
        left.addWidget(start)
        left.addWidget(steps)
        left.addStretch()
        columns = QHBoxLayout()
        columns.addLayout(left)
        columns.addWidget(more)

        layout = QVBoxLayout(self)
        layout.addWidget(title)
        layout.addWidget(note)
        layout.addLayout(columns)
        layout.addWidget(self.errors)
        layout.addLayout(buttons)

        self.set_config(config or Config())

    def _field(self, name):
        field = QLineEdit()
        field.setObjectName(name)
        field.setMinimumWidth(90)
        field.returnPressed.connect(self.try_fly)
        field.textEdited.connect(lambda _text, f=field: self._mark(f, False))
        self.fields[name] = field
        return field

    def _mark(self, field, bad):
        field.setStyleSheet("background: #ffd6d6;" if bad else "")

    def set_config(self, config):
        """Show the values of a configuration and clear any errors."""
        for name, text in config_texts(config).items():
            self.fields[name].setText(text)
            self._mark(self.fields[name], False)
        self.method.setCurrentIndex(max(self.method.findData(config.method), 0))
        self.errors.hide()

    def texts(self):
        return {name: field.text() for name, field in self.fields.items()}

    def config(self):
        """Return (config, errors) for what is typed now; config None if bad."""
        config, errors, bad = read_config(self.texts(), self.method.currentData())
        for name, field in self.fields.items():
            self._mark(field, name in bad)
        return config, errors

    def try_fly(self):
        config, errors = self.config()
        if errors:
            self.errors.setText("Please correct these values:\n- "
                                + "\n- ".join(errors))
            self.errors.show()
            return
        self.errors.hide()
        self.fly_requested.emit(config)
