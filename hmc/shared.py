"""Types shared by the simulator, the visualization and the user interface.

All types are frozen: a thread publishes a new object instead of changing an
old one, so a reader never sees a half-updated value.

Units are SI and radians. The inertial frame has z pointing up.
"""

import math
from dataclasses import dataclass, field

METHODS = ("euler", "rk4")


@dataclass(frozen=True)
class Params:
    """Vehicle parameters. Defaults: [1], Table 2, p. 34."""

    m: float = 2.468        # mass, kg
    l: float = 0.225        # arm length, m
    g: float = 9.81         # gravity, m/s^2
    k: float = 2.980e-6     # lift constant, N s^2
    b: float = 1.140e-7     # rotor drag constant, N m s^2
    Ixx: float = 4.856e-3   # moments of inertia, kg m^2
    Iyy: float = 4.856e-3
    Izz: float = 8.801e-3
    Ir: float = 3.357e-5    # rotor inertia, kg m^2


@dataclass(frozen=True)
class Config:
    """Everything the setup screen lets the user choose."""

    params: Params = field(default_factory=Params)
    pos0: tuple = (0.0, 0.0, 10.0)   # initial position, m
    vel0: tuple = (0.0, 0.0, 0.0)    # initial velocity, m/s
    dt_model: float = 0.005          # modelling (integration) step, s
    dt_control: float = 0.020        # control step = period of T1, s
    method: str = "rk4"              # one of METHODS


@dataclass(frozen=True)
class Command:
    """What the pilot asks for. Written by the user interface."""

    thrust: float                    # total thrust, N
    tau: tuple = (0.0, 0.0, 0.0)     # roll, pitch, yaw torque, N m
    damping: bool = True             # manual mode: damp rotation
    auto: bool = False               # True: PID follows the setpoint
    setpoint: tuple = (10.0, 0.0, 0.0, 0.0)  # z (m), phi, theta, psi (rad)


@dataclass(frozen=True)
class State:
    """One snapshot of the flight. Written by the simulator."""

    t: float                         # simulated time, s
    pos: tuple                       # x, y, z, m
    vel: tuple                       # m/s, inertial frame
    angles: tuple                    # phi (roll), theta (pitch), psi (yaw), rad
    rates: tuple                     # p, q, r, body frame, rad/s
    rotors: tuple                    # six rotor speeds, rad/s
    status: str                      # "stopped" | "running" | "crashed"
    message: str = ""                # why it crashed, for the user
    params: Params = Params()        # vehicle now; may change during the flight
    missed: int = 0                  # T1 deadlines missed since the start
    skipped: int = 0                 # T1 releases dropped after a long gap


def hover_command(params: Params) -> Command:
    """Thrust that balances the weight, no torque."""
    return Command(thrust=params.m * params.g)


def validate(config: Config) -> list:
    """Return the problems in a configuration as messages; empty if it is valid."""
    errors = []
    p = config.params
    for name in ("m", "l", "g", "k", "b", "Ixx", "Iyy", "Izz"):
        value = getattr(p, name)
        if not (math.isfinite(value) and value > 0):
            errors.append(f"{name} must be a positive number")
    if not (math.isfinite(p.Ir) and p.Ir >= 0):
        errors.append("Ir must be zero or a positive number")
    if not all(math.isfinite(v) for v in (*config.pos0, *config.vel0)):
        errors.append("Initial position and velocity must be numbers")
    elif config.pos0[2] <= 0:
        errors.append("Initial altitude z must be above the ground (z > 0)")
    if config.method not in METHODS:
        errors.append(f"Method must be one of: {', '.join(METHODS)}")

    dt_m, dt_c = config.dt_model, config.dt_control
    if not (0.0005 <= dt_m <= 0.5 and 0.001 <= dt_c <= 0.5):
        errors.append("Modelling step must be 0.0005 to 0.5 s, "
                      "control step 0.001 to 0.5 s")
    else:
        ratio = dt_c / dt_m
        if round(ratio) < 1 or abs(ratio - round(ratio)) > 1e-6:
            errors.append("Control step must be a whole multiple of the "
                          "modelling step")
    return errors
