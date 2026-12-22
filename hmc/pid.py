"""Control laws: manual flight with rate damping, and the automatic PID.

The P and D gains are those of [1], Table 3, p. 34. [1] uses a PD controller;
the integral term is our addition.
"""

from math import cos, pi

from .model import euler_rates

RATE_DAMPING = 3.75                   # 1/s, the D gain of the angles

KP_Z, KI_Z, KD_Z = 3.75, 0.5, 2.20
KP_A, KI_A, KD_A = 10.0, 2.0, 3.75

MAX_Z_ERROR = 4.0                     # m, limits climb and descent speed
MAX_ANGLE_ERROR_FOR_I = 0.2           # rad, integrate only near the target
MIN_TILT_FACTOR = 0.5                 # limits thrust compensation past 60 deg
MIN_THRUST, MAX_THRUST = 0.2, 2.0     # as a fraction of the weight


def manual_control(command, state, p):
    """Pilot's thrust and torque, minus a torque that opposes rotation."""
    if not command.damping:
        return command.thrust, command.tau
    rates = state[9:12]
    inertia = (p.Ixx, p.Iyy, p.Izz)
    tau = tuple(t - RATE_DAMPING * i * w
                for t, i, w in zip(command.tau, inertia, rates))
    return command.thrust, tau


def wrap(angle):
    """Bring an angle error into -pi..pi, so that yaw turns the short way."""
    return (angle + pi) % (2 * pi) - pi


class PID:
    """Holds altitude and the three angles at a setpoint, (47) plus I terms."""

    def __init__(self, params):
        self.p = params
        self.reset()

    def reset(self):
        """Forget the accumulated error. Called when AUTO is switched on."""
        self.iz = 0.0
        self.ia = [0.0, 0.0, 0.0]

    def __call__(self, setpoint, state, dt):
        p = self.p
        weight = p.m * p.g
        z, vz, angles, rates = state[2], state[5], state[6:9], state[9:12]

        # Altitude. The error is limited: with the full error of a long descent
        # the vehicle would fall faster than its thrust can brake.
        error = setpoint[0] - z
        limited = max(-MAX_Z_ERROR, min(MAX_Z_ERROR, error))
        acc = p.g + KP_Z * limited + KI_Z * self.iz - KD_Z * vz
        tilt = max(cos(angles[0]) * cos(angles[1]), MIN_TILT_FACTOR)
        wanted = acc * p.m / tilt
        thrust = max(MIN_THRUST * weight, min(MAX_THRUST * weight, wanted))
        # Anti-windup: do not accumulate error while a limit is active.
        if limited == error and thrust == wanted:
            self.iz += error * dt

        # Angles.
        tau = []
        angle_rates = euler_rates(angles, rates)
        for i, inertia in enumerate((p.Ixx, p.Iyy, p.Izz)):
            e = wrap(setpoint[1 + i] - angles[i])
            tau.append(inertia * (KP_A * e + KI_A * self.ia[i]
                                  - KD_A * angle_rates[i]))
            if abs(e) < MAX_ANGLE_ERROR_FOR_I:
                self.ia[i] += e * dt
        return thrust, tuple(tau)
