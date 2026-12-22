"""Hexacopter equations of motion. Equation numbers refer to [1], Chapter 3.

The state vector is a tuple of 12 numbers:
    x y z   vx vy vz   phi theta psi   p q r

Plain floats are used instead of numpy: for vectors this short, numpy's
per-call overhead costs more than the arithmetic.
"""

from math import cos, sin, sqrt, tan


def forces_torques(w2, p):
    """Rotor speeds squared -> thrust and torques, (15) and (31)."""
    a, b, c, d, e, f = w2
    kl = p.k * p.l
    thrust = p.k * (a + b + c + d + e + f)
    tau_phi = 0.75 * kl * (b + c - e - f)
    tau_theta = kl * (-a - b / 4 + c / 4 + d + e / 4 - f / 4)
    tau_psi = p.b * (-a + b - c + d - e + f)
    return thrust, tau_phi, tau_theta, tau_psi


def allocate(thrust, tau, p):
    """Thrust and torques -> rotor speeds squared, (48). Inverse of (31).

    A rotor cannot produce negative lift, so negative results become 0. The
    vehicle then gets a different thrust and torque from the one requested.
    """
    base = thrust / (6 * p.k)
    roll = tau[0] / (3 * p.k * p.l)
    pitch = tau[1] / (5 * p.k * p.l)
    yaw = tau[2] / (5 * p.b)
    w2 = (
        base - 2 * pitch - yaw / 2,
        base + roll - pitch + yaw,
        base + roll + pitch - yaw,
        base + 2 * pitch + yaw / 2,
        base - roll + pitch - yaw,
        base - roll - pitch + yaw,
    )
    return tuple(max(v, 0.0) for v in w2)


def euler_rates(angles, rates):
    """Body rates p q r -> derivatives of phi theta psi, (9)."""
    phi, theta, _ = angles
    p, q, r = rates
    s, c = sin(phi), cos(phi)
    return (
        p + (s * q + c * r) * tan(theta),
        c * q - s * r,
        (s * q + c * r) / cos(theta),
    )


def make_derivative(w2, p):
    """Return f(state) = d(state)/dt for rotor speeds held constant.

    Forces and torques depend only on the rotors, so they are computed once
    here and not again for every slope of every integration step.
    """
    thrust, tau_phi, tau_theta, tau_psi = forces_torques(w2, p)
    w = [sqrt(v) for v in w2]
    w_gamma = -w[0] + w[1] - w[2] + w[3] - w[4] + w[5]

    acc = thrust / p.m
    gyro_x, gyro_y = p.Ir * w_gamma / p.Ixx, p.Ir * w_gamma / p.Iyy
    cx = (p.Iyy - p.Izz) / p.Ixx
    cy = (p.Izz - p.Ixx) / p.Iyy
    cz = (p.Ixx - p.Iyy) / p.Izz
    ax, ay, az = tau_phi / p.Ixx, tau_theta / p.Iyy, tau_psi / p.Izz

    def derivative(s):
        _, _, _, vx, vy, vz, phi, theta, psi, wp, wq, wr = s
        sp, cp = sin(phi), cos(phi)
        st, ct = sin(theta), cos(theta)
        ss, cs = sin(psi), cos(psi)
        dphi, dtheta, dpsi = euler_rates((phi, theta, psi), (wp, wq, wr))
        return (
            vx, vy, vz,
            acc * (cs * st * cp + ss * sp),            # (39)
            acc * (ss * st * cp - cs * sp),            # (40)
            acc * ct * cp - p.g,                       # (41)
            dphi, dtheta, dpsi,
            cx * wq * wr + gyro_x * wq + ax,           # (42)
            cy * wp * wr - gyro_y * wp + ay,           # (43), with p r, see MODEL.md
            cz * wp * wq + az,                         # (44)
        )

    return derivative
