"""One step of numerical integration of ds/dt = f(s)."""


def _move(s, slope, h):
    return tuple(x + h * dx for x, dx in zip(s, slope))


def euler_step(f, s, h):
    """Follow the slope at the start of the step. Global error ~ h."""
    return _move(s, f(s), h)


def rk4_step(f, s, h):
    """Classical Runge-Kutta: average four slopes. Global error ~ h^4."""
    k1 = f(s)                        # at the start
    k2 = f(_move(s, k1, h / 2))      # at the middle, reached with k1
    k3 = f(_move(s, k2, h / 2))      # at the middle, reached with k2
    k4 = f(_move(s, k3, h))          # at the end, reached with k3
    return tuple(
        x + h / 6 * (a + 2 * b + 2 * c + d)
        for x, a, b, c, d in zip(s, k1, k2, k3, k4)
    )


STEPS = {"euler": euler_step, "rk4": rk4_step}
