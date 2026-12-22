"""Figures and measurements for the report.

    python tools/plots.py integrators          Euler and RK4 error
    python tools/plots.py pid                  automatic controller response
    python tools/plots.py timing --seconds 60  T1 timing on this computer
    python tools/plots.py timing --load 20     same, with 20 ms of simulated
                                               drawing work every 50 ms

Figures and the timing log are written to figures/.
"""

import argparse
import math
import platform
import sys
import threading
import time
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from hmc.integrators import euler_step, rk4_step
from hmc.model import allocate, make_derivative
from hmc.shared import Command, Config, Params
from hmc.simulator import FlightCore, Simulator

OUT = ROOT / "figures"
# Black only, for the report: series differ by line style and marker.
INK, MUTED, GRID = "#000000", "#000000", "#dddddd"
SETPOINT = "#999999"

plt.rcParams.update({
    "font.size": 10, "text.color": INK, "axes.labelcolor": MUTED,
    "axes.edgecolor": GRID, "axes.titlesize": 11, "axes.titlelocation": "left",
    "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID,
    "grid.linewidth": 0.8, "xtick.color": MUTED, "ytick.color": MUTED,
    "lines.linewidth": 1.8, "lines.markersize": 7, "legend.frameon": False,
    "figure.constrained_layout.use": True, "savefig.dpi": 200,
})


def save(fig, name):
    OUT.mkdir(exist_ok=True)
    fig.savefig(OUT / name)
    print("saved", OUT / name)


def integrators():
    """Free tumbling at hover thrust for 2 s, compared with RK4 at 0.1 ms."""
    p = Params()
    f = make_derivative(allocate(p.m * p.g, (0, 0, 0), p), p)
    s0 = (0.0,) * 9 + (0.8, 0.6, 0.5)

    def fly(step, h):
        s = s0
        for _ in range(round(2 / h)):
            s = step(f, s, h)
        return s[:3]

    exact = fly(rk4_step, 1e-4)
    steps = [0.05, 0.02, 0.01, 0.005]
    fig, ax = plt.subplots(figsize=(6, 3.8))
    print("step ms     Euler, m       RK4, m")
    errors = [[math.dist(fly(step, h), exact) for h in steps]
              for step in (euler_step, rk4_step)]
    for h, e, r in zip(steps, *errors):
        print(f"{h * 1e3:7.0f} {e:12.2e} {r:12.2e}")
    for error, style, name in zip(errors, ("o-", "s--"),
                                  ("Euler, order 1", "RK4, order 4")):
        ax.loglog([h * 1e3 for h in steps], error, style, color=INK, label=name)
    ax.set_xticks([5, 10, 20, 50], ["5", "10", "20", "50"])
    ax.minorticks_off()
    ax.set(xlabel="Modelling step, ms", ylabel="Position error after 2 s, m",
           title="Integration error of Euler and RK4")
    ax.legend(loc="center right")
    save(fig, "integrators.png")


def pid():
    """AUTO: from hover at 10 m to 15 m and new angles."""
    core = FlightCore(Config())
    target = (15.0, 0.1, -0.1, 0.3)
    command = Command(0.0, auto=True, setpoint=target)
    t, rows = [], []
    core.apply(command)
    for i in range(round(15 / core.config.dt_control) + 1):
        t.append(i * core.config.dt_control)
        rows.append(core.s)
        core.advance()
        core.apply(command)

    fig, (top, bottom) = plt.subplots(2, 1, figsize=(6, 5), sharex=True)
    top.axhline(target[0], color=SETPOINT, linewidth=1)
    top.plot(t, [s[2] for s in rows], color=INK)
    top.set(ylabel="Altitude z, m", title="Altitude (gray: setpoint)")
    for i, (name, style) in enumerate((("roll", "-"), ("pitch", "--"),
                                       ("yaw", ":"))):
        bottom.axhline(math.degrees(target[1 + i]), color=SETPOINT, linewidth=1)
        values = [math.degrees(s[6 + i]) for s in rows]
        bottom.plot(t, values, style, color=INK, label=name)
        bottom.annotate(name, (t[-1], values[-1]), xytext=(4, 4),
                        textcoords="offset points", ha="right")
    bottom.set(xlabel="Time, s", ylabel="Angle, deg",
               title="Angles (gray: setpoints)")
    bottom.legend(loc="upper right", ncols=3, bbox_to_anchor=(1, 0.8))
    save(fig, "pid.png")
    peak = max(s[2] for s in rows)
    print(f"altitude: peak {peak:.2f} m, after 15 s {rows[-1][2]:.3f} m")


def fake_drawing(milliseconds, stop):
    """Stand-in for T2: pure Python work that competes for the interpreter."""
    while not stop.is_set():
        start = time.perf_counter()
        while time.perf_counter() - start < milliseconds / 1e3:
            pass
        time.sleep(max(0.0, 0.05 - (time.perf_counter() - start)))


def timing(seconds, load):
    sim = Simulator(Config())
    done = threading.Event()
    if load:
        threading.Thread(target=fake_drawing, args=(load, done), daemon=True).start()
    sim.start()
    time.sleep(seconds)
    sim.stop()
    done.set()

    name = f"timing_load{load:g}"
    sim.save_timing_log(OUT / f"{name}.csv")
    s = sim.timing_summary()
    print(f"{platform.system()} {platform.release()}, Python "
          f"{platform.python_version()}, drawing load {load:g} ms per 50 ms")
    print(f"period {s['period_ms']:g} ms, {s['releases']} releases, "
          f"{s['missed']} missed deadlines, {s['skipped']} skipped")
    for key in ("lateness", "execution", "response"):
        v = s[key]
        print(f"{key:10s} median {v['median']:.3f}  99% {v['p99']:.3f}  "
              f"max {v['max']:.3f} ms")

    timing_figure([(r[0], r[3] * 1e3) for r in sim.timing_rows()],
                  s["period_ms"], load, name)


def timing_figure(points, period, load, name):
    """Response time of every release; points are (time s, response ms)."""
    fig, ax = plt.subplots(figsize=(6, 3.4))
    ax.plot(*zip(*points), ".", color=INK, markersize=3)
    ax.axhline(period, color=INK, linewidth=1)
    ax.annotate(f"deadline {period:g} ms", (0, period), xytext=(0, 4),
                textcoords="offset points")
    ax.set_ylim(0, max(period * 1.15, 1.1 * max(y for _, y in points)))
    ax.set(xlabel="Time, s", ylabel="Response time, ms",
           title=f"T1: release to finish, {load:g} ms drawing load")
    save(fig, f"{name}.png")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("figure", choices=["integrators", "pid", "timing"])
    parser.add_argument("--seconds", type=float, default=60)
    parser.add_argument("--load", type=float, default=0)
    args = parser.parse_args()
    if args.figure == "timing":
        timing(args.seconds, args.load)
    else:
        {"integrators": integrators, "pid": pid}[args.figure]()
