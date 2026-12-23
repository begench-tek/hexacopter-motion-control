"""Watch the real-time simulator fly in the terminal, without the GUI.

    python tools/watch.py

A scripted flight of about 21 s: hover, climb, forward, right, left, then AUTO
with a mass change. x is forward, y is left, so moving right makes y smaller. One line is printed every 0.5 s.
"""

import math
import sys
import time
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from hmc.shared import Command, Config, hover_command
from hmc.simulator import Simulator

config = Config()
hover = hover_command(config.params)
auto = Command(hover.thrust, auto=True, setpoint=(12.0, 0.0, 0.0, 0.0))
heavy = replace(config.params, m=3.0)

# what to print, seconds, command, new vehicle parameters or None
SCRIPT = [
    ("HOVER: nothing should move", 2, hover, None),
    ("CLIMB: 10% more thrust, z and vz grow", 2, replace(hover, thrust=1.1 * hover.thrust), None),
    ("FORWARD: pitch torque, pitch and vx grow", 1, replace(hover, tau=(0, 0.01, 0)), None),
    ("AUTO: levels out, but keeps gliding forward (no air drag)", 2, auto, None),
    ("RIGHT: positive roll torque, roll grows, vy goes negative", 1, replace(hover, tau=(0.01, 0, 0)), None),
    ("LEFT: negative roll torque, roll changes sign, vy turns back", 2, replace(hover, tau=(-0.01, 0, 0)), None),
    ("AUTO: levels out and goes to z = 12 m", 5, auto, None),
    ("AUTO, mass now 3 kg: drops, then starts to recover", 6, auto, heavy),
]

sim = Simulator(config)
sim.start()
began = time.perf_counter()
try:
    for title, seconds, command, params in SCRIPT:
        print(f"\n{title}\n  real s   sim s      x m      y m     z m  vx m/s  vy m/s  vz m/s  roll deg  pitch deg  missed")
        sim.set_command(command)
        if params:
            sim.set_params(params)
        for _ in range(round(seconds / 0.5)):
            time.sleep(0.5)
            s = sim.get_state()
            print(f"{time.perf_counter() - began:8.2f}{s.t:8.2f}{s.pos[0]:9.2f}"
                  f"{s.pos[1]:9.2f}{s.pos[2]:8.2f}"
                  f"{s.vel[0]:8.2f}{s.vel[1]:8.2f}{s.vel[2]:8.2f}"
                  f"{math.degrees(s.angles[0]):10.1f}{math.degrees(s.angles[1]):11.1f}{s.missed:8d}")
            if s.status == "crashed":
                sys.exit(f"CRASHED: {s.message}")
finally:
    sim.stop()
print("\nFlight finished:", sim.get_state().status)
