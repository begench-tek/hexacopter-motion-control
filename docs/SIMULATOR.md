# Simulator and real-time core

Code: `hmc/shared.py`, `model.py`, `integrators.py`, `pid.py`, `simulator.py`.
The equations are in [MODEL.md](MODEL.md).

## Using it from the GUI (members B and C)

```python
from dataclasses import replace

from hmc.shared import Command, Config, hover_command, validate
from hmc.simulator import Simulator

errors = validate(config)        # [] if valid, otherwise messages for the user
sim = Simulator(config)          # raises ValueError if the config is invalid
sim.start()                      # new flight from the initial state, hovering
sim.set_command(Command(thrust=26.0, tau=(0.018, 0, 0)))
state = sim.get_state()          # newest State; quick, call it every frame
sim.set_params(replace(state.params, m=3.0))   # change the vehicle in flight
sim.stop()                       # always call it before closing the window
sim.save_timing_log("logs/t1.csv")
```

- `start()` resets the command to hover, so send commands after it.
- A command stays active until the next one. When a key is released, send a new
  command without that torque.
- `state.status` is `"stopped"`, `"running"` or `"crashed"`. After a crash, show
  `state.message` to the user.
- Show `state.missed` (deadlines missed) and the current `state.params` on screen.
- `set_params()` raises `ValueError` for bad values and lasts until the next
  `start()`. It changes the vehicle only: the controller, and the hover thrust from
  `hover_command(config.params)`, keep the original values. So a heavier vehicle
  sinks in manual mode; in AUTO it drops a little and the I term brings it back.
  AUTO can lift up to twice the original weight.
- With damping on, a constant torque leads to a constant rotation rate:
  `tau = 3.75 * I * rate`. For 1 rad/s use about 0.018 N m for roll and pitch and
  0.033 N m for yaw. Releasing the key stops the rotation; it does **not** level
  the vehicle.
- Hover thrust is 24.2 N with the default mass. It loses lift when tilted.
- Signs: positive pitch accelerates towards +x, positive roll towards -y, positive
  yaw turns counter-clockwise seen from above (at zero yaw).

## How T1 works

At each release, once per control step (20 ms by default):

1. integrate the period that has just ended, with the rotor speeds chosen at the
   previous release;
2. read the newest command and compute the rotor speeds for the next period
   (zero-order hold);
3. publish the state, and record release, start and finish times.

Release times are absolute (`release += period`), so delays do not accumulate.
After an overrun T1 runs the late releases immediately. If it is more than 10
periods behind, for example after the laptop slept, it skips them and counts them.

## Timing measurements

`python tools/plots.py timing --seconds 15 --load N`, where N is the simulated
drawing work in ms per 50 ms frame. Linux, Python 3.14, 750 releases each:

| Load | Lateness median | Lateness 99% | Response max | Missed deadlines |
|---|---|---|---|---|
| 0 ms | 0.17 ms | 0.31 ms | 0.87 ms | 0 |
| 20 ms | 0.22 ms | 5.41 ms | 5.85 ms | 0 |
| 40 ms | 5.13 ms | 5.39 ms | 5.61 ms | 0 |

The 5 ms comes from Python itself. Only one thread runs Python code at a time, and
a busy thread is asked to give way after 5 ms (`sys.getswitchinterval()`). With
that interval set to 1 ms, the median at 40 ms load fell from 5.2 to 1.3 ms.

**These are not the final numbers.** The report needs a run on Windows with the real
GUI. A single long call inside Qt could also hold T1 for more than 5 ms.

## Questions to be ready for

- **Hard or soft real-time?** Soft. A missed deadline makes the flight less smooth
  but harms nothing, and neither Windows nor Python guarantees timing.
- **Why 20 ms for control and 5 ms for modelling?** The controller needs one new
  value per control step; the integration needs smaller steps for accuracy. The
  PID was tested at control steps of 5, 20 and 50 ms.
- **Why a separate thread?** So that a slow frame delays T1 by a few milliseconds
  and not by the whole frame.
- **What does the lock protect?** One reference to the newest `State` and one to the
  newest `Command`. The vehicle
  parameters are shared the same way. It is held only for the assignment.
- **Why does Euler exist if RK4 is better?** The task asks for both. Euler is
  cheaper per step, but at 5 ms its error is 0.07 m where RK4's is 1e-10 m.
- **Why the integral term?** With a controller mass 10% too low, PD settles more
  than 0.2 m under the target, and PID reaches it.
- **Why limit the altitude error to 4 m?** With the full error, a long descent
  becomes faster than the thrust can brake.
