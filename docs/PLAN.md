# Project plan

Deadline: **Monday, 28 December 2026, 14:30**, on Teams, before the presentation
starts. The task sheet says 09:00; the Teams assignment is the one that says
14:30. Our target, the evening of 27 December, meets both.

Presentation: **the same day, 14:30-16:20, room CMPE230**. Live demo, all members
must attend, and each member is questioned and graded individually.

The project is 20% of the course grade. Late: -10% per working day, at most -50%.
Bonus for an automatic controller: +10%.

## 1. Requirements

| # | Requirement from the task | Owner |
|---|---|---|
| R1 | Simulator using the model of [1], Chapter 3 | A |
| R2 | Both Euler and Runge-Kutta, selectable | A |
| R3 | Parameters editable, defaults from [1] Table 2 | C (screen), A (values) |
| R4 | Setup: length, mass, initial position and velocity, modelling step, control step | C |
| R5 | Start/stop button; manual flight control | C |
| R6 | FPV scene that changes with the flight: earth, sky, clouds | B |
| R7 | Vehicle image matching its current state | B |
| R8 | Table of the last 10 positions and velocities | B |
| R9 | Current system parameters on screen | B |
| R10 | Screen refresh about every 0.05 s | B |
| R11 | Motion not limited by the window: the world has no edges | B |
| R12 | Bonus (+10%): automatic controller, [1] Chapter 4 | A |
| R13 | Report with all required sections | all |
| R14 | One zip, `CMSE443-Group18-Submission.zip` (contents in section 10) | C |
| R15 | Live demo and individual questions | all |
| R16 | Change parameters (at least mass) during the flight, with a visible effect | A (simulator, done), C (control) |
| R17 | Missed deadlines counted and shown on screen | A (counter, done), B (display) |
| R18 | 5-10 slides, every member presents a part | all |

## 2. Architecture

One process, two periodic tasks, two small shared objects.

    keyboard / buttons (C)
            |  Command
            v
    +----------------+    State snapshot    +---------------------+
    | T1 simulator   | -------------------> | T2 frame loop       |
    | thread (A)     |                      | GUI thread (B)      |
    | period 20 ms   |                      | period 50 ms        |
    +----------------+                      +---------------------+
            |                                         |
            +-------------> timing logs <-------------+

| Task | Period = deadline | Work per release |
|---|---|---|
| T1 | control step, default 20 ms | read command, compute rotor speeds, integrate (control step / modelling step) times, publish state |
| T2 | 50 ms | read latest state, draw FPV, flight data, vehicle, table, parameters |

- Modelling step default is 5 ms. The control step must be a whole multiple of it;
  the setup screen rejects anything else.
- T1 releases on **absolute** times (`next += period`), so lateness does not add up.
- Shared data are immutable objects swapped under a short lock. T2 never holds
  the lock while drawing, so drawing cannot block T1 on it.
- Key events are handled by the GUI thread and only update the `Command`.
- T1 logs release time, start, finish and missed deadlines. T2 logs frame times.
- This is a **soft** real-time system: desktop Windows and Python's global
  interpreter lock give no guarantees. The report should say so and show the
  measured lateness.

Prototype figures on one Linux machine, no GUI running: one RK4 step takes about
9 us; wake-up lateness over 1000 releases of 5 ms was 0.19 ms median, 0.40 ms
maximum. Repeat on Windows with the full program before quoting any of this.

## 3. Interfaces

Agreed first, so that all three can work in parallel. Changes need everyone's OK.

The types `Params`, `Config`, `Command` and `State` are defined in
`hmc/shared.py`, which is the reference. How to use the simulator is described in
[SIMULATOR.md](SIMULATOR.md).

```python
# hmc/simulator.py (A), done
class Simulator:
    def __init__(self, config: Config): ...
    def start(self) -> None: ...
    def stop(self) -> None: ...
    def set_command(self, c: Command) -> None: ...
    def set_params(self, p: Params) -> None: ...   # during the flight
    def get_state(self) -> State: ...

# hmc/view.py (B)
class FlightView(QWidget):
    def __init__(self, get_state, config: Config): ...
```

Units are SI and radians everywhere; convert to degrees only when drawing.
The real simulator is ready, so B and C can use it directly and no fake one is
needed.

## 4. Files

    main.py               C   starts the program
    hmc/shared.py         A   the types above
    hmc/model.py          A   equations of motion, rotor allocation
    hmc/integrators.py    A   euler_step, rk4_step
    hmc/simulator.py      A   T1 thread, timing log
    hmc/pid.py            A   bonus controller
    hmc/fpv.py            B   sky, ground, clouds, horizon
    hmc/view.py           B   flight data, vehicle image, table, parameters, T2
    hmc/setup_screen.py   C   parameter form and validation
    hmc/flight_window.py  C   buttons and keyboard
    tools/plots.py        A   timing and Euler/RK4 plots
    tests/                all

## 5. Design decisions

Decisions 1 and 2 were confirmed on 22 December.

1. **Python with PySide6 (Qt).** Forms, tables, buttons, a frame timer and 2D
   drawing come in one library, and PyInstaller can package it. The cost is a
   large executable. The FPV scene is a perspective projection drawn with
   `QPainter`.
2. **Manual control commands thrust and torques.** Keys change the `Command`, and
   (48) turns it into rotor speeds. Pure torque control is very hard to fly by
   hand, because the vehicle keeps rotating after the key is released. So manual
   mode also has a rate-damping switch, on by default, with the D gains of [1]
   Table 3. The report must state this openly.
3. **The bonus is a separate AUTO mode** that holds altitude and angles. The gains
   of [1] Table 3 (a PD controller) are the starting point: in the prototype they
   reached z = 5 m and angles (0.1, -0.1, 0.3) rad within 10 s at control steps of
   5, 20 and 50 ms. The integral term is our addition.
4. **Endless world.** Ground grid and clouds are generated around the current
   position, so there is no edge to reach.
5. **Ground contact** at z = 0 and pitch near 90 deg end the flight as "crashed".

Suggested keys: `W/S` thrust, arrows roll and pitch, `A/D` yaw, `Space` hover
thrust, `P` AUTO on/off, `Esc` stop.

## 6. Work split

**Member A, simulator and real-time core.** Model, Euler and RK4, T1 and its
timing, logs and plots, PID bonus.
Report: task definition, mathematical model, timing analysis.

**Member B, visualization.** FPV renderer, on-screen flight data, vehicle image,
last-10 table, parameter panel, T2 frame loop.
Report: conceptual design diagram, screenshots.

**Member C, user interface, integration, packaging.** Setup screen, flight window
buttons, keyboard, `main.py`, the Windows `.exe`, the zip.
Report: introduction with responsibilities, user instructions, compiling the
testing chapter.

**Not assigned yet:** title page, description of the program implementation (each
member could write their own modules), conclusion, references, source appendix.

**Everyone** must be able to explain the whole system at the demo.

## 7. Schedule

| Date | A | B | C | Done when |
|---|---|---|---|---|
| Tue 22 Dec | `shared.py`, model | empty `FlightView` | repo set up, trial `.exe` of an empty Qt window | interfaces agreed |
| Wed 23 Dec | Euler, RK4, tests | sky, ground, horizon | setup screen | model passes the tests below |
| Thu 24 Dec | T1 thread, logs | flight data, table, vehicle | flight window, keyboard | **first flight with the real simulator** |
| Fri 25 Dec | PID, plots | clouds, parameter panel | integration, `.exe` | every requirement works |
| Sat 26 Dec | Windows timing run | fixes, screenshots | `.exe` on a clean PC | **feature freeze** |
| Sun 27 Dec | report, slides, rehearsal | report, slides, rehearsal | report, slides, zip, rehearsal | uploaded in the evening |
| Mon 28 Dec | demo | demo | demo | morning: check the demo laptop; 14:30 CMPE230 |

If we fall behind, cut in this order: PID integral term, clouds detail, vehicle
image detail. Do not cut the Windows `.exe` or the timing logs.

## 8. Tests

| Test | Expected |
|---|---|
| Hover: all rotors at 1163.7 rad/s | position stays constant |
| Free fall: rotors off | `z = z0 - g t^2 / 2` |
| Allocation (48), then (31) | returns the requested T and torques |
| Single-axis torque | constant angular acceleration `tau / I` |
| Euler and RK4 at several steps | error orders 1 and 4 |
| T1 timing, GUI running, 5 min | lateness and missed deadlines reported |
| T2 timing, 5 min | mean frame period about 50 ms |
| Invalid setup values | rejected with a message, no crash |
| Start, stop, start again | no leftover thread, state reset |
| `.exe` on a PC without Python | runs |

## 9. Risks

| Risk | Response |
|---|---|
| `.exe` problems found on the last day | build one on day 1, and again after each integration |
| Slow drawing delays T1 through the interpreter lock | measure early; keep frames well under 50 ms; reduce scene detail |
| Manual flight too hard to demonstrate | rate damping, hover key, AUTO mode |
| Demo laptop or `.exe` fails on the day | bring a second laptop with the program tested, plus the zip on a USB stick |
| A member cannot answer about another part | on 27 Dec each member explains their part to the other two |
| Report left to the end | each member writes their section as the part is finished |

## 10. Submission checklist

Only **one** member uploads. File name: `CMSE443-Group18-Submission.zip`.

- [ ] Report, with these sections:
  - [ ] Title: department, course, assignment, names and IDs, semester, year
  - [ ] Introduction, stating each member's responsibilities
  - [ ] Task definition
  - [ ] Conceptual design
  - [ ] Program implementation
  - [ ] Testing, with screenshots
  - [ ] User instructions
  - [ ] Conclusion
  - [ ] References
  - [ ] Appendix: source code
- [ ] Source code
- [ ] Windows executable, libraries and any files needed to install and run
- [ ] User's guide: how to install and run
- [ ] Zip downloaded back from Teams, unpacked on another PC, program starts

## 11. Demo

About 20 minutes per group, all members present when the group is called. Graded
out of 100, separately from the report; the bonus can raise it to 110.

| Part | Points | Prepared by |
|---|---|---|
| Simulator | 20 | A |
| Real-time timing: about 50 ms refresh, separate time steps, no missed deadlines, protected data | 25 | A, B |
| Visualization | 15 | B |
| User interface | 10 | C |
| Slides, individual, 3-5 min | 5 | all |
| Code explanation, individual | 10 | all |
| Questions, individual, up to 3 | 15 | all |
| Bonus: automatic controller | +10 | A |

**Slides (8, about 30 s each):** title and roles (C); task and architecture (C);
model (A); Euler and RK4 (A); T1 timing and shared data (A); FPV and table (B);
controls and setup (C); results and limits (B).

**Live demo:**

1. Start with the defaults, fly by hand: climb, forward, turn, stop.
2. Hover, then change the mass to 3 kg in flight: the vehicle sinks.
3. The same in AUTO: it drops a little, then returns to its altitude.
4. AUTO with both time steps at 0.5 s, to z = 15 m and yaw 0.5 rad: Euler crashes,
   RK4 settles.
5. Point at the missed-deadline counter and the frame rate.

## References

Numbering follows the task sheet.

- [1] K. Singh, *Modelling and Controls of a Hexacopter*, Texas A&M University-Kingsville, 2018.
- [2] V. Artale, C. Milazzo, A. Ricciardello, "Mathematical Modeling of Hexacopter," *Applied Mathematical Sciences* 7(97), 4805-4811, 2013.
- [3] A. Alaimo, V. Artale, C. Milazzo, A. Ricciardello, "Mathematical Modeling and Control of a Hexacopter," ICUAS, 2013.
- [4] K. V. Rao, A. T. Mathew, "Dynamic modeling and control of a hexacopter using PID and back stepping controllers," EPSCICON, 2018.
- [5] T. Bresciani, *Modelling, Identification and Control of a Quadrotor Helicopter*, Master's thesis, Lund, 2008.
- [6] Z. Benic, P. Piljek, D. Kotarski, "Mathematical Modelling of Unmanned Aerial Vehicles with Four Rotors," *Interdisciplinary Description of Complex Systems* 14(1), 88-100, 2016.
