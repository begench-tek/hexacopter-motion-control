# Hexacopter Motion Control (HMC) Real-Time System

Term project for CMXE-443 Real-Time Systems Design, Fall 2026.

A real-time simulator for flying a hexacopter by hand. It solves the vehicle's
equations of motion with Euler and Runge-Kutta (RK4) methods and shows the
flight as a first-person view, refreshed every 50 ms.

**Status:** the simulator, its real-time thread and the PID controller work and are
tested. The setup screen, flight window, keyboard control and `main.py` are in;
until `hmc/view.py` exists the flight window shows the state as text.

- [Project plan](docs/PLAN.md): requirements, architecture, interfaces, work split, schedule
- [Mathematical model](docs/MODEL.md): equations, default parameters, corrections to the source
- [Simulator guide](docs/SIMULATOR.md): how to use it from the GUI, timing, demo questions

## Development setup

    python -m venv .venv
    .venv\Scripts\activate            (Windows)
    source .venv/bin/activate         (Linux)
    pip install -r requirements-dev.txt

    python main.py                    start the program
    python -m pytest                  run the tests
    python tools/watch.py             watch a scripted flight in the terminal
    python tools/plots.py --help      figures and timing measurements

## Windows program

On Windows, with the virtual environment active:

    tools\build_exe.bat

This runs the tests, then PyInstaller with `hmc.spec`. The program is the whole
folder `dist\HMC`; start `HMC.exe` in it. Timing logs of each flight are written
to `logs` beside the program (or in the project folder when run from source).

## Keys

| Key | Manual mode | AUTO mode |
|---|---|---|
| W / S | more / less thrust | target altitude up / down |
| Space | hover thrust | |
| Up / Down | pitch forward / back | tilt target forward / back |
| Left / Right | roll left / right | tilt target left / right |
| A / D | yaw left / right | target yaw left / right |
| P | AUTO on | AUTO off |
| R | rate damping on / off | |
| Enter / Esc | Start / Stop | Start / Stop |

Switching AUTO on in flight holds the current altitude and heading; the target
can then be changed in the AUTO target fields.

## Parts

| Part | Owner |
|---|---|
| Simulator and real-time core | Member A |
| Visualization | Member B |
| User interface, integration, packaging | Member C |
