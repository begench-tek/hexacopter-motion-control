# Hexacopter Motion Control (HMC) Real-Time System

Term project for CMXE-443 Real-Time Systems Design, Fall 2026.

A real-time simulator for flying a hexacopter by hand. It solves the vehicle's
equations of motion with Euler and Runge-Kutta (RK4) methods and shows the
flight as a first-person view, refreshed every 50 ms.

**Status:** the simulator, its real-time thread and the PID controller work and are
tested. The visualization and user interface are not started, so there is no
program to launch yet; `main.py` is a placeholder.

- [Project plan](docs/PLAN.md): requirements, architecture, interfaces, work split, schedule
- [Mathematical model](docs/MODEL.md): equations, default parameters, corrections to the source
- [Simulator guide](docs/SIMULATOR.md): how to use it from the GUI, timing, demo questions

## Development setup

    python -m venv .venv
    .venv\Scripts\activate            (Windows)
    source .venv/bin/activate         (Linux)
    pip install -r requirements-dev.txt

    python -m pytest                  run the tests
    python tools/watch.py             watch a scripted flight in the terminal
    python tools/plots.py --help      figures and timing measurements

## Parts

| Part | Owner |
|---|---|
| Simulator and real-time core | Member A |
| Visualization | Member B |
| User interface, integration, packaging | Member C |
