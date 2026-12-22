# Hexacopter Motion Control (HMC) Real-Time System

Term project for CMXE-443 Real-Time Systems Design, Fall 2026.

A real-time simulator for flying a hexacopter by hand. It solves the vehicle's
equations of motion with Euler and Runge-Kutta (RK4) methods and shows the
flight as a first-person view, refreshed every 50 ms.

**Status: planning.** Nothing is implemented yet; `main.py` is a placeholder.

- [Project plan](docs/PLAN.md): requirements, architecture, interfaces, work split, schedule
- [Mathematical model](docs/MODEL.md): equations, default parameters, corrections to the source

## Parts

| Part | Owner |
|---|---|
| Simulator and real-time core | Member A |
| Visualization | Member B |
| User interface, integration, packaging | Member C |
