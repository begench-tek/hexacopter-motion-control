"""The hexacopter simulator: flight computation and the real-time task T1."""

import csv
import math
import threading
import time
from collections import deque
from dataclasses import replace
from pathlib import Path

from .integrators import STEPS
from .model import allocate, make_derivative
from .pid import PID, manual_control
from .shared import Command, Config, Params, State, hover_command, validate

MAX_PITCH = math.radians(85)   # the model is singular at 90 deg
MAX_BACKLOG = 10               # periods; if later than this, skip releases
LOG_LENGTH = 200_000           # releases kept in memory (over 1 h at 20 ms)


class FlightCore:
    """The flight without any clock: advance() moves it one control step.

    Used by T1 in real time, and directly by tests and plots, which can then
    run faster than real time and give the same result every time.
    """

    def __init__(self, config: Config, controller_params=None):
        errors = validate(config)
        if errors:
            raise ValueError("; ".join(errors))
        self.config = config
        self.substeps = round(config.dt_control / config.dt_model)
        self._step = STEPS[config.method]
        # The vehicle can change in flight; the controller is not told, just as
        # a real one would not know that a load was attached.
        self.params = config.params
        self._controller_params = controller_params or config.params
        self._pid = PID(self._controller_params)
        self._auto = False
        self._n = 0
        self.crash = ""
        self.s = (*map(float, config.pos0), *map(float, config.vel0)) + (0.0,) * 6
        self.w2 = (0.0,) * 6
        self.apply(hover_command(config.params))

    def apply(self, command: Command):
        """Turn a command into rotor speeds, held until the next call."""
        if command.auto:
            if not self._auto:
                self._pid.reset()
            thrust, tau = self._pid(command.setpoint, self.s,
                                    self.config.dt_control)
        else:
            thrust, tau = manual_control(command, self.s, self._controller_params)
        self._auto = command.auto
        self.w2 = allocate(thrust, tau, self._controller_params)

    def advance(self):
        """Integrate one control step with the current rotor speeds."""
        if self.crash:
            return
        f = make_derivative(self.w2, self.params)
        for i in range(self.substeps):
            try:
                s = self._step(f, self.s, self.config.dt_model)
            except (OverflowError, ValueError):
                s = (math.nan,)
            if not all(map(math.isfinite, s)):
                self.crash = "The calculation diverged. Use a smaller modelling step."
                return
            self.s = s
            if s[2] <= 0:
                self.crash = "The hexacopter hit the ground."
            elif abs(s[7]) >= MAX_PITCH:
                self.crash = "Pitch came too close to 90 degrees."
            if self.crash:
                return
        self._n += 1

    def snapshot(self, status, missed=0, skipped=0) -> State:
        s = self.s
        return State(
            t=self._n * self.config.dt_control,
            pos=s[0:3], vel=s[3:6], angles=s[6:9], rates=s[9:12],
            rotors=tuple(math.sqrt(v) for v in self.w2),
            status="crashed" if self.crash else status,
            message=self.crash, params=self.params,
            missed=missed, skipped=skipped,
        )


class Simulator:
    """Runs a FlightCore in real time in its own thread, T1.

    start() always begins a new flight from the initial state, with a hover
    command. All methods may be called from the GUI thread.
    """

    def __init__(self, config: Config):
        self.config = config
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = None
        self._log = deque(maxlen=LOG_LENGTH)
        self._missed = 0
        self._skipped = 0
        self._params = config.params
        self._command = hover_command(config.params)
        self._state = FlightCore(config).snapshot("stopped")

    # --- called from the GUI thread ---

    def start(self):
        self.stop()
        core = FlightCore(self.config)
        self._stop.clear()
        self._log.clear()
        self._missed = 0
        self._skipped = 0
        self.set_params(self.config.params)
        self.set_command(hover_command(self.config.params))
        self._publish(core.snapshot("running"))
        self._thread = threading.Thread(target=self._run, args=(core,),
                                        name="T1", daemon=True)
        self._thread.start()

    def stop(self):
        """Stop T1 and wait for it to finish, at most about one period."""
        if self._thread is not None:
            self._stop.set()
            self._thread.join()
            self._thread = None

    def set_command(self, command: Command):
        with self._lock:
            self._command = command

    def set_params(self, params: Params):
        """Change the vehicle during the flight, until the next start().

        The controller keeps the parameters from the start of the flight.
        """
        errors = validate(replace(self.config, params=params))
        if errors:
            raise ValueError("; ".join(errors))
        with self._lock:
            self._params = params

    def get_state(self) -> State:
        with self._lock:
            return self._state

    # --- the real-time task ---

    def _snapshot(self, core, status):
        return core.snapshot(status, self._missed, self._skipped)

    def _publish(self, state):
        with self._lock:
            self._state = state

    def _run(self, core):
        try:
            self._loop(core)
        except Exception as error:
            core.crash = f"Internal error: {error}"
            self._publish(self._snapshot(core, "crashed"))
            raise

    def _loop(self, core):
        period = self.config.dt_control
        release = time.perf_counter() + period
        while True:
            # time.sleep, not Event.wait: on Windows it has a finer timer.
            delay = release - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            if self._stop.is_set():
                self._publish(self._snapshot(core, "stopped"))
                return

            start = time.perf_counter()
            core.advance()                    # the period that just ended
            if not core.crash:
                with self._lock:
                    command, core.params = self._command, self._params
                core.apply(command)           # rotor speeds for the next one
            self._publish(self._snapshot(core, "running"))
            finish = time.perf_counter()
            self._log.append((release, start, finish))
            if finish - release > period:
                self._missed += 1             # visible in the next State
            if core.crash:
                return

            # Absolute release times: a late release does not delay later ones.
            release += period
            behind = int((time.perf_counter() - release) / period)
            if behind > MAX_BACKLOG:
                # For example, the laptop was asleep. Do not replay the gap.
                self._skipped += behind
                release += behind * period

    # --- timing results, read after stop() ---

    def timing_rows(self):
        """One (time, lateness, execution, response) per release, seconds."""
        rows = list(self._log)
        if not rows:
            return []
        t0 = rows[0][0]
        return [(r - t0, s - r, f - s, f - r) for r, s, f in rows]

    def timing_summary(self):
        """Totals for the timing analysis. Times are in milliseconds."""
        rows = self.timing_rows()
        summary = {"period_ms": self.config.dt_control * 1e3,
                   "releases": len(rows), "skipped": self._skipped,
                   "missed": self._missed}
        for i, name in ((1, "lateness"), (2, "execution"), (3, "response")):
            values = sorted(r[i] * 1e3 for r in rows) or [0.0]
            summary[name] = {
                "median": values[len(values) // 2],
                "p99": values[min(int(len(values) * 0.99), len(values) - 1)],
                "max": values[-1],
            }
        return summary

    def save_timing_log(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["release_s", "lateness_ms", "execution_ms",
                             "response_ms", "missed"])
            for t, late, execution, response in self.timing_rows():
                writer.writerow([f"{t:.6f}", f"{late * 1e3:.4f}",
                                 f"{execution * 1e3:.4f}", f"{response * 1e3:.4f}",
                                 int(response > self.config.dt_control)])
