"""Hexacopter Motion Control: start the program.

    python main.py

The setup screen comes first. Fly opens the flight window with the chosen
values; Back to setup returns with the same values. Closing the flight window
stops the simulator thread before the program ends.
"""

import sys

from PySide6.QtWidgets import QApplication

from hmc.flight_window import FlightWindow
from hmc.setup_screen import SetupScreen
from hmc.shared import Config

# Python lets a busy thread run for 5 ms before another may take over. With
# 1 ms, T1 waits less behind drawing (docs/SIMULATOR.md, Timing measurements).
SWITCH_INTERVAL = 0.001


class App:
    """Moves between the setup screen and the flight window."""

    def __init__(self, config=None):
        self.config = config or Config()
        self.setup = SetupScreen(self.config)
        self.setup.fly_requested.connect(self.fly)
        self.flight = None

    def show(self):
        self.setup.show()

    def fly(self, config):
        self.config = config
        self.flight = FlightWindow(config)
        self.flight.setup_requested.connect(self.back_to_setup)
        self.flight.show()
        self.setup.hide()

    def back_to_setup(self):
        # Show the setup screen first, so that closing the flight window does
        # not leave the program without a window, which would end it.
        self.setup.set_config(self.config)
        self.setup.show()
        flight, self.flight = self.flight, None
        if flight is not None:
            flight.close()
            flight.deleteLater()


def main(argv=None):
    sys.setswitchinterval(SWITCH_INTERVAL)
    app = QApplication(sys.argv if argv is None else argv)
    app.setApplicationName("Hexacopter Motion Control")
    hmc = App()
    hmc.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
