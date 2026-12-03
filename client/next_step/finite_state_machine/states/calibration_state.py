"""Access the user's manually configured height during calibration."""

from ..state import State


class CalibrationState(State):
    def __init__(self, robot=None):
        super().__init__("calibration", robot)

    def enter(self):
        self.robot.stop()
        super().enter()

    def get_user_height(self):
        """Return the configured height in meters."""
        return self.measurements.person_height_m
