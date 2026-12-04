from .states.calibration_state import (Calibration, RepositioningState, ReferenceCaptureState,
                                       LaserZeroingState, REPOSITIONING, REFERENCE_CAPTURE,
                                       LASER_ZEROING, POSTURE_CHECKING)
from .states.laser_aiming_left_state import LaserAimingLeftState
from .states.laser_aiming_right_state import LaserAimingRightState
from .states.user_follow_state import UserFollowState
from .states.posture_checking_state import PostureCheckingState
from .state import State

class FiniteStateMachine:
    def __init__(self, robot):
        self.robot = robot
        self.calibration = Calibration(robot)
        self.states = {
            0: State("initial", robot),
            1: UserFollowState(robot),
            POSTURE_CHECKING: PostureCheckingState(robot, self.calibration),
            3: LaserAimingLeftState(robot),
            4: LaserAimingRightState(robot),
            REPOSITIONING: RepositioningState("repositioning", robot, self.calibration),
            REFERENCE_CAPTURE: ReferenceCaptureState("reference_capture", robot, self.calibration),
            LASER_ZEROING: LaserZeroingState("laser_zeroing", robot, self.calibration),
        }
        self.current_state = self.states[0]
        self.current_state.enter()

    def loop(self):
        """Run one cycle of the current state at the Robot.loop() frequency."""
        self.current_state.loop()

    def transition(self, new_state):
        if new_state in self.states:
            if new_state == REFERENCE_CAPTURE and self.current_state is not self.states[REPOSITIONING]:
                raise ValueError("Reference capture requires repositioning first.")
            if new_state == LASER_ZEROING and self.calibration.reference is None:
                raise ValueError("Laser zeroing requires a captured reference.")
            if (new_state == POSTURE_CHECKING and self.calibration.detector is not None
                    and not self.calibration.simulated_zero):
                raise ValueError("Calibrated posture checking requires laser zero confirmation.")
            self.current_state.exit()
            if new_state not in (REPOSITIONING, REFERENCE_CAPTURE, LASER_ZEROING, POSTURE_CHECKING):
                self.calibration.close()
            self.current_state = self.states[new_state]
            self.current_state.enter()

    def get_current_state(self):
        return self.current_state

    def close(self):
        try:
            self.current_state.exit()
        finally:
            self.calibration.close()

