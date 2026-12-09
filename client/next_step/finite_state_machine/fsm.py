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
            3: LaserAimingLeftState(robot, self.calibration),
            4: LaserAimingRightState(robot, self.calibration),
            5: RepositioningState("repositioning", robot, self.calibration),
            6: ReferenceCaptureState("reference_capture", robot, self.calibration),
            7: LaserZeroingState("laser_zeroing", robot),
        }
        self.current_state = self.states[0]
        self.current_state.enter()

    def loop(self):
        """Run one cycle of the current state at the Robot.loop() frequency."""
        self.current_state.loop()

    def transition(self, new_state):
        if new_state in self.states:
            print(f"Transitioning to state: {new_state}")
            self.current_state = self.states[new_state]
            self.current_state.enter()
        else:
            print(f"Invalid state transition to: {new_state}")

    def get_states(self):
        return self.states

    def get_current_state(self):
        return self.current_state

    def close(self):
        try:
            self.current_state.exit()
        finally:
            self.calibration.close()

