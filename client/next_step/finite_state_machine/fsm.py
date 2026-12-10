from .states.calibration_state import Calibration, POSTURE_CHECKING, REFERENCE_CAPTURE
from .states.laser_aiming_left_state import LaserAimingLeftState
from .states.laser_aiming_right_state import LaserAimingRightState
from .states.leg_reference_capture_state import LegReferenceCaptureState
from .states.user_follow_state import UserFollowState
from .states.posture_checking_state import PostureCheckingState
from .state import State

INITIAL = 0
USER_FOLLOW = 1
LASER_AIMING_LEFT = 3
LASER_AIMING_RIGHT = 4


class FiniteStateMachine:
    def __init__(self, robot, *, posture_only=False):
        self.robot = robot
        if posture_only:
            self.calibration = None
            self.states = {POSTURE_CHECKING: PostureCheckingState(robot)}
            self.current_state = self.states[POSTURE_CHECKING]
        else:
            self.calibration = Calibration(robot)
            self.states = {
                INITIAL: State("initial", robot),
                USER_FOLLOW: UserFollowState(robot),
                POSTURE_CHECKING: PostureCheckingState(robot, self.calibration),
                LASER_AIMING_LEFT: LaserAimingLeftState(robot, self.calibration),
                LASER_AIMING_RIGHT: LaserAimingRightState(robot, self.calibration),
                REFERENCE_CAPTURE: LegReferenceCaptureState(robot, self.calibration),
            }
            self.current_state = self.states[0]
        self.current_state.enter()

    def loop(self):
        """Run one cycle of the current state at the Robot.loop() frequency."""
        self.current_state.loop()

    def transition(self, new_state, *, call_exit=True):
        if new_state in self.states:
            print(f"Transitioning to state: {new_state}", flush=True)
            if call_exit:
                self.current_state.exit()
            self.current_state = self.states[new_state]
            self.current_state.enter()
        else:
            print(f"Invalid state transition to: {new_state}", flush=True)

    def get_states(self):
        return self.states

    def get_current_state(self):
        return self.current_state

    def close(self):
        try:
            self.current_state.exit()
        finally:
            if self.calibration is not None:
                self.calibration.close()

