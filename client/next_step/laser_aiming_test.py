"""Timed laser test on an empty floor. Left and right refer to the person's feet.

Run with the bridge tunnel open, or add --dry-run to preview without a connection.
Set BRIDGE_URL if the tunnel uses a different port.
"""

import argparse
import math
import os
from pathlib import Path
import sys
import time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.finite_state_machine.states.laser_aiming_left_state import LaserAimingLeftState
from next_step.finite_state_machine.states.laser_aiming_right_state import LaserAimingRightState
from robot import BridgeClient


HOME_A, HOME_B = 8, 140  # ESP tilt and pan at geometric (0, 0).
A_DOWN = 1       # Assumed servo direction for downward pitch.
B_FOOT_LEFT = 1  # Assumed servo direction toward the person's left foot.
HOLD_SECONDS = 5


def servo_target(state):
    yaw, pitch = state.compute_next_step_angle()
    a = HOME_A - A_DOWN * round(math.degrees(pitch))
    b = HOME_B - B_FOOT_LEFT * round(math.degrees(yaw))
    if not (0 <= a <= 180 and 0 <= b <= 180):
        raise ValueError(f"Unreachable servo target A={a}, B={b}. Check the mount and axis directions.")
    return a, b


def move(bridge, label, a, b):
    print(f"{label}: A={a} deg, B={b} deg", flush=True)
    if bridge is None:
        return
    status = bridge.move_servo(a=a, b=b, wait=True)
    for axis, target in (("a", a), ("b", b)):
        feedback = status[axis]
        if not (feedback["ok"] and feedback["c"] == target and abs(feedback["p"] - target) <= 0.5):
            raise RuntimeError(f"Servo {axis.upper()} did not confirm {target} deg: {feedback}")


def run(bridge):
    left = servo_target(LaserAimingLeftState())
    right = servo_target(LaserAimingRightState())
    home = (HOME_A, HOME_B)
    move(bridge, "Initial home", *home)
    try:
        for label, target in (("Left foot", left), ("Home", home), ("Right foot", right)):
            move(bridge, label, *target)
            print(f"Hold for {HOLD_SECONDS} s", flush=True)
            if bridge is not None:
                time.sleep(HOLD_SECONDS)
    finally:
        move(bridge, "Final home", *home)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true", help="Print commands and skip all moves and waits.")
    args = parser.parse_args()
    bridge = None if args.dry_run else BridgeClient(os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"))
    try:
        run(bridge)
    except KeyboardInterrupt:
        sys.exit("Laser test interrupted.")
    except (OSError, RuntimeError, ValueError) as error:
        sys.exit(f"Laser test failed: {error}")
