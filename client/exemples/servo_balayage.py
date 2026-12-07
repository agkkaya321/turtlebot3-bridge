"""Sweep both ESP32 servos 0 -> 180 -> 0 in 30° steps. The robot does not drive.

    python3 client/exemples/servo_balayage.py            # waits for the robot to be ready
    python3 client/exemples/servo_balayage.py --dry-run  # no ROS needed; servos still move
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from client.tb3 import Robot

ANGLES = list(range(0, 181, 30)) + list(range(150, -1, -30))   # 0, 30 … 180 … 30, 0


class Balayage(Robot):
    def setup(self):
        self.log("servos:", self.servo())
        self.servo_bouger(a=ANGLES[0], b=ANGLES[0])   # in setup(): waits for arrival
        self.step = 1

    def loop(self):
        if not self.every(0.2):          # read the ESP state 5 times per second
            return
        etat = self.servo()
        if not (etat["a"]["ok"] and etat["b"]["ok"]):
            return                       # still moving
        if self.step == len(ANGLES):
            self.log("sweep done")
            self.finish()
            return
        angle = ANGLES[self.step]
        self.servo_bouger(a=angle, b=angle)   # in loop(): sent without waiting
        self.log(f"servos -> {angle}°")
        self.step += 1


if __name__ == "__main__":
    Balayage.main()
