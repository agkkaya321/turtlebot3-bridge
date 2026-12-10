"""Observe three successive floor targets or move the servos through them with --project."""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from next_step.laser_aiming.footstep_trial import main

SUCCESSIVE = (("left", 1), ("right", 2), ("left", 3))

if __name__ == "__main__":
    main(SUCCESSIVE, require_clearance=False)
