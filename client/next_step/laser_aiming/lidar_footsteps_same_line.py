"""Observe two same-line floor targets or move the servos through them with --project."""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from next_step.laser_aiming.footstep_trial import main, plan_steps, run_trial


SAME_LINE = (("left", 1), ("right", 1))


def run(bridge, sequence=SAME_LINE):
    """Print the original one-snapshot preview."""
    run_trial(bridge, sequence, preview=True)


if __name__ == "__main__":
    main(SAME_LINE, require_clearance=False)
