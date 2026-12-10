"""Place two footsteps on one line and observe entry into each floor zone."""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.footstep_trial import main, plan_steps, run_trial


SAME_LINE = (("left", 1), ("right", 1))


def run(bridge, sequence=SAME_LINE):
    """Print the original one-snapshot preview."""
    run_trial(bridge, sequence, preview=True)


if __name__ == "__main__":
    main(SAME_LINE)
