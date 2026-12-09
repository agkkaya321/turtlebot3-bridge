"""Preview three advancing floor placements from the same initial LiDAR pair."""

from pathlib import Path
import sys

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from next_step.lidar_footsteps_same_line import main


SUCCESSIVE = (("left", 1), ("right", 2), ("left", 3))


if __name__ == "__main__":
    main(SUCCESSIVE)
