"""Run with python3 simulation/forward_lean.py. Edit the static inputs below."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "client"))
from next_step.posture_analysis.posture_score import forward_lean_score, posture_category


PERSON_HEIGHT_M = 1.80

# Frontal view. Each (x, y) pair is in [0, 1], with y increasing downward.
#                            Left shoulder   Right shoulder  Left hip      Right hip
# MediaPipe landmark IDs:    11              12              23            24
SCENARIOS = {
    "Standing upright":      ((0.60, 0.30), (0.40, 0.30), (0.56, 0.60), (0.44, 0.60)),
    "Moderate forward lean": ((0.60, 0.39), (0.40, 0.39), (0.56, 0.60), (0.44, 0.60)),
    "Deep forward lean":     ((0.60, 0.48), (0.40, 0.48), (0.56, 0.60), (0.44, 0.60)),
}


def main():
    print(f"Manual height: {PERSON_HEIGHT_M:.2f} m")
    for name, points in SCENARIOS.items():
        score = forward_lean_score(points, PERSON_HEIGHT_M)
        print(f"{name}: {score}/100 ({posture_category(score)})")


if __name__ == "__main__":
    main()
