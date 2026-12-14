"""In-memory session statistics for NextStep walking sessions."""

from dataclasses import dataclass
from datetime import datetime, timezone
import math
from time import monotonic
import uuid

# Concentric sub-ellipse scale factors inside the outer foot-detection ellipse (normalized <= 1.0).
# Roughly equal-area rings (0.60 -> 36% area, 0.85 -> 36% area, 1.00 -> 28% area) sized for LiDAR shin offsets.
SUB_ELLIPSE_SCALES: tuple[float, float, float] = (0.60, 0.85, 1.0)

# Fixed precision tiers: every confirmed step lands in one of these three sub-ellipses (never missed).
PRECISION_TIERS: tuple[tuple[str, float, float], ...] = (
    ("Perfect", SUB_ELLIPSE_SCALES[0], 100.0),
    ("Good", SUB_ELLIPSE_SCALES[1], 75.0),
    ("OK", SUB_ELLIPSE_SCALES[2], 50.0),
)


def classify_step_precision(normalized_distance: float) -> tuple[str, float]:
    """Map normalized ellipse distance from center to (tier_label, score_pct).

    Because steps have no timeout and must be completed inside the outer ellipse,
    every confirmed step receives Perfect (100%), Good (75%) or OK (50%).
    """
    if isinstance(normalized_distance, bool) or not math.isfinite(normalized_distance) or normalized_distance < 0.0:
        raise ValueError("Normalized distance must be finite and nonnegative.")
    for tier, max_scale, score_pct in PRECISION_TIERS:
        if normalized_distance <= max_scale:
            return tier, score_pct
    return PRECISION_TIERS[-1][0], PRECISION_TIERS[-1][2]


@dataclass(frozen=True)
class StepRecord:
    """Measurements recorded for one confirmed footstep."""

    foot: str
    step_number: int
    gather: bool
    distance_m: float
    error_m: float
    duration_s: float
    normalized_distance: float | None = None
    precision_tier: str | None = None
    precision_score_pct: float | None = None


class SessionHistory:
    """Collect step and posture statistics during a session and format a terminal summary."""

    def __init__(self, *, clock=monotonic, session_id: str | None = None,
                 started_at_iso: str | None = None, on_change=None):
        self._clock = clock
        self._started_at = clock()
        now_utc = datetime.now(timezone.utc)
        self.started_at_iso = started_at_iso or now_utc.isoformat(timespec="seconds")
        self.session_id = session_id or f"{now_utc.strftime('%Y%m%dT%H%M%SZ')}-{uuid.uuid4().hex[:6]}"
        self._on_change = on_change
        self.steps: list[StepRecord] = []
        self.posture_scores: list[float] = []

    def _notify_change(self) -> None:
        if self._on_change is not None:
            self._on_change(self)

    def record_step(self, *, foot: str, step_number: int, gather: bool,
                    distance_m: float, error_m: float, duration_s: float,
                    normalized_distance: float | None = None) -> StepRecord:
        norm = None
        tier = None
        score_pct = None
        if normalized_distance is not None:
            norm = float(normalized_distance)
            tier, score_pct = classify_step_precision(norm)
        record = StepRecord(
            foot=foot,
            step_number=int(step_number),
            gather=bool(gather),
            distance_m=max(0.0, float(distance_m)),
            error_m=max(0.0, float(error_m)),
            duration_s=max(0.0, float(duration_s)),
            normalized_distance=norm,
            precision_tier=tier,
            precision_score_pct=score_pct,
        )
        self.steps.append(record)
        self._notify_change()
        return record

    def record_posture_score(self, score: float) -> float:
        """Record one 0-100 posture score sample for the session average."""
        if isinstance(score, bool) or not math.isfinite(score) or not 0.0 <= float(score) <= 100.0:
            raise ValueError("Posture score must be a finite number between 0 and 100.")
        value = float(score)
        self.posture_scores.append(value)
        self._notify_change()
        return value

    @property
    def step_count(self) -> int:
        return len(self.steps)

    @property
    def total_distance_m(self) -> float:
        return sum(step.distance_m for step in self.steps)

    @property
    def average_error_m(self) -> float | None:
        if not self.steps:
            return None
        return sum(step.error_m for step in self.steps) / len(self.steps)

    @property
    def step_precision_counts(self) -> dict[str, int]:
        counts = {tier: 0 for tier, _, _ in PRECISION_TIERS}
        for step in self.steps:
            if step.precision_tier in counts:
                counts[step.precision_tier] += 1
        return counts

    @property
    def average_step_precision_pct(self) -> float | None:
        scored = [step.precision_score_pct for step in self.steps if step.precision_score_pct is not None]
        if not scored:
            return None
        return sum(scored) / len(scored)

    @property
    def posture_sample_count(self) -> int:
        return len(self.posture_scores)

    @property
    def average_posture_score(self) -> float | None:
        if not self.posture_scores:
            return None
        return sum(self.posture_scores) / len(self.posture_scores)

    @property
    def average_step_time_s(self) -> float | None:
        if not self.steps:
            return None
        return sum(step.duration_s for step in self.steps) / len(self.steps)

    @property
    def elapsed_s(self) -> float:
        return max(0.0, self._clock() - self._started_at)

    def to_dict(self, *, live: bool = False) -> dict:
        """Return a JSON-serializable snapshot of this session's metrics."""
        avg_error = self.average_error_m
        avg_precision = self.average_step_precision_pct
        avg_posture = self.average_posture_score
        avg_step_time = self.average_step_time_s
        return {
            "id": self.session_id,
            "started_at": self.started_at_iso,
            "live": bool(live),
            "step_count": self.step_count,
            "total_distance_m": round(self.total_distance_m, 4),
            "average_error_m": None if avg_error is None else round(avg_error, 4),
            "min_error_m": None if not self.steps else round(min(step.error_m for step in self.steps), 4),
            "max_error_m": None if not self.steps else round(max(step.error_m for step in self.steps), 4),
            "average_step_precision_pct": None if avg_precision is None else round(avg_precision, 2),
            "precision_counts": self.step_precision_counts,
            "average_posture_score": None if avg_posture is None else round(avg_posture, 2),
            "posture_sample_count": self.posture_sample_count,
            "average_step_time_s": None if avg_step_time is None else round(avg_step_time, 3),
            "duration_s": round(self.elapsed_s, 2),
            "steps": [
                {
                    "foot": step.foot,
                    "step_number": step.step_number,
                    "gather": step.gather,
                    "distance_m": round(step.distance_m, 4),
                    "error_m": round(step.error_m, 4),
                    "duration_s": round(step.duration_s, 3),
                    "normalized_distance": (
                        None if step.normalized_distance is None else round(step.normalized_distance, 4)
                    ),
                    "precision_tier": step.precision_tier,
                    "precision_score_pct": step.precision_score_pct,
                }
                for step in self.steps
            ],
        }

    def format_summary(self) -> str:
        if self.steps:
            avg_err_cm = self.average_error_m * 100.0
            min_err_cm = min(step.error_m for step in self.steps) * 100.0
            max_err_cm = max(step.error_m for step in self.steps) * 100.0
            accuracy_line = f"{avg_err_cm:.1f} cm avg offset (min {min_err_cm:.1f} cm, max {max_err_cm:.1f} cm)"
            avg_time_line = f"{self.average_step_time_s:.2f} s"
        else:
            accuracy_line = "N/A"
            avg_time_line = "N/A"

        avg_precision = self.average_step_precision_pct
        if avg_precision is not None:
            counts = self.step_precision_counts
            precision_line = (
                f"{avg_precision:.1f}% "
                f"({counts['Perfect']} Perfect, {counts['Good']} Good, {counts['OK']} OK)"
            )
        else:
            precision_line = "N/A"

        avg_posture = self.average_posture_score
        if avg_posture is not None:
            sample_label = "sample" if self.posture_sample_count == 1 else "samples"
            posture_line = f"{avg_posture:.1f}/100 ({self.posture_sample_count} {sample_label})"
        else:
            posture_line = "N/A"

        lines = [
            "",
            "=== Session Summary ===",
            f"Steps completed : {self.step_count}",
            f"Distance walked : {self.total_distance_m:.2f} m",
            f"Laser accuracy  : {accuracy_line}",
            f"Step precision  : {precision_line}",
            f"Posture score   : {posture_line}",
            f"Avg step time   : {avg_time_line}",
            f"Session duration: {self.elapsed_s:.1f} s",
            "=======================",
        ]
        return "\n".join(lines)

    def print_summary(self) -> None:
        print(self.format_summary(), flush=True)
