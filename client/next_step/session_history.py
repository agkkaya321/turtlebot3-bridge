"""In-memory session statistics for NextStep walking sessions."""

from dataclasses import dataclass
from time import monotonic


@dataclass(frozen=True)
class StepRecord:
    """Measurements recorded for one confirmed footstep."""

    foot: str
    step_number: int
    gather: bool
    distance_m: float
    error_m: float
    duration_s: float


class SessionHistory:
    """Collect step statistics during a session and format a terminal summary."""

    def __init__(self, *, clock=monotonic):
        self._clock = clock
        self._started_at = clock()
        self.steps: list[StepRecord] = []

    def record_step(self, *, foot: str, step_number: int, gather: bool,
                    distance_m: float, error_m: float, duration_s: float) -> StepRecord:
        record = StepRecord(
            foot=foot,
            step_number=int(step_number),
            gather=bool(gather),
            distance_m=max(0.0, float(distance_m)),
            error_m=max(0.0, float(error_m)),
            duration_s=max(0.0, float(duration_s)),
        )
        self.steps.append(record)
        return record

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
    def average_step_time_s(self) -> float | None:
        if not self.steps:
            return None
        return sum(step.duration_s for step in self.steps) / len(self.steps)

    @property
    def elapsed_s(self) -> float:
        return max(0.0, self._clock() - self._started_at)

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

        lines = [
            "",
            "=== Session Summary ===",
            f"Steps completed : {self.step_count}",
            f"Distance walked : {self.total_distance_m:.2f} m",
            f"Laser accuracy  : {accuracy_line}",
            f"Avg step time   : {avg_time_line}",
            f"Session duration: {self.elapsed_s:.1f} s",
            "=======================",
        ]
        return "\n".join(lines)

    def print_summary(self) -> None:
        print(self.format_summary(), flush=True)
