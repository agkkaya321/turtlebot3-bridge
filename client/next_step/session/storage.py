"""Local JSON persistence and dashboard aggregation for NextStep sessions.

All session files live under the git-ignored ``.local/`` directory on the host
computer so nothing is stored on the robot and no personal data is committed.
"""

from datetime import datetime, timedelta, timezone
import json
import os
from pathlib import Path
import tempfile
import time

from .history import PRECISION_TIERS, SessionHistory

DEFAULT_STORAGE_DIR = Path(__file__).resolve().parents[3] / ".local"
DEFAULT_SESSIONS_PATH = DEFAULT_STORAGE_DIR / "sessions.json"
DEFAULT_LIVE_PATH = DEFAULT_STORAGE_DIR / "live_session.json"
DEFAULT_LIVE_MAX_AGE_S = 15.0


def _atomic_write_json(path: Path, payload) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(payload, handle, indent=2, allow_nan=False)
            handle.write("\n")
        os.replace(tmp_name, path)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise


def load_sessions(path: Path | str = DEFAULT_SESSIONS_PATH) -> list[dict]:
    """Load saved completed sessions from disk, returning an empty list if absent."""
    path = Path(path)
    if not path.is_file():
        return []
    try:
        raw = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return []
    if isinstance(raw, dict):
        items = raw.get("sessions", [])
    elif isinstance(raw, list):
        items = raw
    else:
        return []
    return [dict(item, live=False) for item in items if isinstance(item, dict)]


def save_session(history: SessionHistory, *, path: Path | str = DEFAULT_SESSIONS_PATH) -> dict | None:
    """Persist a completed session if it recorded at least one step or posture sample."""
    if history.step_count == 0 and history.posture_sample_count == 0:
        return None
    record = history.to_dict(live=False)
    sessions = load_sessions(path)
    replaced = False
    for index, existing in enumerate(sessions):
        if existing.get("id") == record["id"]:
            sessions[index] = record
            replaced = True
            break
    if not replaced:
        sessions.append(record)
    _atomic_write_json(Path(path), {"version": 1, "sessions": sessions})
    return record


def write_live_session(history: SessionHistory, *, path: Path | str = DEFAULT_LIVE_PATH,
                       now: float | None = None) -> dict:
    """Write a live session snapshot for the local health dashboard."""
    record = history.to_dict(live=True)
    record["updated_at"] = time.time() if now is None else float(now)
    _atomic_write_json(Path(path), record)
    return record


def clear_live_session(*, path: Path | str = DEFAULT_LIVE_PATH) -> None:
    """Remove the active live session snapshot once a session ends."""
    try:
        Path(path).unlink()
    except FileNotFoundError:
        pass


def load_live_session(path: Path | str = DEFAULT_LIVE_PATH, *,
                      max_age_s: float = DEFAULT_LIVE_MAX_AGE_S,
                      now: float | None = None) -> dict | None:
    """Return the active live session snapshot if present and fresh."""
    path = Path(path)
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    updated_at = data.get("updated_at")
    current = time.time() if now is None else float(now)
    if isinstance(updated_at, (int, float)) and current - float(updated_at) > max_age_s:
        return None
    result = dict(data)
    result["live"] = True
    return result


def build_dashboard_payload(sessions: list[dict], live_session: dict | None = None,
                            *, preview: bool = False, now: float | None = None) -> dict:
    """Aggregate completed sessions and an optional live session for the Health UI."""
    combined = [dict(item, live=False) for item in sessions if isinstance(item, dict)]
    live_clean = None
    if isinstance(live_session, dict):
        live_clean = dict(live_session, live=True)
        live_id = live_clean.get("id")
        combined = [item for item in combined if live_id is None or item.get("id") != live_id]
        combined.append(live_clean)

    total_sessions = len(combined)
    total_steps = sum(int(item.get("step_count") or 0) for item in combined)
    total_distance_m = sum(float(item.get("total_distance_m") or 0.0) for item in combined)
    avg_steps = (total_steps / total_sessions) if total_sessions else 0.0

    tier_scores = {tier: score for tier, _, score in PRECISION_TIERS}
    overall_counts = {tier: 0 for tier, _, _ in PRECISION_TIERS}
    precision_weighted_sum = 0.0
    precision_weight = 0

    posture_weighted_sum = 0.0
    posture_weight = 0

    for item in combined:
        counts = item.get("precision_counts")
        if isinstance(counts, dict):
            item_scored = 0
            for tier, score in tier_scores.items():
                count = int(counts.get(tier) or 0)
                if count > 0:
                    overall_counts[tier] += count
                    precision_weighted_sum += count * score
                    precision_weight += count
                    item_scored += count
            if item_scored == 0 and isinstance(item.get("average_step_precision_pct"), (int, float)):
                weight = max(1, int(item.get("step_count") or 1))
                precision_weighted_sum += float(item["average_step_precision_pct"]) * weight
                precision_weight += weight
        elif isinstance(item.get("average_step_precision_pct"), (int, float)):
            weight = max(1, int(item.get("step_count") or 1))
            precision_weighted_sum += float(item["average_step_precision_pct"]) * weight
            precision_weight += weight

        avg_posture = item.get("average_posture_score")
        if isinstance(avg_posture, (int, float)):
            sample_count = int(item.get("posture_sample_count") or 1)
            weight = max(1, sample_count)
            posture_weighted_sum += float(avg_posture) * weight
            posture_weight += weight

    overall_precision_pct = (
        round(precision_weighted_sum / precision_weight, 1) if precision_weight > 0 else None
    )
    overall_posture_score = (
        round(posture_weighted_sum / posture_weight, 1) if posture_weight > 0 else None
    )

    return {
        "updated_at": time.time() if now is None else float(now),
        "preview": bool(preview),
        "live_active": live_clean is not None,
        "live_session": live_clean,
        "summary": {
            "total_sessions": total_sessions,
            "total_steps": total_steps,
            "total_distance_m": round(total_distance_m, 2),
            "average_steps_per_session": round(avg_steps, 1),
            "overall_precision_pct": overall_precision_pct,
            "overall_precision_counts": overall_counts,
            "overall_posture_score": overall_posture_score,
        },
        "sessions": combined,
    }


def preview_sessions(now: datetime | None = None) -> tuple[list[dict], dict]:
    """Generate realistic offline sample sessions (plus a live session) for UI preview mode."""
    anchor = (now or datetime.now(timezone.utc)).replace(microsecond=0)
    samples = [
        (-5, 12, 2.25, 0.072, 0.025, 0.135, {"Perfect": 4, "Good": 5, "OK": 3}, 76.4, 28, 2.35, 38.0),
        (-4, 16, 3.00, 0.064, 0.020, 0.118, {"Perfect": 7, "Good": 6, "OK": 3}, 80.2, 34, 2.18, 46.5),
        (-3, 20, 3.75, 0.055, 0.016, 0.104, {"Perfect": 10, "Good": 7, "OK": 3}, 83.5, 42, 2.04, 54.0),
        (-2, 16, 3.00, 0.049, 0.015, 0.095, {"Perfect": 9, "Good": 5, "OK": 2}, 86.1, 36, 1.92, 42.0),
        (-1, 24, 4.50, 0.043, 0.012, 0.088, {"Perfect": 15, "Good": 7, "OK": 2}, 88.8, 50, 1.84, 58.5),
    ]
    tier_scores = {tier: score for tier, _, score in PRECISION_TIERS}
    completed = []
    for index, (day_offset, steps, dist, avg_e, min_e, max_e, counts, posture, p_count, avg_t, dur) in enumerate(samples, 1):
        ts = anchor + timedelta(days=day_offset, hours=-2)
        scored = sum(counts.values())
        precision_pct = round(sum(counts[t] * tier_scores[t] for t in counts) / scored, 2)
        completed.append({
            "id": f"preview-{index}",
            "started_at": ts.isoformat(timespec="seconds"),
            "live": False,
            "step_count": steps,
            "total_distance_m": dist,
            "average_error_m": avg_e,
            "min_error_m": min_e,
            "max_error_m": max_e,
            "average_step_precision_pct": precision_pct,
            "precision_counts": counts,
            "average_posture_score": posture,
            "posture_sample_count": p_count,
            "average_step_time_s": avg_t,
            "duration_s": dur,
            "steps": [],
        })

    live_counts = {"Perfect": 7, "Good": 2, "OK": 1}
    live_precision = round(
        sum(live_counts[t] * tier_scores[t] for t in live_counts) / sum(live_counts.values()), 2
    )
    live = {
        "id": "preview-live",
        "started_at": (anchor - timedelta(seconds=24)).isoformat(timespec="seconds"),
        "live": True,
        "updated_at": time.time(),
        "step_count": 10,
        "total_distance_m": 2.00,
        "average_error_m": 0.039,
        "min_error_m": 0.011,
        "max_error_m": 0.081,
        "average_step_precision_pct": live_precision,
        "precision_counts": live_counts,
        "average_posture_score": 91.2,
        "posture_sample_count": 22,
        "average_step_time_s": 1.76,
        "duration_s": 24.0,
        "steps": [],
    }
    return completed, live
