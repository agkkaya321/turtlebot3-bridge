"""Session statistics and local persistence package for NextStep."""

from .history import (
    PRECISION_TIERS,
    SUB_ELLIPSE_SCALES,
    SessionHistory,
    StepRecord,
    classify_step_precision,
)
from .storage import (
    DEFAULT_LIVE_MAX_AGE_S,
    DEFAULT_LIVE_PATH,
    DEFAULT_SESSIONS_PATH,
    build_dashboard_payload,
    clear_live_session,
    load_live_session,
    load_sessions,
    preview_sessions,
    save_session,
    write_live_session,
)

__all__ = [
    "DEFAULT_LIVE_MAX_AGE_S",
    "DEFAULT_LIVE_PATH",
    "DEFAULT_SESSIONS_PATH",
    "PRECISION_TIERS",
    "SUB_ELLIPSE_SCALES",
    "SessionHistory",
    "StepRecord",
    "build_dashboard_payload",
    "classify_step_precision",
    "clear_live_session",
    "load_live_session",
    "load_sessions",
    "preview_sessions",
    "save_session",
    "write_live_session",
]
