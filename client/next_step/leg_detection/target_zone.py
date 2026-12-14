"""Detect entry into a fixed floor ellipse from time-stamped LiDAR observations."""

import math
from typing import NamedTuple


class ZoneObservation(NamedTuple):
    state: str
    distance_m: float | None
    occupied_s: float = 0.0
    just_confirmed: bool = False
    normalized_distance: float | None = None


class TargetZoneDetector:
    def __init__(self, radius_m=0.08, hold_s=0.30, max_gap_s=0.25, *,
                 require_pair_for_clear=True, radius_x_m=None, radius_z_m=None):
        rx = radius_m if radius_x_m is None else radius_x_m
        rz = radius_m if radius_z_m is None else radius_z_m
        if not all(math.isfinite(v) and v > 0 for v in (radius_m, rx, rz, hold_s, max_gap_s)):
            raise ValueError("Radius, hold time and maximum scan gap must be finite and positive.")
        self.radius_m = radius_m
        self.radius_x_m = rx
        self.radius_z_m = rz
        self.hold_ns = round(hold_s * 1e9)
        self.max_gap_ns = round(max_gap_s * 1e9)
        self.require_pair_for_clear = require_pair_for_clear
        self.last_stamp = None
        self.target_xy = None
        self.axis_x = (1.0, 0.0)
        self.axis_z = (0.0, -1.0)

    def start_target(self, target_xy, *, axis_x=(1.0, 0.0), axis_z=(0.0, -1.0)):
        self.target_xy = target_xy
        self.axis_x = axis_x
        self.axis_z = axis_z
        self.seen_free = False
        self.confirmed = False
        self.entered_at = None

    def _normalized_distance(self, center):
        vx = center[0] - self.target_xy[0]
        vy = center[1] - self.target_xy[1]
        dx = vx * self.axis_x[0] + vy * self.axis_x[1]
        dz = vx * self.axis_z[0] + vy * self.axis_z[1]
        return math.hypot(dx / self.radius_x_m, dz / self.radius_z_m), math.hypot(vx, vy)

    def update(self, scan_timestamp, leg_centers):
        """Use ROS acquisition nanoseconds. Return None for a repeated scan."""
        if self.target_xy is None:
            raise ValueError("Start a target before processing scans.")
        if scan_timestamp is None:
            self.entered_at = None
            return ZoneObservation("no_fresh_scan", None)
        if self.last_stamp is not None:
            gap = scan_timestamp - self.last_stamp
            if gap == 0:
                return None
            if gap < 0:
                self.entered_at = None
                return ZoneObservation("out_of_order", None)
            if gap > self.max_gap_ns:
                self.entered_at = None
        self.last_stamp = scan_timestamp
        if not leg_centers:
            self.entered_at = None
            if not self.require_pair_for_clear:
                self.seen_free = True
                return ZoneObservation("outside", None)
            return ZoneObservation("unknown", None)
        normalized, distance = min(
            (self._normalized_distance(center) for center in leg_centers),
            key=lambda pair: pair[0],
        )
        if self.confirmed:
            return ZoneObservation("confirmed", distance, normalized_distance=normalized)
        if normalized > 1.0:
            self.entered_at = None
            # A single visible leg outside the zone cannot establish initial clearance in pair mode.
            if not self.require_pair_for_clear or len(leg_centers) == 2:
                self.seen_free = True
            return ZoneObservation(
                "outside" if self.seen_free else "waiting_for_clear",
                distance,
                normalized_distance=normalized,
            )
        if not self.seen_free:
            return ZoneObservation("waiting_for_clear", distance, normalized_distance=normalized)
        if self.entered_at is None:
            self.entered_at = scan_timestamp
        elapsed = scan_timestamp - self.entered_at
        self.confirmed = elapsed >= self.hold_ns
        return ZoneObservation(
            "confirmed" if self.confirmed else "occupied",
            distance,
            elapsed / 1e9,
            self.confirmed,
            normalized,
        )
