"""Detect entry into a fixed floor circle from time-stamped LiDAR observations."""

import math
from typing import NamedTuple


class ZoneObservation(NamedTuple):
    state: str
    distance_m: float | None
    occupied_s: float = 0.0
    just_confirmed: bool = False


class TargetZoneDetector:
    def __init__(self, radius_m=0.08, hold_s=0.30, max_gap_s=0.25, *, require_pair_for_clear=True):
        if not all(math.isfinite(v) and v > 0 for v in (radius_m, hold_s, max_gap_s)):
            raise ValueError("Radius, hold time and maximum scan gap must be finite and positive.")
        self.radius_m = radius_m
        self.hold_ns = round(hold_s * 1e9)
        self.max_gap_ns = round(max_gap_s * 1e9)
        self.require_pair_for_clear = require_pair_for_clear
        self.last_stamp = None
        self.target_xy = None

    def start_target(self, target_xy):
        self.target_xy = target_xy
        self.seen_free = False
        self.confirmed = False
        self.entered_at = None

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
        distance = min(math.dist(self.target_xy, center) for center in leg_centers)
        if self.confirmed:
            return ZoneObservation("confirmed", distance)
        if distance > self.radius_m:
            self.entered_at = None
            # A single visible leg outside the zone cannot establish initial clearance in pair mode.
            if not self.require_pair_for_clear or len(leg_centers) == 2:
                self.seen_free = True
            return ZoneObservation("outside" if self.seen_free else "waiting_for_clear", distance)
        if not self.seen_free:
            return ZoneObservation("waiting_for_clear", distance)
        if self.entered_at is None:
            self.entered_at = scan_timestamp
        elapsed = scan_timestamp - self.entered_at
        self.confirmed = elapsed >= self.hold_ns
        return ZoneObservation("confirmed" if self.confirmed else "occupied",
                               distance, elapsed / 1e9, self.confirmed)
