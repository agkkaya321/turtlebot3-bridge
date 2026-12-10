"""Compact one-scan reports for leg-sized LiDAR candidates."""

import math
import time

from .lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan


def read_candidates(bridge, *, half_angle_rad=None):
    scan = bridge.sensor("scan", max_age=0.5)
    if scan is None:
        raise ValueError("No fresh LiDAR scan.")
    angles = (scan.get("angle_min"), scan.get("angle_increment"))
    if any(a is None or not math.isfinite(a) for a in angles) or angles[1] == 0:
        raise ValueError("Invalid LiDAR scan angles.")
    if not any(r is not None and math.isfinite(r) and r > 0 for r in scan.get("ranges", ())):
        raise ValueError("LiDAR scan has no usable ranges.")
    result = analyze_scan(scan, half_angle_rad=half_angle_rad)
    return [(i, c) for i, c in enumerate(result["clusters"], 1) if c["accepted"]]


def print_candidates(candidates, *, room=(), feet=()):
    for i, cluster in candidates:
        center = cluster["center"]
        details = (f"  #{i} ({center[0]:+.2f}, {center[1]:+.2f}) m"
                   f"  {cluster['points']} pts  {100 * cluster['width']:.0f} cm wide")
        if room:
            nearest = min(math.dist(center, c["center"]) for _, c in room)
            details += f"  nearest room: {nearest:.2f} m"
        if feet:
            distances = "/".join(f"{math.dist(center, foot):.2f}" for foot in feet)
            details += f"  to initial L/R: {distances} m"
        print(details)


def diagnose_clusters(bridge, min_points=None, *, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD):
    thresholds = (4, 5) if min_points is None else (min_points,)
    room = []
    for label, prompt in (("Room", "Leave furniture in place. Stand outside the scan area and press Enter: "),
                          ("Person", "Stand in position. Press Enter: ")):
        input(prompt)
        # Let any scan cached before Enter expire.
        time.sleep(0.5)
        candidates = read_candidates(bridge, half_angle_rad=half_angle_rad)
        groups = []
        for threshold in thresholds:
            ids = [f"#{i}" for i, c in candidates if c["points"] >= threshold]
            groups.append(f"{threshold}+ pts: {','.join(ids) or 'none'}")
        print(f"{label}: {len(candidates)} candidates | " + " | ".join(groups))
        print_candidates(candidates, room=room)
        if label == "Room":
            room = candidates
