"""LiDAR footstep trials and fixed-plan projection on an empty floor."""

import argparse
import math
import os
import sys
import time
from urllib.error import URLError

from next_step.axis import axes_for_pair, capture_pair
from next_step.laser_aiming.laser_aiming_test import angles_to_servos, run_targets
from next_step.leg_detection.cluster_diagnostics import diagnose_clusters, print_candidates, read_candidates
from next_step.leg_detection.lidar import analyze_scan, FOOTSTEP_HALF_ANGLE_RAD, PAIR_MIN_LATERAL_SEPARATION
from next_step.leg_detection.target_zone import TargetZoneDetector
from next_step.measurements import DEFAULT_MEASUREMENTS, LaserAngles, ground_impact
from next_step.transform import Vector3
from robot import BridgeClient


def plan_steps(scan_result, sequence, measurements=DEFAULT_MEASUREMENTS, *, use_front_foot=False):
    """Use the original midpoint (or front foot) and measured spacing for every target in the plan."""
    axes = axes_for_pair(scan_result)

    if axes is None:
        raise ValueError("Two leg clusters from the same scan are required.")

    mid_x, mid_y = scan_result["target"]
    centers = [scan_result["clusters"][i - 1]["center"] for i in scan_result["selected_clusters"]]

    # Scene +Z points to the person's anatomical left when facing the robot.
    feet = sorted(centers, key=lambda p: axes.z.dot(Vector3(*p, 0)), reverse=True)
    spacing = axes.z.dot(Vector3(feet[0][0] - feet[1][0], feet[0][1] - feet[1][1], 0))

    if spacing < PAIR_MIN_LATERAL_SEPARATION:
        raise ValueError("The leg centers are too closely aligned along the walking direction.")

    if use_front_foot:
        reference_depth = min(axes.x.dot(Vector3(*foot, 0)) for foot in feet)
    else:
        reference_depth = math.hypot(mid_x, mid_y)
    foot_depth = reference_depth - measurements.shin_to_foot_m
    targets = []

    for foot, line in sequence:

        advance = line * measurements.step_length_m[0]

        if advance >= foot_depth:
            raise ValueError("A planned step reaches or passes the robot.")

        lateral = spacing / 2 if foot == "left" else -spacing / 2

        x = (foot_depth - advance) * axes.x.x + lateral * axes.z.x
        y = (foot_depth - advance) * axes.x.y + lateral * axes.z.y

        angles = measurements.angles_to_ground_point(x, y)

        targets.append((foot, x, y, angles))
    return feet, targets


def observe_scan(bridge, detector, *, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD, foot_shift_xy=(0.0, 0.0)):
    """Read one fresh scan, preserving acquisition time across repeated HTTP polls."""

    try:
        scan = bridge.sensor("scan", max_age=0.5)
    except (TimeoutError, URLError) as error:
        if isinstance(error, URLError) and not isinstance(error.reason, TimeoutError):
            raise
        scan = None

    if scan is None:
        return detector.update(None, ())

    stamp = scan.get("stamp")

    if stamp is None:
        raise ValueError("Missing scan timestamp. Deploy the rebuilt bridge or use --preview.")

    stamp_ns = stamp["sec"] * 1_000_000_000 + stamp["nanosec"]
    result = analyze_scan(scan, half_angle_rad=half_angle_rad)
    centers = [result["clusters"][i - 1]["center"] for i in result["selected_clusters"]]

    dx, dy = foot_shift_xy
    return detector.update(stamp_ns, [(x + dx, y + dy) for x, y in centers])


def confirm_empty_floor(bridge, feet):
    """Check operator confirmation and the clearance scan for the same-line trial."""
    answer = input("Remove the two reference objects and clear the beam path for the entire test. "
                   "Type PROJECT to start: ")
    if answer.strip() != "PROJECT":
        print("Projection cancelled.")
        return False
    candidates = read_candidates(bridge)
    if candidates:
        print_candidates(candidates, feet=feet)
        raise ValueError(f"Projection blocked by {len(candidates)} leg-sized cluster(s) in the front half-disk.")
    return True


def run_trial(bridge, sequence, *, radius_m=0.08, measurements=DEFAULT_MEASUREMENTS,
              preview=False, project=False, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD, require_clearance=True):
    detector = TargetZoneDetector(radius_m)
    result = capture_pair(bridge, half_angle_rad=half_angle_rad)

    if result is None:
        raise ValueError(f"No pair inside the +/-{math.degrees(half_angle_rad):g} deg sector within 10 seconds.")

    feet, targets = plan_steps(result, sequence, measurements)
    print("LiDAR coordinates in meters: x forward, y left.")

    for index, (x, y) in enumerate(feet, 1):
        print(f"Foot {index} ({'left' if index == 1 else 'right'}) cluster mean: ({x:+.3f}, {y:+.3f})")

    x, y = result["target"]

    distance = math.hypot(x, y)
    shift = -measurements.shin_to_foot_m / distance
    foot_shift_xy = (shift * x, shift * y)

    print(f"Initial midpoint: ({x:+.3f}, {y:+.3f}) m | "
          f"shin {distance:.3f} m -> foot {distance - measurements.shin_to_foot_m:.3f} m")

    origin = (0.0, measurements.laser_left_of_lidar_m, measurements.laser_height_m)
    impacts = []
    commands = []

    for number, (foot, x, y, angles) in enumerate(targets, 1):
        pitch, yaw = angles.to_degrees()
        rounded = LaserAngles(math.radians(round(pitch)), math.radians(round(yaw)))
        impact = ground_impact(origin, rounded)
        impacts.append(impact)
        error_cm = 100 * math.dist(impact, (x, y))
        label = f"Step {number}, {foot} foot"
        try:
            a, b = angles_to_servos(angles.yaw_rad, angles.pitch_rad)
            commands.append((label, (a, b)))
            servo_text = f"A={a} deg, B={b} deg"
        except ValueError as error:
            servo_text = str(error)
        print(f"Step {number}, {foot} foot: floor ({x:+.3f}, {y:+.3f}) m, "
              f"alpha (yaw) {yaw:+.2f} deg, beta (pitch) {pitch:+.2f} deg, {servo_text} | "
              f"predicted impact ({impact[0]:+.3f}, {impact[1]:+.3f}) m, offset {error_cm:.1f} cm", flush=True)
    if preview:
        return
    if project:
        if len(commands) != len(targets):
            raise ValueError("Plan outside servo travel (0..180 deg). Place the reference objects "
                             "in front of the robot and acquire a new plan.")
        if not require_clearance or confirm_empty_floor(bridge, feet):
            run_targets(bridge, commands)
        return

    for step, impact in enumerate(impacts, 1):
        detector.start_target(impact)
        print(f"Step {step}: waiting for initial clearance at {impact[0]:+.3f}, {impact[1]:+.3f} m.",
              flush=True)
        last_state = None

        while True:
            observation = observe_scan(bridge, detector, half_angle_rad=half_angle_rad, foot_shift_xy=foot_shift_xy)
            if observation is not None:
                if observation.distance_m is not None or observation.state != last_state:
                    distance = "unknown" if observation.distance_m is None else f"{100 * observation.distance_m:.1f} cm"
                    print(f"step={step} state={observation.state} distance={distance} "
                          f"radius={100 * radius_m:.1f} cm occupied={observation.occupied_s:.2f} s", flush=True)

                last_state = observation.state

                if observation.just_confirmed:
                    print(f"step={step} target_zone_occupied", flush=True)
                    break
            time.sleep(0.1)


def main(sequence, *, require_clearance=True):
    parser = argparse.ArgumentParser(description="Observe LiDAR occupancy at predicted floor impacts.")
    parser.add_argument("--radius-cm", type=float, default=8.0, help="Trial zone radius in cm (default: 8).")
    parser.add_argument("--half-angle-deg", type=float, default=math.degrees(FOOTSTEP_HALF_ANGLE_RAD),
                        help="Detection angle on each side of robot forward (default: 20 degrees).")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--preview", action="store_true", help="Print the initial plan and exit.")
    mode.add_argument("--project", action="store_true",
                      help=("Move the servos after the clearance check." if require_clearance else
                            "Move the servos through the calculated targets as soon as the plan is ready."))
    mode.add_argument("--diagnose-clusters", action="store_true", help="Compare room and person scans.")
    parser.add_argument("--min-cluster-points", type=int, metavar="N",
                        help="Diagnostic point threshold (default: compare 4 and 5).")
    args = parser.parse_args()

    if not 0 < args.half_angle_deg <= 90:
        parser.error("--half-angle-deg must be greater than 0 and at most 90.")

    half_angle_rad = math.radians(args.half_angle_deg)

    if args.min_cluster_points is not None and (not args.diagnose_clusters or args.min_cluster_points < 1):
        parser.error("--min-cluster-points requires --diagnose-clusters and a positive integer.")

    bridge = BridgeClient(os.environ.get("BRIDGE_URL", "http://127.0.0.1:8000"))

    try:
        if args.diagnose_clusters:
            diagnose_clusters(bridge, args.min_cluster_points, half_angle_rad=half_angle_rad)
            return
        run_trial(bridge, sequence, radius_m=args.radius_cm / 100, preview=args.preview,
                  project=args.project, half_angle_rad=half_angle_rad, require_clearance=require_clearance)
    except (OSError, ValueError, RuntimeError, EOFError) as error:
        sys.exit(f"LiDAR footstep trial failed: {error}")
    except KeyboardInterrupt:
        sys.exit(130)
