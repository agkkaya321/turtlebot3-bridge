import math
from time import monotonic

from ..state import State
from ...laser_aiming import laser_aiming_test
from ...laser_aiming.footstep_trial import plan_steps
from ...leg_detection.lidar import FOOTSTEP_HALF_ANGLE_RAD, analyze_scan
from ...leg_detection.target_zone import TargetZoneDetector
from ...measurements import LaserAngles, ground_impact, hypothensus
from ...session.history import classify_step_precision

SCAN_MAX_AGE = 0.5  # Seconds.
STEP_RADIUS_X_M = 0.18  # Semi-axis along walking axis +X (more ergonomic shin-to-toe capture).
STEP_RADIUS_Z_M = 0.10  # Semi-axis along lateral axis +Z (keeps left/right feet distinct).
STEP_RADIUS_M = STEP_RADIUS_Z_M
STEP_HOLD_S = 0.50  # Seconds a leg cluster must remain inside the raycast zone.
STEP_MAX_GAP_S = 1.0  # Tolerates 5 Hz polling and short Wi-Fi latency spikes.
LOG_INTERVAL = 1.0  # Seconds between waiting status lines.


class LaserAimingState(State):
    """Aim at one anatomical foot using captured leg references or fallback measurements."""

    foot: str
    hypothensus = staticmethod(hypothensus)

    def __init__(self, robot=None, calibration=None, *, next_state=None,
                 after_cycle_state=None, max_steps=None, gather_last_step=False,
                 hold_seconds=None, finish_on_exit=False,
                 wait_for_step=False, return_home_on_exit=None,
                 step_radius_m=STEP_RADIUS_M, step_radius_x_m=STEP_RADIUS_X_M,
                 step_radius_z_m=None, step_hold_s=STEP_HOLD_S,
                 step_max_gap_s=STEP_MAX_GAP_S, half_angle_rad=FOOTSTEP_HALF_ANGLE_RAD):
        super().__init__(f"laser_aiming_{self.foot}", robot)
        self.calibration = calibration
        self.next_state = next_state
        self.after_cycle_state = after_cycle_state
        self.max_steps = max_steps
        self.gather_last_step = gather_last_step
        self.hold_seconds = hold_seconds
        self.finish_on_exit = finish_on_exit
        self.wait_for_step = wait_for_step
        self.return_home_on_exit = (not wait_for_step) if return_home_on_exit is None else return_home_on_exit
        self.step_radius_m = step_radius_m
        self.step_radius_x_m = step_radius_x_m
        self.step_radius_z_m = step_radius_m if step_radius_z_m is None else step_radius_z_m
        self.step_hold_s = step_hold_s
        self.step_max_gap_s = step_max_gap_s
        self.half_angle_rad = half_angle_rad
        self.target_floor_xy = None
        self.raycast_impact_xy = None
        self.servo_target = None
        self._raycast_yaw_rad = 0.0
        self._active_radius_x_m = self.step_radius_x_m
        self._active_radius_z_m = self.step_radius_z_m
        self._detector = None
        self._phase = "idle"
        self._hold_started_at = None
        self._step_started_at = None
        self._last_log_state = None
        self._last_log_at = -float("inf")
        self._last_overlay_at = -float("inf")
        self._last_nearest_xy = None
        self._completed = False
        self._cycle_finished = False

    def _effective_hold_seconds(self):
        return laser_aiming_test.HOLD_SECONDS if self.hold_seconds is None else self.hold_seconds

    @property
    def step_number(self):
        if self.calibration is not None:
            return getattr(self.calibration, "step_index", 1)
        return 1

    @property
    def is_gather_step(self):
        return bool(self.gather_last_step and self.max_steps is not None and self.step_number == self.max_steps + 1)

    @property
    def total_cycle_steps(self):
        if self.max_steps is None:
            return None
        return self.max_steps + 1 if self.gather_last_step else self.max_steps

    @property
    def step_line(self):
        number = self.step_number
        if self.is_gather_step:
            return self.max_steps
        return number

    @property
    def initial_distance_m(self):
        if self.calibration is not None and self.calibration.leg_position_m is not None:
            forward, _ = self.calibration.leg_position_m
            return forward - self.measurements.shin_to_foot_m
        return self.measurements.person_distance_m

    @property
    def angle_limits(self):
        return self.measurements.laser_angle_limits(self.foot, person_distance_m=self.initial_distance_m)

    def angles_for_step(self, step_length_m, foot_spacing_m):
        return self.measurements.laser_angles(self.foot, step_length_m, foot_spacing_m,
                                              person_distance_m=self.initial_distance_m)

    def compute_next_step_angle(self, step_length_m=None, foot_spacing_m=None) -> tuple[float, float]:
        """Return (horizontal, vertical) in radians, with negative pitch toward the floor."""
        leg_scan = getattr(self.calibration, "leg_scan", None) if self.calibration is not None else None
        if step_length_m is None and foot_spacing_m is None and leg_scan is not None:
            _, targets = plan_steps(leg_scan, ((self.foot, self.step_line),),
                                    self.measurements, use_front_foot=True)
            _, x, y, angles = targets[0]
            self.target_floor_xy = (x, y)
            return angles.yaw_rad, angles.pitch_rad

        self.target_floor_xy = None
        if step_length_m is None:
            step_length_m = self.measurements.step_length_m[0]
        if foot_spacing_m is None:
            foot_spacing_m = self.measurements.foot_spacing_m[0]
        angles = self.angles_for_step(step_length_m, foot_spacing_m)
        return angles.yaw_rad, angles.pitch_rad

    def _servo_raycast_impact(self, a, b):
        pitch_rad = math.radians(-(a - laser_aiming_test.A_ZERO) / laser_aiming_test.A_DOWN)
        yaw_rad = math.radians(-(b - laser_aiming_test.HOME_B) / laser_aiming_test.B_FOOT_LEFT)
        impact = ground_impact(self.measurements.laser_origin_m, LaserAngles(pitch_rad=pitch_rad, yaw_rad=yaw_rad))
        return impact, yaw_rad

    def _project_xz(self, xy):
        axes = getattr(self.calibration, "leg_axes", None) if self.calibration is not None else None
        if axes is None or xy is None:
            return None
        return (axes.x.x * xy[0] + axes.x.y * xy[1],
                axes.z.x * xy[0] + axes.z.y * xy[1])

    def _publish_overlay(self, *, live=None):
        if self.robot is None or not hasattr(self.robot, "publish_lidar_overlay"):
            return
        axes = getattr(self.calibration, "leg_axes", None) if self.calibration is not None else None
        legs = getattr(self.calibration, "leg_centers", None) if self.calibration is not None else None
        mid = getattr(self.calibration, "leg_position_m", None) if self.calibration is not None else None
        self.robot.publish_lidar_overlay({
            "active": True,
            "axes": {"x": [axes.x.x, axes.x.y], "z": [axes.z.x, axes.z.y]} if axes is not None else None,
            "midpoint": [mid[0], mid[1]] if mid is not None else None,
            "legs": {"left": [legs[0][0], legs[0][1]], "right": [legs[1][0], legs[1][1]]} if legs and len(legs) == 2 else None,
            "target": [self.target_floor_xy[0], self.target_floor_xy[1]] if self.target_floor_xy is not None else None,
            "zone": [self._active_radius_x_m, self._active_radius_z_m],
            "foot": self.foot,
            "step": self.step_number,
            "gather": self.is_gather_step,
            "live": live,
        })

    def _build_live_projection(self, nearest_xy):
        ray_xz = self._project_xz(self.raycast_impact_xy)
        target_xz = self._project_xz(self.target_floor_xy)
        leg_xz = self._project_xz(nearest_xy)
        live = {}
        if leg_xz is not None:
            live["leg_xz"] = [leg_xz[0], leg_xz[1]]
            live["leg_xy"] = [nearest_xy[0], nearest_xy[1]]
        if ray_xz is not None:
            live["raycast_xz"] = [ray_xz[0], ray_xz[1]]
        if target_xz is not None:
            live["target_xz"] = [target_xz[0], target_xz[1]]
        if leg_xz is not None and ray_xz is not None:
            live["delta_xz_cm"] = [(leg_xz[0] - ray_xz[0]) * 100.0,
                                   (leg_xz[1] - ray_xz[1]) * 100.0]
        return live or None

    def _move_servo_checked(self, label, a, b):
        print(f"{self.get_name()} {label}: A={a} deg, B={b} deg", flush=True)
        if self.robot is None or not hasattr(self.robot, "move_servo"):
            return float(a), float(b)
        status = self.robot.move_servo(a=a, b=b, wait=True)
        if not isinstance(status, dict):
            return float(a), float(b)
        confirmed = {}
        for axis, target in (("a", a), ("b", b)):
            feedback = status.get(axis)
            if not (isinstance(feedback, dict)
                    and feedback.get("ok")
                    and feedback.get("c") == target
                    and abs(feedback.get("p", target + 1) - target) <= 0.5):
                raise RuntimeError(f"Servo {axis.upper()} did not confirm {target} deg: {feedback}")
            confirmed[axis] = float(feedback["p"])
        return confirmed["a"], confirmed["b"]

    def enter(self):
        super().enter()
        self._phase = "idle"
        self._hold_started_at = None
        self._step_started_at = None
        self._completed = False
        self._cycle_finished = False
        self._detector = None
        self._last_log_state = None
        self._last_log_at = -float("inf")
        self._last_overlay_at = -float("inf")
        self._last_nearest_xy = None
        self.servo_target = None
        self.target_floor_xy = None
        self.raycast_impact_xy = None
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()

        try:
            yaw, pitch = self.compute_next_step_angle()
            a, b = laser_aiming_test.angles_to_servos(yaw, pitch)
        except ValueError as error:
            print(f"{self.get_name()} Step {self.step_number} target unavailable: {error}", flush=True)
            if self.step_number > 1 and self.after_cycle_state is not None:
                self._completed = True
                self._cycle_finished = True
                self.exit()
                return
            if self.finish_on_exit and self.robot is not None and hasattr(self.robot, "finish"):
                self.robot.finish()
            return

        self.servo_target = (a, b)
        floor_text = ""
        if self.target_floor_xy is not None:
            floor_text = f"floor ({self.target_floor_xy[0]:+.3f}, {self.target_floor_xy[1]:+.3f}) m, "
        step_role = f", gather on line {self.step_line}" if self.is_gather_step else ""
        print(f"{self.get_name()} Step {self.step_number} ({self.foot} foot{step_role}): {floor_text}"
              f"yaw {math.degrees(yaw):+.2f} deg, pitch {math.degrees(pitch):+.2f} deg, "
              f"A={a} deg, B={b} deg.", flush=True)

        self._publish_overlay(live=self._build_live_projection(None))

        if self.robot is None or not hasattr(self.robot, "move_servo"):
            return

        actual_a, actual_b = self._move_servo_checked(
            f"Step {self.step_number} ({self.foot} foot{step_role})", a, b
        )
        self.raycast_impact_xy, self._raycast_yaw_rad = self._servo_raycast_impact(actual_a, actual_b)
        self._publish_overlay(live=self._build_live_projection(None))

        if self.wait_for_step:
            axes = getattr(self.calibration, "leg_axes", None) if self.calibration is not None else None
            axis_x = (axes.x.x, axes.x.y) if axes is not None else (1.0, 0.0)
            axis_z = (axes.z.x, axes.z.y) if axes is not None else (0.0, -1.0)
            radius_x_m = self.step_radius_x_m
            radius_z_m = self.step_radius_z_m
            leg_centers = getattr(self.calibration, "leg_centers", None) if self.calibration is not None else None
            if self.step_number == 1 and leg_centers:
                for leg in leg_centers:
                    vx = leg[0] - self.raycast_impact_xy[0]
                    vy = leg[1] - self.raycast_impact_xy[1]
                    dx = vx * axis_x[0] + vy * axis_x[1]
                    dz = vx * axis_z[0] + vy * axis_z[1]
                    if math.hypot(dx / radius_x_m, dz / radius_z_m) <= 1.0:
                        if abs(dz) < radius_z_m:
                            margin = math.sqrt(max(0.0, 1.0 - (dz / radius_z_m) ** 2))
                            radius_x_m = max(0.05, abs(dx) / max(margin, 1e-6) - 0.015)
            self._active_radius_x_m = radius_x_m
            self._active_radius_z_m = radius_z_m
            self._detector = TargetZoneDetector(
                radius_m=radius_z_m,
                radius_x_m=radius_x_m,
                radius_z_m=radius_z_m,
                hold_s=self.step_hold_s,
                max_gap_s=self.step_max_gap_s,
                require_pair_for_clear=False,
            )
            self._detector.start_target(self.raycast_impact_xy, axis_x=axis_x, axis_z=axis_z)
            self._publish_overlay(live=self._build_live_projection(None))
            self._phase = "waiting_for_step"
            self._step_started_at = monotonic()
            print(f"{self.get_name()} Raycast impact ({self.raycast_impact_xy[0]:+.3f}, "
                  f"{self.raycast_impact_xy[1]:+.3f}) m — waiting for leg inside ellipse "
                  f"(rx={radius_x_m * 100:.1f} cm, rz={radius_z_m * 100:.1f} cm, {self.step_hold_s:.2f} s).",
                  flush=True)
        else:
            self._phase = "holding"
            self._hold_started_at = monotonic()
            print(f"{self.get_name()} Hold for {self._effective_hold_seconds():g} s", flush=True)

    def _scan_timestamp_ns(self, scan):
        stamp = scan.get("stamp")
        if isinstance(stamp, dict) and "sec" in stamp and "nanosec" in stamp:
            return stamp["sec"] * 1_000_000_000 + stamp["nanosec"]
        return round(getattr(self.robot, "t", 0.0) * 1_000_000_000)

    def _observe_step(self):
        scan = self.robot.scan(max_age=SCAN_MAX_AGE)
        if scan is None:
            self._last_nearest_xy = None
            return self._detector.update(None, ())
        stamp_ns = self._scan_timestamp_ns(scan)
        # Check all accepted leg-sized clusters directly around the raycast without global pair filtering,
        # so unrelated furniture elsewhere in the room cannot trigger ambiguous_target / unknown.
        result = analyze_scan(scan)
        centers = [cluster["center"] for cluster in result["clusters"] if cluster["accepted"]]
        self._last_nearest_xy = (
            min(centers, key=lambda c: math.dist(self.raycast_impact_xy, c)) if centers else None
        )
        now = getattr(self.robot, "t", 0.0)
        if now - self._last_overlay_at >= 0.4:
            self._last_overlay_at = now
            self._publish_overlay(live=self._build_live_projection(self._last_nearest_xy))
        return self._detector.update(stamp_ns, centers)

    def _log_step_observation(self, obs):
        now = getattr(self.robot, "t", 0.0)
        if obs.state != self._last_log_state or now - self._last_log_at >= LOG_INTERVAL:
            self._last_log_state = obs.state
            self._last_log_at = now
            dist_text = "unknown" if obs.distance_m is None else f"{obs.distance_m * 100:.1f} cm"
            rx_cm = self._active_radius_x_m * 100
            rz_cm = self._active_radius_z_m * 100
            axes_text = ""
            live = self._build_live_projection(self._last_nearest_xy)
            if live and "leg_xz" in live and "raycast_xz" in live:
                lx, lz = live["leg_xz"]
                rx, rz = live["raycast_xz"]
                dx, dz = live["delta_xz_cm"]
                axes_text = (f" | leg(X,Z)=({lx:+.3f}, {lz:+.3f}) m "
                             f"ray(X,Z)=({rx:+.3f}, {rz:+.3f}) m "
                             f"dX={dx:+.1f} cm dZ={dz:+.1f} cm")
            print(f"{self.get_name()} Step {self.step_number}: state={obs.state} "
                  f"distance={dist_text} ellipse=({rx_cm:.1f}x{rz_cm:.1f} cm) "
                  f"occupied={obs.occupied_s:.2f}/{self.step_hold_s:.2f} s{axes_text}", flush=True)

    def loop(self):
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()

        if self._phase == "waiting_for_step":
            obs = self._observe_step()
            if obs is None:
                return
            self._log_step_observation(obs)
            if obs.just_confirmed:
                completed_step = self.step_number
                gather_label = ", gather" if self.is_gather_step else ""
                precision_suffix = ""
                if obs.normalized_distance is not None:
                    tier, score_pct = classify_step_precision(obs.normalized_distance)
                    precision_suffix = f" ({tier}, {score_pct:.0f}%)"
                print(
                    f"{self.get_name()} Step {completed_step} ({self.foot} foot{gather_label}) "
                    f"reached!{precision_suffix}",
                    flush=True,
                )
                session_history = getattr(self.robot, "session_history", None) if self.robot is not None else None
                if session_history is not None:
                    duration_s = 0.0 if self._step_started_at is None else max(0.0, monotonic() - self._step_started_at)
                    distance_m = 0.0 if self.is_gather_step else self.measurements.step_length_m[0]
                    error_m = obs.distance_m if obs.distance_m is not None else 0.0
                    session_history.record_step(
                        foot=self.foot,
                        step_number=completed_step,
                        gather=self.is_gather_step,
                        distance_m=distance_m,
                        error_m=error_m,
                        duration_s=duration_s,
                        normalized_distance=obs.normalized_distance,
                    )
                if self.calibration is not None:
                    self.calibration.step_index = completed_step + 1
                    if self.next_state is not None:
                        self.calibration.next_laser_state = self.next_state
                total_steps = self.total_cycle_steps
                self._cycle_finished = total_steps is not None and completed_step >= total_steps
                if self._cycle_finished:
                    summary = f"{self.max_steps}+1" if self.gather_last_step else str(completed_step)
                    print(f"{self.get_name()} Completed {summary} steps — returning to user_follow.", flush=True)
                self._phase = "done"
                self._completed = True
                self.exit()
            return

        if self._phase != "holding":
            return
        if monotonic() - self._hold_started_at < self._effective_hold_seconds():
            return

        if self.return_home_on_exit:
            self._move_servo_checked("Home", laser_aiming_test.HOME_A, laser_aiming_test.HOME_B)
        self._phase = "done"
        self._completed = True
        self.exit()

    def exit(self):
        if self._phase == "holding" and self.return_home_on_exit:
            self._phase = "idle"
            try:
                self._move_servo_checked("Home", laser_aiming_test.HOME_A, laser_aiming_test.HOME_B)
            except Exception as error:
                print(f"{self.get_name()} Could not return laser to home: {error}", flush=True)
        if self.robot is not None and hasattr(self.robot, "stop"):
            self.robot.stop()
        super().exit()
        if self._completed:
            self._completed = False
            cycle_finished = self._cycle_finished
            self._cycle_finished = False
            target_state = self.after_cycle_state if cycle_finished else self.next_state
            if (target_state is not None
                    and self.robot is not None
                    and getattr(self.robot, "fsm", None) is not None):
                self.robot.fsm.transition(target_state, call_exit=False)
            elif self.finish_on_exit and self.robot is not None and hasattr(self.robot, "finish"):
                self.robot.finish()

    def get_name(self):
        return f"[LASER_{self.foot.upper()}]"
