from collections import deque
import math
from time import perf_counter

from ...leg_detection.lidar import TargetTracker, polar_to_cartesian
from ..state import State

SLIDING_WINDOW_SIZE = 5
REACTIVITY_CONSTANT = 0.5
ANGULAR_GAIN = 1.0  # rad/s per radian of bearing error.
MAX_ANGULAR_RAD_S = 0.40  # Gentle in-place / combined rotation cap.
WHEEL_SEPARATION = 0.160
SCAN_MAX_AGE = 0.5  # Seconds.
DISTANCE_TOLERANCE_M = 0.03  # Meters around person_distance_m to consider positioned.
ANGLE_TOLERANCE_RAD = math.radians(1.5)  # Radians around straight ahead (< 3 cm drift over 3 steps).
STABLE_CYCLES = 5  # Consecutive cycles within tolerance before exiting (1 s at 5 Hz).
LOG_INTERVAL = 1.0  # Seconds between status lines.

class UserFollowState(State):
    def __init__(self,
                 robot=None,
                 *,
                 next_state=None,
                 distance_tolerance_m=DISTANCE_TOLERANCE_M,
                 angle_tolerance_rad=ANGLE_TOLERANCE_RAD,
                 center_heading=False,
                 linear_gain=REACTIVITY_CONSTANT,
                 angular_gain=ANGULAR_GAIN,
                 stable_cycles=STABLE_CYCLES,
                 window_size=SLIDING_WINDOW_SIZE
                 ):
        super().__init__("user_follow", robot)
        self.window_size = max(1, int(window_size))
        self.distance_measurements = deque(maxlen=self.window_size)
        self.bearing_measurements = deque(maxlen=self.window_size)
        self.tracker = TargetTracker()
        self.next_state = next_state
        self.distance_tolerance_m = distance_tolerance_m
        self.angle_tolerance_rad = angle_tolerance_rad
        self.center_heading = center_heading
        self.linear_gain = linear_gain
        self.angular_gain = angular_gain
        self.stable_cycles = stable_cycles
        self.target = None
        self.r = None
        self.r_smooth = None
        self.bearing = None
        self.bearing_smooth = None
        self.raw_speed = 0.0
        self.speed = 0.0
        self.angular_speed = 0.0
        self.diagnostics = None
        self._last_debug = -float("inf")
        self._stable_count = 0
        self._completed = False

    def get_name(self):
        return "[USER_FOLLOW]"

    def _reset(self, keep_tracking=False):
        if not keep_tracking:
            self.tracker.reset()
        self.distance_measurements.clear()
        self.bearing_measurements.clear()
        self.target = None
        self.r = None
        self.r_smooth = None
        self.bearing = None
        self.bearing_smooth = None
        self.raw_speed = 0.0
        self.speed = 0.0
        self.angular_speed = 0.0
        if self.robot is not None:
            self.robot.stop()

    def enter(self):
        self._reset()
        self.diagnostics = None
        self._last_debug = -float("inf")
        self._stable_count = 0
        self._completed = False
        if self.robot is not None and hasattr(self.robot, "publish_lidar_overlay"):
            self.robot.publish_lidar_overlay({"active": False})
        super().enter()

    def loop(self):

        scan = self.robot.scan(max_age=SCAN_MAX_AGE)
        self.diagnostics = self.tracker.update(scan, self.robot.t)

        if self.diagnostics["tracking_expired"]:
            self.distance_measurements.clear()
            self.bearing_measurements.clear()

        if scan is None:
            entry = self.robot.telemetry().get("sensors", {}).get("scan", {})
            if entry.get("data") is not None:
                self.diagnostics["reason"] = "scan_stale"

        self.target = self.diagnostics["target"]

        if self.target is None:
            self._stable_count = 0
            self._reset(keep_tracking=True)
            self._log_status(f"No legs detected ({self.diagnostics.get('reason', 'unknown')}) — stopped.")
            return

        self.r = self.manhattan_distance(*self.target)
        self.distance_measurements.append(self.r)
        self.r_smooth = self.compute_sliding_window(self.distance_measurements, self.window_size)

        self.bearing = math.atan2(self.target[1], self.target[0])
        self.bearing_measurements.append(self.bearing)
        self.bearing_smooth = self.compute_sliding_window(self.bearing_measurements, self.window_size)

        distance_ok = abs(self.r_smooth - self.measurements.person_distance_m) <= self.distance_tolerance_m
        rotation_ok = (not self.center_heading) or (abs(self.bearing_smooth) <= self.angle_tolerance_rad)

        if self.next_state is not None and distance_ok and rotation_ok:
            self.raw_speed = 0.0
            self.speed = 0.0
            self.angular_speed = 0.0
            self.robot.stop()
            self._stable_count += 1

            heading_text = f", bearing {math.degrees(self.bearing_smooth):+.1f} deg" if self.center_heading else ""

            self._log_status(
                f"Distance: {self.r_smooth:.2f} m (target {self.measurements.person_distance_m:.2f} m{heading_text}) — "
                f"holding ({self._stable_count}/{self.stable_cycles})."
            )
            if self._stable_count >= self.stable_cycles:
                print(f"{self.get_name()} Target reached "
                      f"({self.r_smooth:.2f} m; target {self.measurements.person_distance_m:.2f} m{heading_text}).",
                      flush=True)
                self._completed = True
                self.exit()
            return

        self._stable_count = 0

        limit = self.robot.max_wheel_speed()

        self.raw_speed = 0.0 if (self.next_state is not None and distance_ok) else self.adapt_speed()

        if self.center_heading and not rotation_ok:
            max_ang = min(MAX_ANGULAR_RAD_S, self.robot.max_turn_speed())
            self.angular_speed = max(-max_ang, min(max_ang, self.angular_gain * self.bearing_smooth))
        else:
            self.angular_speed = 0.0

        half_turn = abs(self.angular_speed) * WHEEL_SEPARATION / 2.0
        max_lin = max(0.0, limit - half_turn)
        self.speed = max(-max_lin, min(max_lin, self.raw_speed))

        if self.angular_speed != 0.0:
            self.robot.velocity(self.speed, self.angular_speed)
            action = f"lin={self.speed:+.2f} m/s, ang={self.angular_speed:+.2f} rad/s"
        elif self.speed > 0:
            self.robot.forward(self.speed)
            action = f"forward ({self.speed:+.2f} m/s)"
        elif self.speed < 0:
            self.robot.backward(-self.speed)
            action = f"backward ({self.speed:+.2f} m/s)"
        else:
            self.robot.stop()
            action = "stopped"

        mode = " [dry-run]" if getattr(self.robot, "dry_run", False) else ""
        heading_text = f", bearing {math.degrees(self.bearing_smooth):+.1f} deg" if self.center_heading else ""
        self._log_status(
            f"Distance: {self.r_smooth:.2f} m (target {self.measurements.person_distance_m:.2f} m{heading_text}) — {action}{mode}."
        )

    def _log_status(self, message):
        now = getattr(self.robot, "t", 0.0)
        if now - self._last_debug >= LOG_INTERVAL:
            self._last_debug = now
            print(f"{self.get_name()} {message}", flush=True)

    def exit(self):
        self._reset()
        self._stable_count = 0
        self.diagnostics = None
        super().exit()
        if self._completed:
            self._completed = False
            if (self.next_state is not None
                    and self.robot is not None
                    and getattr(self.robot, "fsm", None) is not None):
                self.robot.fsm.transition(self.next_state, call_exit=False)

    @staticmethod
    def manhattan_distance(x, y):
        return abs(x) + abs(y)

    @staticmethod
    def polar_to_cartesian(r, theta):
        return polar_to_cartesian(r, theta)

    @staticmethod
    def compute_sliding_window(array, window_size=SLIDING_WINDOW_SIZE) -> float:
        """Average the latest values; use a partial window during startup."""
        values = list(array)[-window_size:]
        return sum(values) / len(values) if values else 0.0

    def adapt_speed(self):
        """Signed speed before clamping; no measurements means stop."""
        if not self.distance_measurements:
            return 0.0

        r_smooth = self.compute_sliding_window(self.distance_measurements, self.window_size)
        return self.linear_gain * (r_smooth - self.measurements.person_distance_m)
